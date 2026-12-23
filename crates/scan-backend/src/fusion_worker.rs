//! Dedicated background worker thread for TSDF fusion, noise voxel pruning, and incremental
//! live surface extraction.
//!
//! Moving [`TsdfVolume`] and [`LiveSurfaceCache`] off the real-time capture/tracking thread
//! prevents periodic `prune_noise_voxels` scans and dirty-chunk surface extraction from
//! stalling camera frame draining, marker tracking, or UI snapshots.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use scan_api::PointCloudBuffer;
use scan_compute::compute::{TsdfConfig, TsdfIntegrator};
use scan_slam::MarkerHole;
use scan_slam::tsdf::{TsdfMesh, TsdfVolume};

use super::surface::LiveSurfaceCache;

/// Live surface snapshot built off-thread and swapped into `LiveScannerBackend` in O(1).
pub(super) struct LiveSurfaceUpdate {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors_rgba: Vec<[u8; 4]>,
    pub quality: Vec<f32>,
    pub point_spacing_mm: f32,
    pub unchanged_prefix_len: usize,
    pub vertex_count: usize,
    pub bounds_mm: [[f32; 3]; 2],
    pub mesh_elapsed: Duration,
}

#[derive(Default)]
pub(super) struct FusionInbox {
    pub latest_surface: Option<LiveSurfaceUpdate>,
    pub volume_full: Option<(usize, usize)>,
    pub tsdf_elapsed: Vec<Duration>,
    pub tsdf_error: Option<String>,
    pub fusion_elapsed: Vec<Duration>,
    /// Recycled old surface vectors returned by the worker thread so freeing/reusing
    /// 20+ MB buffers never stalls the real-time capture/tracking loop.
    pub recycled_surface: Option<PointCloudBuffer>,
}

pub(super) struct IntegrateJob {
    pub points: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub colors: Option<Vec<[u8; 3]>>,
    pub marker_holes: Vec<MarkerHole>,
    #[allow(dead_code)]
    pub tsdf: Arc<dyn TsdfIntegrator>,
    pub tsdf_cfg: TsdfConfig,
    pub frame_index: u64,
    pub prune_noise_voxels: bool,
    pub min_weight: f32,
    pub min_obs_frames: u16,
    pub max_voxels: usize,
}

enum FusionCmd {
    Reset {
        voxel_size_mm: f32,
    },
    Integrate(IntegrateJob),
    RebuildLiveSurface {
        min_weight: f32,
        min_obs_frames: u16,
    },
    PublishFinal {
        marker_holes: Vec<MarkerHole>,
        min_weight: f32,
        min_obs_frames: u16,
        min_component_tris: usize,
        reply: SyncSender<(TsdfMesh, Duration)>,
    },
    Stop,
}

pub(super) struct FusionWorker {
    tx: SyncSender<FusionCmd>,
    inbox: Arc<Mutex<FusionInbox>>,
    voxel_count: Arc<AtomicUsize>,
    voxel_size_mm: f32,
    handle: Option<JoinHandle<()>>,
    /// Set when the worker thread exited unexpectedly (panic); `reset` respawns it.
    dead: AtomicBool,
}

impl FusionWorker {
    /// Adaptive interval between live surface rebuilds so 300k+ vertex scans do not
    /// saturate snapshot cloning and GPU uploads on the UI thread.
    fn live_surface_interval(vertex_count: usize) -> Duration {
        if vertex_count < 100_000 {
            Duration::from_millis(120)
        } else if vertex_count < 250_000 {
            Duration::from_millis(250)
        } else {
            Duration::from_millis(500)
        }
    }
    /// Maximum queued integration batches before dropping excess to protect tracking latency.
    const QUEUE_CAPACITY: usize = 16;

    pub fn new(voxel_size_mm: f32) -> Self {
        let (tx, rx) = mpsc::sync_channel(Self::QUEUE_CAPACITY);
        let inbox = Arc::new(Mutex::new(FusionInbox::default()));
        let voxel_count = Arc::new(AtomicUsize::new(0));
        let handle = Self::spawn_worker(voxel_size_mm, rx, &inbox, &voxel_count);

        Self {
            tx,
            inbox,
            voxel_count,
            voxel_size_mm,
            handle: Some(handle),
            dead: AtomicBool::new(false),
        }
    }

    fn spawn_worker(
        voxel_size_mm: f32,
        rx: Receiver<FusionCmd>,
        inbox: &Arc<Mutex<FusionInbox>>,
        voxel_count: &Arc<AtomicUsize>,
    ) -> JoinHandle<()> {
        let inbox = Arc::clone(inbox);
        let voxel_count = Arc::clone(voxel_count);
        thread::Builder::new()
            .name("scan-fusion".into())
            .spawn(move || fusion_thread_main(voxel_size_mm, rx, inbox, voxel_count))
            .expect("failed to spawn scan-fusion thread")
    }

    /// Send a command, marking the worker dead and surfacing the failure through
    /// `tsdf_error` (once) if its thread is gone. A blocking send only fails when
    /// the receiver is dropped, so every `Err` here means the worker is dead.
    fn send(&self, cmd: FusionCmd) -> Result<(), ()> {
        match self.tx.send(cmd) {
            Ok(()) => Ok(()),
            Err(_) => {
                self.mark_dead();
                Err(())
            }
        }
    }

    fn mark_dead(&self) {
        if !self.dead.swap(true, Ordering::Relaxed)
            && let Ok(mut guard) = self.inbox.lock()
        {
            guard.tsdf_error = Some(
                "Fusion worker thread stopped unexpectedly; live surface updates halted until the next scan reset".into(),
            );
        }
    }

    #[allow(dead_code)]
    pub fn voxel_size_mm(&self) -> f32 {
        self.voxel_size_mm
    }

    pub fn voxel_count(&self) -> usize {
        self.voxel_count.load(Ordering::Relaxed)
    }

    /// Reset volume and surface cache for a new scan session.
    ///
    /// If the previous worker thread died (panic), it is respawned here so the
    /// next scan is not silently unfused.
    pub fn reset(&mut self, voxel_size_mm: f32) {
        self.voxel_size_mm = voxel_size_mm;
        self.voxel_count.store(0, Ordering::Relaxed);
        if self.dead.swap(false, Ordering::Relaxed) {
            // Reap the dead thread and start a fresh one before queuing work.
            if let Some(h) = self.handle.take() {
                let _ = h.join();
            }
            let (tx, rx) = mpsc::sync_channel(Self::QUEUE_CAPACITY);
            self.tx = tx;
            self.handle = Some(Self::spawn_worker(voxel_size_mm, rx, &self.inbox, &self.voxel_count));
        }
        if let Ok(mut guard) = self.inbox.lock() {
            guard.latest_surface = None;
            guard.volume_full = None;
            guard.tsdf_elapsed.clear();
            guard.tsdf_error = None;
            guard.fusion_elapsed.clear();
        }
        let _ = self.send(FusionCmd::Reset { voxel_size_mm });
    }

    /// Enqueue a frame's TSDF samples without ever blocking the capture/tracking thread.
    /// Returns `false` if the fusion queue is saturated, the worker died, or the
    /// batch was dropped.
    pub fn try_integrate(&self, job: IntegrateJob) -> bool {
        match self.tx.try_send(FusionCmd::Integrate(job)) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => false,
            Err(TrySendError::Disconnected(_)) => {
                self.mark_dead();
                false
            }
        }
    }

    /// Request a full live-surface rebuild (e.g. after toggling noise voxel pruning).
    pub fn rebuild_live_surface(&self, min_weight: f32, min_obs_frames: u16) {
        let _ = self.send(FusionCmd::RebuildLiveSurface {
            min_weight,
            min_obs_frames,
        });
    }

    /// Drain all queued integration jobs and extract the final filtered mesh with optional
    /// marker hole filling. Used on Pause / Stop for deterministic final output.
    pub fn publish_final(
        &self,
        marker_holes: Vec<MarkerHole>,
        min_weight: f32,
        min_obs_frames: u16,
        min_component_tris: usize,
    ) -> Option<(TsdfMesh, Duration)> {
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        self.send(FusionCmd::PublishFinal {
            marker_holes,
            min_weight,
            min_obs_frames,
            min_component_tris,
            reply: reply_tx,
        })
        .ok()?;
        reply_rx.recv().ok()
    }

    /// Non-blocking poll of any completed live surface update or volume-full alert.
    pub fn poll_inbox(&self) -> FusionInbox {
        match self.inbox.lock() {
            Ok(mut guard) => {
                let recycled = guard.recycled_surface.take();
                let out = std::mem::take(&mut *guard);
                guard.recycled_surface = recycled;
                out
            }
            Err(_) => FusionInbox::default(),
        }
    }

    /// Return a replaced surface buffer to the fusion thread for reuse/deallocation off the hot path.
    pub fn recycle_surface(&self, buf: PointCloudBuffer) {
        if let Ok(mut guard) = self.inbox.lock() {
            guard.recycled_surface = Some(buf);
        }
    }
}

impl Drop for FusionWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(FusionCmd::Stop);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn fusion_thread_main(
    initial_voxel_size: f32,
    rx: Receiver<FusionCmd>,
    inbox: Arc<Mutex<FusionInbox>>,
    voxel_count: Arc<AtomicUsize>,
) {
    let mut volume = TsdfVolume::new(initial_voxel_size);
    let mut live_surface = LiveSurfaceCache::default();
    let mut last_surface_at: Option<Instant> = None;
    let mut last_vertex_count: usize = 0;
    let mut pending_surface_params: Option<(f32, u16)> = None;
    let mut latest_marker_holes: Vec<MarkerHole> = Vec::new();
    let mut marker_holes_changed = false;

    while let Ok(cmd) = rx.recv() {
        match cmd {
            FusionCmd::Stop => break,
            FusionCmd::Reset { voxel_size_mm } => {
                volume = TsdfVolume::new(voxel_size_mm);
                live_surface.clear();
                last_surface_at = None;
                pending_surface_params = None;
                latest_marker_holes.clear();
                marker_holes_changed = false;
                voxel_count.store(0, Ordering::Relaxed);
            }
            FusionCmd::Integrate(first_job) => {
                process_integrate_job(
                    first_job,
                    &mut volume,
                    &inbox,
                    &voxel_count,
                    &mut pending_surface_params,
                    &mut latest_marker_holes,
                    &mut marker_holes_changed,
                );
                // Coalesce any additional already-queued integration jobs before meshing
                // so a burst after pruning meshes once instead of per-frame.
                loop {
                    match rx.try_recv() {
                        Ok(FusionCmd::Integrate(next_job)) => {
                            process_integrate_job(
                                next_job,
                                &mut volume,
                                &inbox,
                                &voxel_count,
                                &mut pending_surface_params,
                                &mut latest_marker_holes,
                                &mut marker_holes_changed,
                            );
                        }
                        Ok(FusionCmd::Reset { voxel_size_mm }) => {
                            volume = TsdfVolume::new(voxel_size_mm);
                            live_surface.clear();
                            last_surface_at = None;
                            pending_surface_params = None;
                            latest_marker_holes.clear();
                            marker_holes_changed = false;
                            voxel_count.store(0, Ordering::Relaxed);
                            break;
                        }
                        Ok(FusionCmd::RebuildLiveSurface {
                            min_weight,
                            min_obs_frames,
                        }) => {
                            live_surface.clear();
                            volume.mark_all_chunks_dirty();
                            last_surface_at = None;
                            pending_surface_params = Some((min_weight, min_obs_frames));
                            marker_holes_changed = true;
                            break;
                        }
                        Ok(FusionCmd::PublishFinal {
                            marker_holes,
                            min_weight,
                            min_obs_frames,
                            min_component_tris,
                            reply,
                        }) => {
                            let res = run_publish_final(
                                &mut volume,
                                &marker_holes,
                                min_weight,
                                min_obs_frames,
                                min_component_tris,
                            );
                            let _ = reply.send(res);
                            pending_surface_params = None;
                            break;
                        }
                        Ok(FusionCmd::Stop) => return,
                        Err(_) => break,
                    }
                }

                if let Some((min_weight, min_obs_frames)) = pending_surface_params
                    && last_surface_at.is_none_or(|t| {
                        t.elapsed() >= FusionWorker::live_surface_interval(last_vertex_count)
                    })
                {
                    let only_dirty_holes = !marker_holes_changed;
                    marker_holes_changed = false;
                    let recycled = inbox
                        .lock()
                        .ok()
                        .and_then(|mut g| g.recycled_surface.take());
                    if let Some(update) = build_live_surface(
                        &mut volume,
                        &mut live_surface,
                        &latest_marker_holes,
                        only_dirty_holes,
                        min_weight,
                        min_obs_frames,
                        recycled,
                    ) {
                        last_vertex_count = update.vertex_count;
                        if let Ok(mut guard) = inbox.lock() {
                            let mut merged = update;
                            if let Some(prev) = &guard.latest_surface {
                                merged.unchanged_prefix_len =
                                    merged.unchanged_prefix_len.min(prev.unchanged_prefix_len);
                            }
                            guard.latest_surface = Some(merged);
                        }
                        last_surface_at = Some(Instant::now());
                    }
                    pending_surface_params = None;
                }
            }
            FusionCmd::RebuildLiveSurface {
                min_weight,
                min_obs_frames,
            } => {
                live_surface.clear();
                volume.mark_all_chunks_dirty();
                marker_holes_changed = false;
                let recycled = inbox
                    .lock()
                    .ok()
                    .and_then(|mut g| g.recycled_surface.take());
                if let Some(update) = build_live_surface(
                    &mut volume,
                    &mut live_surface,
                    &latest_marker_holes,
                    false,
                    min_weight,
                    min_obs_frames,
                    recycled,
                ) {
                    last_vertex_count = update.vertex_count;
                    if let Ok(mut guard) = inbox.lock() {
                        guard.latest_surface = Some(update);
                    }
                    last_surface_at = Some(Instant::now());
                }
            }
            FusionCmd::PublishFinal {
                marker_holes,
                min_weight,
                min_obs_frames,
                min_component_tris,
                reply,
            } => {
                let res = run_publish_final(
                    &mut volume,
                    &marker_holes,
                    min_weight,
                    min_obs_frames,
                    min_component_tris,
                );
                let _ = reply.send(res);
            }
        }
    }
}

fn marker_holes_differ(prev: &[MarkerHole], next: &[MarkerHole]) -> bool {
    if prev.len() != next.len() {
        return true;
    }
    prev.iter().zip(next.iter()).any(|(a, b)| {
        let dx = a.center_mm[0] - b.center_mm[0];
        let dy = a.center_mm[1] - b.center_mm[1];
        let dz = a.center_mm[2] - b.center_mm[2];
        let dot_n = a.normal[0] * b.normal[0]
            + a.normal[1] * b.normal[1]
            + a.normal[2] * b.normal[2];
        dx * dx + dy * dy + dz * dz > 0.25 * 0.25 || dot_n < 0.996
    })
}

fn process_integrate_job(
    job: IntegrateJob,
    volume: &mut TsdfVolume,
    inbox: &Arc<Mutex<FusionInbox>>,
    voxel_count: &Arc<AtomicUsize>,
    pending_surface_params: &mut Option<(f32, u16)>,
    latest_marker_holes: &mut Vec<MarkerHole>,
    marker_holes_changed: &mut bool,
) {
    if !job.marker_holes.is_empty() {
        if marker_holes_differ(latest_marker_holes, &job.marker_holes) {
            *marker_holes_changed = true;
        }
        *latest_marker_holes = job.marker_holes;
    }
    if job.prune_noise_voxels && job.frame_index > 0 && job.frame_index.is_multiple_of(120) {
        volume.prune_noise_voxels(job.min_weight, 180);
    }
    if volume.voxel_count() > job.max_voxels && job.prune_noise_voxels {
        volume.prune_noise_voxels(job.min_weight, 60);
    }
    if volume.voxel_count() > job.max_voxels {
        let count = volume.voxel_count();
        voxel_count.store(count, Ordering::Relaxed);
        if let Ok(mut guard) = inbox.lock() {
            guard.volume_full = Some((count, job.max_voxels));
        }
        return;
    }

    // Integrate directly into the sparse CPU TSDF volume on the dedicated fusion thread,
    // avoiding the 125× GPU->CPU staging readback (20-40 MB/frame) and GPU queue stalls.
    let start = Instant::now();
    volume.integrate_points_world(
        &job.points,
        &job.normals,
        job.colors.as_deref(),
        job.tsdf_cfg.truncation_voxels,
    );
    let elapsed = start.elapsed();
    voxel_count.store(volume.voxel_count(), Ordering::Relaxed);
    if let Ok(mut guard) = inbox.lock() {
        guard.fusion_elapsed.push(elapsed);
    }
    *pending_surface_params = Some((job.min_weight, job.min_obs_frames));
}

fn build_live_surface(
    volume: &mut TsdfVolume,
    live_surface: &mut LiveSurfaceCache,
    marker_holes: &[MarkerHole],
    only_dirty_holes: bool,
    min_weight: f32,
    min_obs_frames: u16,
    recycled: Option<PointCloudBuffer>,
) -> Option<LiveSurfaceUpdate> {
    if !marker_holes.is_empty() {
        if only_dirty_holes {
            volume.fill_marker_holes_dirty(marker_holes, min_weight);
        } else {
            volume.fill_marker_holes(marker_holes, min_weight);
        }
    }
    let mesh_elapsed = live_surface.update_dirty(volume, min_weight, min_obs_frames)?;
    if live_surface.is_empty() {
        return None;
    }
    let mut buf = recycled.unwrap_or_default();
    let voxel_size_mm = volume.voxel_size_mm;
    let (vertex_count, bounds_mm) = live_surface.write_to_buffer(&mut buf, voxel_size_mm);
    Some(LiveSurfaceUpdate {
        positions: buf.positions,
        normals: buf.normals,
        colors_rgba: buf.colors_rgba,
        quality: buf.quality.unwrap_or_default(),
        point_spacing_mm: buf.point_spacing_mm,
        unchanged_prefix_len: buf.unchanged_prefix_len,
        vertex_count,
        bounds_mm,
        mesh_elapsed,
    })
}

fn run_publish_final(
    volume: &mut TsdfVolume,
    marker_holes: &[MarkerHole],
    min_weight: f32,
    min_obs_frames: u16,
    min_component_tris: usize,
) -> (TsdfMesh, Duration) {
    let start = Instant::now();
    if !marker_holes.is_empty() {
        volume.fill_marker_holes(marker_holes, min_weight);
    }
    let mut mesh = volume.extract_mesh_filtered(min_weight, min_obs_frames, min_component_tris);
    if mesh.vertices.is_empty() && min_weight > 1.0 {
        if !marker_holes.is_empty() {
            volume.fill_marker_holes(marker_holes, 1.0);
        }
        mesh = volume.extract_mesh(1.0);
    }
    (mesh, start.elapsed())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A stopped/panicked worker thread must be detected on the next send,
    /// reported once through the inbox, and revived by `reset`.
    #[test]
    fn dead_worker_is_detected_and_reset_respawns() {
        let mut worker = FusionWorker::new(1.0);
        // Simulate a crashed thread: stop + join leaves the channel disconnected,
        // the exact state a panic produces.
        let _ = worker.tx.send(FusionCmd::Stop);
        if let Some(h) = worker.handle.take() {
            let _ = h.join();
        }
        // Sends now fail and the death surfaces through tsdf_error.
        assert!(worker
            .send(FusionCmd::RebuildLiveSurface {
                min_weight: 1.0,
                min_obs_frames: 1
            })
            .is_err());
        let inbox = worker.poll_inbox();
        assert!(inbox.tsdf_error.is_some(), "worker death must surface");
        // reset must respawn a working worker.
        worker.reset(1.0);
        assert!(worker
            .send(FusionCmd::RebuildLiveSurface {
                min_weight: 1.0,
                min_obs_frames: 1
            })
            .is_ok());
        // Liveness proof: the respawned thread answers a full publish round-trip.
        let (mesh, _) = worker
            .publish_final(Vec::new(), 1.0, 1, 0)
            .expect("respawned worker must reply");
        assert!(mesh.vertices.is_empty());
    }
}
