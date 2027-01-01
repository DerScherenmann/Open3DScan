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
use scan_slam::MarkerHole;
use scan_slam::tsdf::live_adaptive::{
    LiveAdaptiveConfig, LiveAdaptiveCounts, LiveAdaptiveTsdf, LiveDirection, LiveFrameReport,
    LiveObservation,
};
use scan_slam::tsdf::{TsdfMesh, TsdfVolume};

use super::surface::LiveSurfaceCache;

#[derive(Default)]
pub(super) struct FinalSurface {
    pub mesh: TsdfMesh,
    pub elapsed: Duration,
    pub live_cells: Option<Arc<[scan_api::LiveVoxelDiagnostic]>>,
}

/// Live surface snapshot built off-thread and swapped into `LiveScannerBackend` in O(1).
pub(super) struct LiveSurfaceUpdate {
    pub live_cells: Option<Arc<[scan_api::LiveVoxelDiagnostic]>>,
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
    /// Minimum whole MiB that pass both strict fixed-volume checks.
    pub volume_full: Option<u64>,
    pub adaptive_counts: Option<LiveAdaptiveCounts>,
    /// Latest adaptive-frame report; `capacity_limited` is sticky for this volume.
    pub adaptive_frame: Option<LiveFrameReport>,
    adaptive_capacity_seen: bool,
    pub shift_rejections: usize,
    pub pose_corrections: Vec<(u64, usize, usize)>,
    pub tsdf_error: Option<String>,
    pub fusion_elapsed: Vec<Duration>,
    /// Recycled old surface vectors returned by the worker thread so freeing/reusing
    /// 20+ MB buffers never stalls the real-time capture/tracking loop.
    pub recycled_surface: Option<PointCloudBuffer>,
}

pub(super) struct IntegrateJob {
    pub check_marker_pose: bool,
    pub imu_turn: Option<f64>,
    pub timeline: Option<crate::timeline::Stamp>,
    pub manual_mode: bool,
    pub detail_active: bool,
    pub points: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub colors: Option<Vec<[u8; 3]>>,
    /// Optional unit world-space ray per point, surface → sensor, as supplied by
    /// LiveScannerBackend. The adaptive projective TSDF requires this orientation.
    pub view_dirs: Option<Vec<[f64; 3]>>,
    pub marker_holes: Vec<MarkerHole>,
    pub truncation_voxels: f32,
    pub frame_index: u64,
    pub noise: scan_api::NoiseFilter,
    pub budget_mib: Option<u32>,
    pub min_weight: f32,
    pub min_obs_frames: u16,
    pub max_voxels: usize,
}

enum FusionField {
    Fixed(Arc<Mutex<TsdfVolume>>),
    Adaptive(Box<LiveAdaptiveTsdf>),
}

impl FusionField {
    fn fixed(voxel_size_mm: f32) -> Self {
        Self::Fixed(Arc::new(Mutex::new(TsdfVolume::new(voxel_size_mm))))
    }

    fn share_fixed(&self) -> Option<Arc<Mutex<TsdfVolume>>> {
        match self {
            Self::Fixed(volume) => Some(Arc::clone(volume)),
            Self::Adaptive(_) => None,
        }
    }

    #[cfg(test)]
    fn mark_all_chunks_dirty(&self) {
        if let Self::Fixed(v) = self {
            lock_volume(v).mark_all_chunks_dirty();
        }
    }
}

// Account reserved buffer capacity, not just used samples. Each frame costs at
// least one slot; dense frames cost more. The lease also covers work in flight.
struct Reservation(Arc<AtomicUsize>, usize);

impl Drop for Reservation {
    fn drop(&mut self) {
        self.0.fetch_sub(self.1, Ordering::Relaxed);
    }
}

impl IntegrateJob {
    fn slots(&self) -> usize {
        fn bytes<T>(v: &Vec<T>) -> usize {
            v.capacity() * std::mem::size_of::<T>()
        }
        let mut size = bytes(&self.points) + bytes(&self.normals) + bytes(&self.marker_holes)
            + self.colors.as_ref().map_or(0, bytes) + self.view_dirs.as_ref().map_or(0, bytes);
        if let Some(t) = &self.timeline {
            size += bytes(&t.markers) + t.laser.as_ref().map_or(0, |d| bytes(&d.ids));
        }
        size.div_ceil(512 * 1024).max(1)
    }
}

enum FusionCmd {
    Reset(FusionField),
    Integrate(IntegrateJob, Reservation),
    #[cfg(test)]
    RebuildLiveSurface {
        min_weight: f32,
        min_obs_frames: u16,
    },
    PublishFinal {
        marker_holes: Vec<MarkerHole>,
        min_weight: f32,
        min_obs_frames: u16,
        min_component_tris: usize,
        reply: SyncSender<FinalSurface>,
    },
    /// Hand the caller a shared handle to the live scan's TSDF volume.
    ///
    /// The worker integrates through this `Arc<Mutex<TsdfVolume>>` until the next
    /// `Reset`, which swaps in a *fresh* handle: previously shared handles keep the
    /// finished scan's volume alive (detached from the worker), so the backend can
    /// retain one volume per scan node and mesh directly from the scan-time fusion
    /// instead of rebuilding a second volume from the extracted point cloud.
    ShareVolume {
        reply: SyncSender<Option<Arc<Mutex<TsdfVolume>>>>,
    },
    Stop,
}

pub(super) struct FusionWorker {
    reserved: Arc<AtomicUsize>,
    tx: SyncSender<FusionCmd>,
    pending_final: Option<FusionCmd>,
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
    // At 50 Hz allow >2 s of typical laser frames, at most 64 MiB vector storage.
    const QUEUE_CAPACITY: usize = 128;

    pub fn near_limit(&self) -> bool {
        self.reserved.load(Ordering::Relaxed) >= Self::QUEUE_CAPACITY - 8
    }

    // Reserve twice the previous extraction time for integration, never throttle finalization.
    fn preview_delay(base: Duration, cost: Duration) -> Duration {
        base.max(cost.saturating_mul(2).min(Duration::from_secs(2)))
    }

    pub fn new(voxel_size_mm: f32) -> Self {
        let (tx, rx) = mpsc::sync_channel(Self::QUEUE_CAPACITY);
        let inbox = Arc::new(Mutex::new(FusionInbox::default()));
        let voxel_count = Arc::new(AtomicUsize::new(0));
        let handle = Self::spawn_worker(voxel_size_mm, rx, &inbox, &voxel_count);

        Self {
            reserved: Default::default(),
            tx,
            pending_final: None,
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

    pub fn voxel_size_mm(&self) -> f32 {
        self.voxel_size_mm
    }

    pub fn voxel_count(&self) -> usize {
        self.voxel_count.load(Ordering::Relaxed)
    }

    /// Request a shared handle to the fixed Live TSDF only. Adaptive scans return
    /// `None`, and must retain the actual `request_final` mesh instead. The fixed
    /// handle stays valid across Pause, Stop and subsequent resets.
    pub fn share_volume(&self) -> Option<Arc<Mutex<TsdfVolume>>> {
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        self.send(FusionCmd::ShareVolume { reply: reply_tx })
            .ok()?;
        reply_rx.recv().ok().flatten()
    }

    /// Rebuild the live surface cache from the isolated continuation volume.
    pub fn adopt(&mut self, field: Arc<Mutex<TsdfVolume>>) -> Result<(), &'static str> {
        let mut v = lock_volume(&field);
        v.mark_all_chunks_dirty();
        let size = v.voxel_size_mm;
        drop(v);
        self.reset_field(size, FusionField::Fixed(field))
    }

    pub fn reset(&mut self, voxel_size_mm: f32) {
        let _ = self.reset_field(voxel_size_mm, FusionField::fixed(voxel_size_mm));
    }

    /// Pre-arm mode selection: start a fresh adaptive volume without changing
    /// the device, frame recording, or the integration job payload.
    pub fn reset_adaptive(&mut self, cfg: LiveAdaptiveConfig) -> Result<(), &'static str> {
        let volume = LiveAdaptiveTsdf::new(cfg)?;
        self.reset_field(cfg.coarse_mm, FusionField::Adaptive(Box::new(volume)))
    }

    fn reset_field(&mut self, voxel_size_mm: f32, field: FusionField) -> Result<(), &'static str> {
        self.pending_final = None;
        self.voxel_size_mm = voxel_size_mm;
        self.voxel_count.store(0, Ordering::Relaxed);
        if self.dead.swap(false, Ordering::Relaxed) || self.handle.as_ref().is_none_or(|h| h.is_finished()) {
            if let Some(h) = self.handle.take() {
                let _ = h.join();
            }
            let (tx, rx) = mpsc::sync_channel(Self::QUEUE_CAPACITY);
            self.tx = tx;
            self.handle = Some(Self::spawn_worker(voxel_size_mm, rx, &self.inbox, &self.voxel_count));
        }
        clear_inbox(&self.inbox);
        self.send(FusionCmd::Reset(field))
            .map_err(|_| "fusion worker stopped")
    }

    /// Enqueue a frame's TSDF samples without ever blocking the capture/tracking thread.
    /// Returns `false` if the fusion queue is saturated, the worker died, or the
    /// batch was dropped.
    pub fn try_integrate(&self, job: IntegrateJob) -> bool {
        let slots = job.slots();
        let used = self.reserved.fetch_add(slots, Ordering::Relaxed);
        let lease = Reservation(self.reserved.clone(), slots);
        if used + slots > Self::QUEUE_CAPACITY {
            return false;
        }
        match self.tx.try_send(FusionCmd::Integrate(job, lease)) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => false,
            Err(TrySendError::Disconnected(_)) => {
                self.mark_dead();
                false
            }
        }
    }

    #[cfg(test)]
    pub fn rebuild_live_surface(&self, min_weight: f32, min_obs_frames: u16) {
        let _ = self.send(FusionCmd::RebuildLiveSurface {
            min_weight,
            min_obs_frames,
        });
    }

    /// Queue the final mesh behind accepted observations, without letting a full
    /// fusion queue or a slow extraction stall capture control.
    pub fn request_final(
        &mut self,
        marker_holes: Vec<MarkerHole>,
        min_weight: f32,
        min_obs_frames: u16,
        min_component_tris: usize,
    ) -> Receiver<FinalSurface> {
        let (reply_tx, reply_rx) = mpsc::sync_channel(1);
        self.pending_final = Some(FusionCmd::PublishFinal {
            marker_holes,
            min_weight,
            min_obs_frames,
            min_component_tris,
            reply: reply_tx,
        });
        self.flush_final();
        reply_rx
    }

    pub fn flush_final(&mut self) {
        if let Some(cmd) = self.pending_final.take() {
            match self.tx.try_send(cmd) {
                Ok(()) => {}
                Err(TrySendError::Full(cmd)) => self.pending_final = Some(cmd),
                Err(TrySendError::Disconnected(_)) => self.mark_dead(),
            }
        }
    }

    /// Non-blocking poll of any completed live surface update or volume-full alert.
    pub fn poll_inbox(&self) -> FusionInbox {
        match self.inbox.lock() {
            Ok(mut guard) => {
                let recycled = guard.recycled_surface.take();
                let out = std::mem::take(&mut *guard);
                guard.recycled_surface = recycled;
                guard.adaptive_capacity_seen = out.adaptive_capacity_seen;
                guard.shift_rejections = out.shift_rejections;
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

fn lock_volume(v: &Arc<Mutex<TsdfVolume>>) -> std::sync::MutexGuard<'_, TsdfVolume> {
    v.lock().unwrap_or_else(|e| e.into_inner())
}

fn clear_inbox(inbox: &Mutex<FusionInbox>) {
    if let Ok(mut guard) = inbox.lock() {
        // Reset in queue order: previous accepted frames may still have
        // published after the caller enqueued this reset.
        let recycled_surface = guard.recycled_surface.take();
        *guard = FusionInbox {
            recycled_surface,
            ..Default::default()
        };
    }
}

// Peek at most one command, retaining its lease and FIFO position even on a
// reset or a final publication. No volume or inbox lock during the wait.
fn check_pose(job: &mut IntegrateJob, guard: &mut crate::live::pose_guard::Guard,
    pending: &mut Option<FusionCmd>, rx: &Receiver<FusionCmd>, inbox: &Mutex<FusionInbox>) {
    use crate::live::pose_guard::decode;
    let Some(stamp) = job.timeline.as_mut().filter(|_| job.check_marker_pose) else {
        *guard = Default::default(); return;
    };
    let Some(detail) = stamp.laser.as_mut() else { *guard = Default::default(); return; };
    let pose = decode(detail.pose);
    let t = stamp.timestamp;
    if guard.suspicious(t, pose, job.imu_turn) {
        *pending = rx.recv_timeout(Duration::from_millis(40)).ok();
    }
    let next = pending.as_ref().and_then(|cmd| {
        let FusionCmd::Integrate(n, _) = cmd else { return None };
        let s = n.timeline.as_ref()?;
        if !n.check_marker_pose || !Arc::ptr_eq(&stamp.log, &s.log) { return None; }
        Some((s.timestamp, decode(s.laser.as_ref()?.pose), n.points.as_slice()))
    });
    let Some((new, before, after)) = guard.resolve(t, pose, &job.points, job.imu_turn, next) else {
        guard.remember(t, pose, &job.points); return;
    };
    let delta = new.compose(&pose.inverse());
    for p in &mut job.points { *p = delta.transform_point(*p); }
    for n in job.normals.iter_mut().chain(job.view_dirs.iter_mut().flatten()) {
        *n = delta.transform_normal(*n);
    }
    for i in 0..9 { detail.pose[i] = new.r[i % 3][i / 3]; }
    detail.pose[9..].copy_from_slice(&new.t);
    detail.marker_rms_mm = None;
    if let Ok(mut report) = inbox.lock() {
        report.pose_corrections.push((job.frame_index, before, after));
    }
}

fn fusion_thread_main(
    initial_voxel_size: f32,
    rx: Receiver<FusionCmd>,
    inbox: Arc<Mutex<FusionInbox>>,
    voxel_count: Arc<AtomicUsize>,
) {
    // Shared volume handle: the backend takes clones per scan node; `Reset` swaps in a
    // fresh handle so previously shared handles keep the finished scan's fusion alive.
    let mut volume = FusionField::fixed(initial_voxel_size);
    let mut live_surface = LiveSurfaceCache::default();
    let mut last_surface_at: Option<Instant> = None;
    let mut surface_cost = Duration::ZERO;
    let mut last_vertex_count: usize = 0;
    let mut pending_surface_params: Option<(f32, u16)> = None;
    let mut latest_marker_holes: Vec<MarkerHole> = Vec::new();
    let mut marker_holes_changed = false;

    let mut poses = crate::live::pose_guard::Guard::default();
    let mut pending = None;
    while let Some(cmd) = pending.take().or_else(|| rx.recv().ok()) {
        match cmd {
            FusionCmd::Stop => break,
            FusionCmd::ShareVolume { reply } => {
                let _ = reply.send(volume.share_fixed());
            }
            FusionCmd::Reset(next) => {
                poses = Default::default();
                // Fresh handle: previously shared handles keep the finished
                // scan's volume alive, detached from the worker.
                volume = next;
                clear_inbox(&inbox);
                live_surface.clear();
                last_surface_at = None;
                pending_surface_params = None;
                latest_marker_holes.clear();
                marker_holes_changed = false;
                voxel_count.store(0, Ordering::Relaxed);
            }
            FusionCmd::Integrate(mut first_job, lease) => {
                check_pose(&mut first_job, &mut poses, &mut pending, &rx, &inbox);
                process_integrate_job(
                    first_job,
                    &mut volume,
                    &inbox,
                    &voxel_count,
                    &mut pending_surface_params,
                    &mut latest_marker_holes,
                    &mut marker_holes_changed,
                );
                drop(lease);
                // Coalesce any additional already-queued integration jobs before meshing
                // so a burst after pruning meshes once instead of per-frame.
                loop {
                    match pending.take().map(Ok).unwrap_or_else(|| rx.try_recv()) {
                        Ok(FusionCmd::Integrate(mut next_job, _lease)) => {
                            check_pose(&mut next_job, &mut poses, &mut pending, &rx, &inbox);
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
                        Ok(FusionCmd::ShareVolume { reply }) => {
                            let _ = reply.send(volume.share_fixed());
                        }
                        Ok(FusionCmd::Reset(next)) => {
                            poses = Default::default();
                            // Fresh handle: previously shared handles keep the finished
                            // scan's volume alive, detached from the worker.
                            volume = next;
                            clear_inbox(&inbox);
                            live_surface.clear();
                            last_surface_at = None;
                            pending_surface_params = None;
                            latest_marker_holes.clear();
                            marker_holes_changed = false;
                            voxel_count.store(0, Ordering::Relaxed);
                            break;
                        }
                        #[cfg(test)]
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
                                &volume,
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
                        let interval = match &volume {
                            FusionField::Fixed(_) => {
                                FusionWorker::live_surface_interval(last_vertex_count)
                            }
                            FusionField::Adaptive(_) => Duration::from_secs(1),
                        };
                        // Never throttle integration or the final publication.
                        let ms =
                            crate::current_preview_profile().mesh_ms(interval.as_millis() as u64);
                        t.elapsed() >= FusionWorker::preview_delay(Duration::from_millis(ms), surface_cost)
                    })
                {
                    let started = Instant::now();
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
                    }
                    surface_cost = started.elapsed();
                    last_surface_at = Some(Instant::now());
                    pending_surface_params = None;
                }
            }
            #[cfg(test)]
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
                    &volume,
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

// Equality still blocks. Below the configurable minimum the API clamps
// the voxel limit, but the chunk limit always uses the actual budget.
fn fixed_required_mib(count: usize, chunk_bytes: usize) -> u64 {
    let chunk_mib = (chunk_bytes / (1024 * 1024)) as u64 + 1;
    if count < scan_api::max_voxels_for_ram_mb(scan_api::FUSION_RAM_MIN_MB) {
        return chunk_mib;
    }
    let per_mib = 1024 * 1024 / scan_api::BYTES_PER_TSDF_VOXEL;
    chunk_mib.max((count / per_mib) as u64 + 1)
}

#[cfg(test)]
pub(crate) mod capture_stop_tests {
    use super::*;

    #[test]
    fn pose_guard_keeps_queue_order_and_rotates_rays_with_points() {
        use crate::timeline::{LaserDetail, Stamp, Timeline};
        let log = Arc::new(Mutex::new(Timeline::new(1., 2., [0; 32], scan_api::NoiseFilter::Off)));
        let fusion = FusionWorker::new(1.);
        for i in 1..=3 {
            let mut job = adaptive_test_job(i);
            let bad = i == 2;
            let pose = if bad {
                [0., 1., 0., -1., 0., 0., 0., 0., 1., 91., 0., 0.]
            } else {
                [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.]
            };
            let transform = crate::live::pose_guard::decode(pose);
            job.points = (0..256).map(|k| transform.transform_point([
                (k % 16) as f64, (k / 16) as f64, 250.,
            ])).collect();
            job.normals = vec![transform.transform_normal([1., 0., 0.]); 256];
            job.view_dirs = Some(job.normals.clone());
            job.check_marker_pose = true;
            job.timeline = Some(Stamp {
                log: log.clone(), timestamp: i as i64 * 20000, markers: vec![],
                laser: Some(Box::new(LaserDetail { pose, marker_rms_mm: Some(0.1), ids: vec![3; 256] })),
            });
            assert!(fusion.try_integrate(job));
        }
        assert!(fusion.share_volume().unwrap().lock().unwrap().voxel_count() > 0);
        assert_eq!(fusion.poll_inbox().pose_corrections, [(2, 0, 100)]);
        assert!(fusion.poll_inbox().pose_corrections.is_empty());
        let timeline = log.lock().unwrap();
        assert_eq!(timeline.frames.len(), 3);
        let [a, b, c] = timeline.frames.as_slice() else { unreachable!() };
        assert_eq!([a.timestamp, b.timestamp, c.timestamp], [20000, 40000, 60000]);
        assert_eq!(a.points, b.points);
        assert_eq!(a.rays, b.rays);
        let detail = b.laser.as_ref().unwrap();
        assert_eq!(detail.pose, a.laser.as_ref().unwrap().pose);
        assert_eq!(detail.ids, vec![3; 256]);
        assert!(detail.marker_rms_mm.is_none());
    }

    #[test]
    fn adaptive_noise_preserves_confirmed_fine_cloud_on_stop() {
        let mut volume = TsdfVolume::new(0.02);
        volume.set_metric_noise(true);
        let points: Vec<_> = (0..4)
            .flat_map(|x| (0..4).map(move |y| [x as f64 * 0.02, y as f64 * 0.02, 0.0]))
            .collect();
        let normals = vec![[0., 0., 1.]; points.len()];
        for _ in 0..2 {
            volume
                .integrate_points_world(&points, &normals, None, None, 2.)
                .unwrap();
        }
        let preview = volume.extract_mesh_filtered(2., 2, 0);
        assert!(!preview.indices.is_empty());
        let field = FusionField::Fixed(Arc::new(Mutex::new(volume)));
        let result = run_publish_final(&field, &[], 2., 2, 0);
        assert_eq!(result.mesh.vertices.len(), preview.vertices.len());
        assert_eq!(result.mesh.quality.len(), preview.vertices.len());
    }

    #[test]
    fn p6_fixed_required_mib_exceeds_both_strict_limits() {
        let count = scan_api::max_voxels_for_ram_mb(512);
        assert_eq!(fixed_required_mib(count - 1, 0), 512);
        assert_eq!(fixed_required_mib(count, 0), 513);
        assert_eq!(fixed_required_mib(count, 600 * 1024 * 1024), 601);
    }

    pub(crate) fn adaptive_test_job(frame_index: u64) -> IntegrateJob {
        let points: Vec<_> = (0..8)
            .flat_map(|x| (0..8).map(move |y| [0.03 + x as f64 * 0.1, 0.03 + y as f64 * 0.1, 0.13]))
            .collect();
        IntegrateJob {
            check_marker_pose: false,
            imu_turn: None,
            timeline: None,
            manual_mode: false,
            detail_active: false,
            // Deliberately wrong as geometry: only the typed view rays may be used.
            normals: vec![[1.0, 0.0, 0.0]; points.len()],
            view_dirs: Some(vec![[0.0, 0.0, 1.0]; points.len()]),
            points,
            colors: None,
            marker_holes: Vec::new(),
            truncation_voxels: scan_compute::compute::TsdfConfig::default().truncation_voxels,
            frame_index,
            noise: scan_api::NoiseFilter::Off,
            budget_mib: None,
            min_weight: 1.0,
            min_obs_frames: 2,
            max_voxels: 100_000,
        }
    }

    #[test]
    fn manual_detail_worker_pins_hits_across_queued_switch() {
        let mut fusion = FusionWorker::new(0.5);
        fusion
            .reset_adaptive(LiveAdaptiveConfig::default())
            .unwrap();
        for i in 0..3 {
            let mut job = adaptive_test_job(i);
            job.manual_mode = true;
            job.detail_active = i == 1;
            assert!(fusion.try_integrate(job));
        }
        fusion.rebuild_live_surface(1.0, 1);
        assert!(fusion.share_volume().is_none());
        let preview = fusion.poll_inbox();
        assert!(preview.adaptive_counts.unwrap().fine_leaves > 0);
        let cells = preview.latest_surface.unwrap().live_cells.unwrap();
        assert!(
            cells
                .iter()
                .any(|c| c.cell.size_mm == 0.25 && c.reason == "manual detail")
        );
    }

    #[test]
    fn adaptive_worker_publishes_the_same_field_and_resets_back_to_fixed() {
        let mut fusion = FusionWorker::new(0.5);
        let retained_fixed = fusion.share_volume().unwrap();
        fusion
            .reset_adaptive(LiveAdaptiveConfig::default())
            .unwrap();
        assert!(fusion.share_volume().is_none());
        assert!(fusion.try_integrate(adaptive_test_job(0)));
        assert!(fusion.try_integrate(adaptive_test_job(1)));
        fusion.rebuild_live_surface(1.0, 2);
        assert!(fusion.share_volume().is_none()); // Queue barrier behind the preview.
        let preview = fusion.poll_inbox();
        let surface = preview.latest_surface.unwrap();
        assert_eq!(surface.point_spacing_mm, 0.5);
        assert!(surface.vertex_count > 0);
        assert!(surface.vertex_count <= preview.adaptive_counts.unwrap().coarse_leaves);
        assert!(surface.quality.is_empty());
        let cells = surface.live_cells.unwrap();
        assert!(!cells.is_empty() && cells.len() <= scan_api::LIVE_CELL_LIMIT);
        assert!(cells.iter().all(|c| c.cell.size_mm == 0.5
            && !c.cell.fine
            && c.sigma_mm.is_none()
            && !c.reason.is_empty()));
        assert!(cells.iter().any(|c| c.frames == 2));
        let answer = fusion.request_final(Vec::new(), 1.0, 2, 0);
        let mesh = answer.recv_timeout(Duration::from_secs(10)).unwrap().mesh;
        assert!(!mesh.indices.is_empty());
        assert!(mesh.vertices.iter().all(|p| (p[2] - 0.13).abs() < 1e-5));
        assert_eq!(mesh.quality.len(), mesh.vertices.len());
        assert!(
            mesh.stats
                .iter()
                .all(|v| v.obs_frames == 2. && v.weight > 0.)
        );
        let counts = preview.adaptive_counts.unwrap();
        assert_eq!(counts.fine_leaves, 0);
        assert_eq!(fusion.voxel_count(), counts.samples);
        assert_eq!(retained_fixed.lock().unwrap().voxel_count(), 0);
        fusion.reset(0.4);
        assert_eq!(
            fusion.share_volume().unwrap().lock().unwrap().voxel_size_mm,
            0.4
        );
        let reset = fusion.poll_inbox();
        assert!(reset.adaptive_counts.is_none());
        assert!(reset.latest_surface.is_none());
    }

    #[test]
    fn shift_rejection_counter_survives_poll_and_clears_on_reset() {
        let mut f = FusionWorker::new(0.5);
        f.inbox.lock().unwrap().shift_rejections = 3;
        assert_eq!(f.poll_inbox().shift_rejections, 3);
        assert_eq!(f.poll_inbox().shift_rejections, 3);
        f.reset_adaptive(Default::default()).unwrap();
        assert!(f.share_volume().is_none());
        assert_eq!(f.poll_inbox().shift_rejections, 0);
    }

    #[test]
    fn adaptive_capacity_warning_stays_set_until_a_new_volume() {
        let mut fusion = FusionWorker::new(0.5);
        let config = LiveAdaptiveConfig {
            max_frame_points: 1,
            ..Default::default()
        };
        fusion.reset_adaptive(config).unwrap();
        assert!(fusion.try_integrate(adaptive_test_job(0)));
        assert!(fusion.share_volume().is_none()); // Barrier.
        assert!(fusion.poll_inbox().adaptive_frame.unwrap().capacity_limited);

        let one_point = |frame| {
            let mut job = adaptive_test_job(frame);
            job.points.truncate(1);
            job.view_dirs.as_mut().unwrap().truncate(1);
            job
        };
        assert!(fusion.try_integrate(one_point(1)));
        assert!(fusion.share_volume().is_none());
        assert!(fusion.poll_inbox().adaptive_frame.unwrap().capacity_limited);

        fusion.reset_adaptive(config).unwrap();
        assert!(fusion.try_integrate(one_point(0)));
        assert!(fusion.share_volume().is_none());
        assert!(!fusion.poll_inbox().adaptive_frame.unwrap().capacity_limited);
    }

    #[test]
    fn stalled_fusion_drains_two_seconds_in_order_before_final() {
        let mut fusion = FusionWorker::new(0.5);
        let volume = fusion.share_volume().unwrap();
        let lock = volume.lock().unwrap();
        let log = Arc::new(Mutex::new(crate::timeline::Timeline::new(
            0.5, 2., [0; 32], scan_api::NoiseFilter::Off,
        )));
        let mut accepted = 0;
        for i in 0..100 {
            let mut job = adaptive_test_job(i);
            job.timeline = Some(crate::timeline::Stamp {
                log: log.clone(), timestamp: i as i64, markers: vec![], laser: None,
            });
            accepted += usize::from(fusion.try_integrate(job));
        }
        let reply = fusion.request_final(vec![], 1., 1, 0);
        drop(lock);
        assert_eq!(accepted, 100);
        reply.recv_timeout(Duration::from_secs(5)).unwrap();
        let t = log.lock().unwrap();
        assert_eq!(t.cursor, 100);
        assert!(t.frames.iter().enumerate().all(|(i,f)| f.timestamp == i as i64 && f.parent == i));
        assert!(fusion.poll_inbox().latest_surface.is_none());
    }

    #[test]
    fn stalled_fusion_warns_before_capacity_and_recovers() {
        let fusion = FusionWorker::new(0.5);
        let volume = fusion.share_volume().unwrap();
        let lock = volume.lock().unwrap();
        for i in 0..120 {
            assert!(fusion.try_integrate(adaptive_test_job(i)));
        }
        let pressure = fusion.near_limit();
        drop(lock);
        fusion.share_volume().unwrap();
        assert!(pressure);
        assert!(!fusion.near_limit());
        assert_eq!(fusion.reserved.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn stalled_fusion_backs_off_expensive_preview() {
        let delay = FusionWorker::preview_delay(Duration::from_millis(120), Duration::from_millis(350));
        assert!(delay >= Duration::from_millis(700));
        assert_eq!(FusionWorker::preview_delay(Duration::from_millis(120), Duration::ZERO), Duration::from_millis(120));
    }

    #[test]
    fn full_fusion_queue_defers_final_mesh_without_waiting_for_it() {
        let (tx, rx) = mpsc::sync_channel(1);
        let (answer_tx, _answer_rx) = mpsc::sync_channel(1);
        tx.try_send(FusionCmd::ShareVolume { reply: answer_tx })
            .ok()
            .unwrap();
        let mut fusion = FusionWorker {
            reserved: Default::default(),
            tx,
            pending_final: None,
            inbox: Default::default(),
            voxel_count: Default::default(),
            voxel_size_mm: 0.5,
            handle: None,
            dead: AtomicBool::new(false),
        };
        let answer = fusion.request_final(Vec::new(), 0.0, 0, 0);
        assert!(matches!(answer.try_recv(), Err(mpsc::TryRecvError::Empty)));
        assert!(matches!(rx.try_recv(), Ok(FusionCmd::ShareVolume { .. })));
        fusion.flush_final();
        let Ok(FusionCmd::PublishFinal { reply, .. }) = rx.try_recv() else {
            panic!("final request was lost");
        };
        reply.send(FinalSurface::default()).unwrap();
        assert!(answer.try_recv().is_ok());
        drop(rx);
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
        let dot_n =
            a.normal[0] * b.normal[0] + a.normal[1] * b.normal[1] + a.normal[2] * b.normal[2];
        dx * dx + dy * dy + dz * dz > 0.25 * 0.25 || dot_n < 0.996
    })
}

fn process_integrate_job(
    job: IntegrateJob,
    volume: &mut FusionField,
    inbox: &Arc<Mutex<FusionInbox>>,
    voxel_count: &Arc<AtomicUsize>,
    pending_surface_params: &mut Option<(f32, u16)>,
    latest_marker_holes: &mut Vec<MarkerHole>,
    marker_holes_changed: &mut bool,
) {
    let volume = match volume {
        FusionField::Fixed(volume) => volume,
        FusionField::Adaptive(field) => {
            let start = Instant::now();
            if let Some(mib) = job.budget_mib {
                field.update_budget(mib);
            }
            field.set_metric_noise(job.noise == scan_api::NoiseFilter::Adaptive);
            let result = match job.view_dirs.as_deref() {
                Some(rays) if rays.len() == job.points.len() => field.integrate_controlled(
                    job.frame_index,
                    job.points
                        .into_iter()
                        .zip(rays.iter().copied())
                        .map(|(position_mm, ray)| LiveObservation {
                            position_mm,
                            direction: LiveDirection::TowardSensor(ray),
                            sigma_mm: None,
                        }),
                    !job.manual_mode,
                    job.detail_active,
                ),
                _ => Err("adaptive Live fusion requires one viewing ray per point"),
            };
            if let Ok(mut guard) = inbox.lock() {
                match result {
                    Ok(mut report) => {
                        let counts = field.counts();
                        voxel_count.store(counts.samples, Ordering::Relaxed);
                        if report.suspect_shift_mm.is_some() {
                            guard.shift_rejections = guard.shift_rejections.saturating_add(1);
                        }
                        guard.adaptive_capacity_seen |= report.capacity_limited;
                        report.capacity_limited = guard.adaptive_capacity_seen;
                        guard.adaptive_counts = Some(counts);
                        guard.adaptive_frame = Some(report);
                        guard.fusion_elapsed.push(start.elapsed());
                        *pending_surface_params = Some((job.min_weight, job.min_obs_frames));
                    }
                    Err(error) => {
                        guard.tsdf_error = Some(format!(
                            "Adaptive Live TSDF rejected frame {}: {error}",
                            job.frame_index
                        ));
                    }
                }
            }
            return;
        }
    };
    if !job.marker_holes.is_empty() {
        if marker_holes_differ(latest_marker_holes, &job.marker_holes) {
            *marker_holes_changed = true;
        }
        *latest_marker_holes = job.marker_holes;
    }
    // Include lock contention, pruning and journal handoff.
    let start = Instant::now();
    let mut volume = volume.lock().unwrap_or_else(|e| e.into_inner());
    volume.set_metric_noise(job.noise == scan_api::NoiseFilter::Adaptive);
    let prune = job.noise == scan_api::NoiseFilter::Classic
        && job.min_obs_frames > 1
        && job.frame_index > 0
        && job.frame_index.is_multiple_of(120);
    if prune {
        volume.prune_noise_voxels(job.min_weight, 180);
    }
    // Never tighten geometric filtering under memory pressure.
    if volume.voxel_count() >= job.max_voxels
        || job
            .budget_mib
            .is_some_and(|mb| volume.chunk_bytes() as u64 >= u64::from(mb) * 1024 * 1024)
    {
        let count = volume.voxel_count();
        voxel_count.store(count, Ordering::Relaxed);
        if let Ok(mut guard) = inbox.lock() {
            let required = fixed_required_mib(count, volume.chunk_bytes());
            guard.volume_full = Some(guard.volume_full.unwrap_or(0).max(required));
        }
        return;
    }

    // Integrate directly into the sparse CPU TSDF volume on the dedicated fusion thread,
    // avoiding the 125× GPU->CPU staging readback (20-40 MB/frame) and GPU queue stalls.
    if let Err(error) = volume.integrate_points_world(
        &job.points,
        &job.normals,
        job.colors.as_deref(),
        job.view_dirs.as_deref(),
        job.truncation_voxels,
    ) {
        if let Ok(mut guard) = inbox.lock() {
            guard.tsdf_error = Some(format!(
                "TSDF fusion rejected frame {}: {error}",
                job.frame_index
            ));
        }
        return;
    }
    voxel_count.store(volume.voxel_count(), Ordering::Relaxed);
    drop(volume);
    // A job refused for capacity, a full queue or a TSDF error is not an edit step.
    if let Some(stamp) = job.timeline {
        stamp.log.lock().unwrap().push(
            stamp.timestamp,
            prune,
            job.points,
            job.normals,
            job.colors,
            stamp.markers,
            stamp.laser,
        );
    }
    if let Ok(mut guard) = inbox.lock() {
        guard.fusion_elapsed.push(start.elapsed());
    }
    *pending_surface_params = Some((job.min_weight, job.min_obs_frames));
}

fn adaptive_cells(
    field: &LiveAdaptiveTsdf,
    mesh: &TsdfMesh,
) -> Option<Arc<[scan_api::LiveVoxelDiagnostic]>> {
    if mesh.vertices.is_empty() {
        return None;
    }
    Some(
        field
            .diagnostics(scan_api::LIVE_CELL_LIMIT)
            .into_iter()
            .map(|d| scan_api::LiveVoxelDiagnostic {
                cell: scan_api::VoxelDisplayCell {
                    min_mm: d.center_mm.map(|v| v - 0.5 * d.voxel_mm),
                    size_mm: d.voxel_mm,
                    fine: d.voxel_mm < field.coarse_mm(),
                },
                complexity: d.complexity,
                sigma_mm: d.sigma_mm,
                frames: d.frames,
                reason: d.reason,
            })
            .collect(),
    )
}

fn build_live_surface(
    volume: &mut FusionField,
    live_surface: &mut LiveSurfaceCache,
    marker_holes: &[MarkerHole],
    only_dirty_holes: bool,
    min_weight: f32,
    min_obs_frames: u16,
    recycled: Option<PointCloudBuffer>,
) -> Option<LiveSurfaceUpdate> {
    let volume = match volume {
        FusionField::Fixed(volume) => volume,
        FusionField::Adaptive(field) => {
            let start = Instant::now();
            let (mesh, _) = field.preview(u32::from(min_obs_frames));
            let bounds_mm = crate::ops::compute_bounds(&mesh.vertices);
            let vertex_count = mesh.vertices.len();
            return Some(LiveSurfaceUpdate {
                live_cells: adaptive_cells(field, &mesh),
                positions: mesh.vertices,
                normals: mesh.normals,
                colors_rgba: vec![[180, 180, 180, 255]; vertex_count],
                quality: Vec::new(),
                point_spacing_mm: field.coarse_mm(),
                unchanged_prefix_len: 0,
                vertex_count,
                bounds_mm,
                mesh_elapsed: start.elapsed(),
            });
        }
    };
    let mut volume = volume.lock().unwrap_or_else(|e| e.into_inner());
    if !marker_holes.is_empty() {
        if only_dirty_holes {
            volume.fill_marker_holes_dirty(marker_holes, min_weight);
        } else {
            volume.fill_marker_holes(marker_holes, min_weight);
        }
    }
    let mesh_elapsed = live_surface.update_dirty(&mut volume, min_weight, min_obs_frames)?;
    if live_surface.is_empty() {
        return None;
    }
    let mut buf = recycled.unwrap_or_default();
    let voxel_size_mm = volume.voxel_size_mm;
    let (vertex_count, bounds_mm) = live_surface.write_to_buffer(&mut buf, voxel_size_mm);
    Some(LiveSurfaceUpdate {
        live_cells: None,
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
    volume: &FusionField,
    marker_holes: &[MarkerHole],
    min_weight: f32,
    min_obs_frames: u16,
    min_component_tris: usize,
) -> FinalSurface {
    let start = Instant::now();
    let volume = match volume {
        FusionField::Fixed(volume) => volume,
        FusionField::Adaptive(field) => {
            let mesh = adaptive_mesh(field, min_obs_frames, min_component_tris);
            return FinalSurface {
                live_cells: adaptive_cells(field, &mesh),
                mesh,
                elapsed: start.elapsed(),
            };
        }
    };
    let mut volume = volume.lock().unwrap_or_else(|e| e.into_inner());
    if !marker_holes.is_empty() {
        volume.fill_marker_holes(marker_holes, min_weight);
    }
    // Fixed fusion publishes a point cloud. Keep the same per-voxel evidence
    // as the preview: triangle area is not a validity test for sparse points.
    // Mesh-only island cleanup would compact away even confirmed laser hits.
    let mut mesh = volume.extract_mesh_filtered(min_weight, min_obs_frames, min_component_tris);
    if mesh.vertices.is_empty() && min_weight == 2.0 && min_component_tris == 12 {
        if !marker_holes.is_empty() {
            volume.fill_marker_holes(marker_holes, 1.0);
        }
        mesh = volume.extract_mesh(1.0);
    }
    FinalSurface {
        mesh,
        elapsed: start.elapsed(),
        live_cells: None,
    }
}

fn adaptive_mesh(
    field: &LiveAdaptiveTsdf,
    min_obs_frames: u16,
    min_component_tris: usize,
) -> TsdfMesh {
    // Adaptive uses metric radial weights and no synthetic marker-hole splats.
    // Fixed-volume weight thresholds are not portable; enforce frame support.
    let mut mesh = field.extract(u32::from(min_obs_frames));
    if field.metric_noise_enabled() {
        mesh.filter_metric_islands();
    } else {
        mesh.remove_small_components(min_component_tris.max(1));
    }
    mesh.colors.resize(mesh.vertices.len(), [180, 180, 180]);
    mesh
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
        let result = worker
            .request_final(Vec::new(), 1.0, 1, 0)
            .recv_timeout(Duration::from_secs(5))
            .expect("respawned worker must reply");
        assert!(result.mesh.vertices.is_empty());
    }
}
