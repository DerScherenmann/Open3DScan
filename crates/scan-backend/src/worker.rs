//! The live backend owns capture/reconstruction on a Rust worker; the UI only consumes snapshots.
use super::live::LiveScannerBackend;
use super::performance::Stage;
use scan_api::*;
use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

enum Request {
    Command(UiCommand, Instant),
    Snapshot,
    Stop,
}
struct Snapshot {
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    /// Per-camera delta: `None` means unchanged since previous snapshot; `Some(v)` replaces slot.
    preview_updates: [Option<Option<CameraPreviewFrame>>; 3],
    clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
}
pub struct WorkerBackend {
    tx: SyncSender<Request>,
    rx: Receiver<Snapshot>,
    worker: Option<JoinHandle<()>>,
    preview_cam: Arc<AtomicU8>,
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    previews: [Option<CameraPreviewFrame>; 3],
    clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
    pending: bool,
    /// Set once the worker thread is detected dead (panic/exit); stops futile
    /// sends and surfaces one fatal toast instead of a frozen UI.
    worker_dead: bool,
}
impl WorkerBackend {
    pub fn new() -> Self {
        let (tx, requests) = mpsc::sync_channel(128);
        let (snapshots, rx) = mpsc::sync_channel(1);
        let preview_cam = Arc::new(AtomicU8::new(0));
        let worker_preview_cam = Arc::clone(&preview_cam);
        let worker = std::thread::spawn(move || {
            let mut backend = LiveScannerBackend::new();
            backend.set_preview_camera_handle(worker_preview_cam);
            let mut last = Instant::now();
            let mut revisions = HashMap::new();
            let mut mesh_revisions = HashMap::new();
            let mut preview_ts: [Option<i64>; 3] = [None, None, None];
            loop {
                // After a bounded capture slice, check commands immediately before
                // continuing the backlog. Only an idle capture queue needs a wait.
                let timeout = if backend.capture_yielded {
                    Duration::ZERO
                } else {
                    Duration::from_millis(2)
                };
                let request = match requests.recv_timeout(timeout) {
                    Ok(r) => Some(r),
                    Err(mpsc::RecvTimeoutError::Timeout) => None,
                    Err(_) => break,
                };
                if matches!(request, Some(Request::Stop)) {
                    break;
                }
                if let Some(Request::Command(c, queued)) = request.as_ref() {
                    backend.record_timing(Stage::CommandWait, queued.elapsed());
                    let start = Instant::now();
                    let result = backend.send(c.clone());
                    backend.record_timing(Stage::CommandRun, start.elapsed());
                    if let Err(e) = result {
                        backend.report_error(e);
                    }
                }
                let now = Instant::now();
                backend.tick((now - last).as_secs_f32());
                last = now;
                if matches!(request, Some(Request::Snapshot)) {
                    let start = Instant::now();
                    let state = backend.snapshot();
                    let mut clouds = HashMap::new();
                    let mut meshes = HashMap::new();
                    for n in &state.scene {
                        if let Some(b) = backend.point_cloud_arc(n.id)
                            && revisions.get(&n.id) != Some(&b.revision)
                        {
                            revisions.insert(n.id, b.revision);
                            clouds.insert(n.id, b);
                        }
                        if let Some(b) = backend.mesh_arc(n.id)
                            && mesh_revisions.get(&n.id) != Some(&b.revision)
                        {
                            mesh_revisions.insert(n.id, b.revision);
                            meshes.insert(n.id, b);
                        }
                    }
                    let cams = [PreviewCamera::Ir1, PreviewCamera::Ir2, PreviewCamera::Rgb];
                    let mut preview_updates: [Option<Option<CameraPreviewFrame>>; 3] =
                        [None, None, None];
                    for (idx, cam) in cams.into_iter().enumerate() {
                        let cur = backend.camera_preview(cam);
                        let cur_ts = cur.map(|f| f.timestamp_us);
                        if cur_ts != preview_ts[idx] {
                            preview_ts[idx] = cur_ts;
                            preview_updates[idx] = Some(cur.cloned());
                        }
                    }
                    backend.record_timing(Stage::SnapshotCopy, start.elapsed());
                    if snapshots
                        .send(Snapshot {
                            state,
                            events: backend.poll_events(),
                            preview_updates,
                            clouds,
                            meshes,
                        })
                        .is_err()
                    {
                        break;
                    }
                }
                backend.report_performance();
            }
            if let Err(e) = backend.send(UiCommand::Capture(CaptureCmd::StopScan)) {
                eprintln!("Shutdown: {e}");
            }
        });
        Self {
            tx,
            rx,
            worker: Some(worker),
            preview_cam,
            state: AppStateSnapshot::default(),
            events: Vec::new(),
            previews: [None, None, None],
            clouds: HashMap::new(),
            meshes: HashMap::new(),
            pending: false,
            worker_dead: false,
        }
    }
}
impl ScannerBackend for WorkerBackend {
    fn tick(&mut self, _: f32) {
        match self.rx.try_recv() {
            Ok(mut next) => {
                self.clouds.extend(next.clouds);
                self.meshes.extend(next.meshes);
                self.clouds
                    .retain(|id, _| next.state.scene.iter().any(|n| n.id == *id));
                self.meshes
                    .retain(|id, _| next.state.scene.iter().any(|n| n.id == *id));
                self.state = next.state;
                self.events.append(&mut next.events);
                for (slot, upd) in self.previews.iter_mut().zip(next.preview_updates) {
                    if let Some(frame) = upd {
                        *slot = frame;
                    }
                }
                self.pending = false;
            }
            Err(mpsc::TryRecvError::Empty) => {}
            Err(mpsc::TryRecvError::Disconnected) => {
                // Worker thread died (panic or exit). Stop queueing work and tell
                // the user instead of showing a frozen last-known state forever.
                if !self.worker_dead {
                    self.worker_dead = true;
                    self.events.push(BackendEvent::ToastError(
                        "Backend worker crashed; restart the application to continue".into(),
                    ));
                }
            }
        }
        if !self.worker_dead && !self.pending && self.tx.try_send(Request::Snapshot).is_ok() {
            self.pending = true;
        }
    }
    fn snapshot(&self) -> AppStateSnapshot {
        self.state.clone()
    }
    fn send(&mut self, c: UiCommand) -> Result<(), String> {
        if self.worker_dead {
            return Err("Backend worker crashed; restart the application".into());
        }
        self.tx
            .try_send(Request::Command(c, Instant::now()))
            .map_err(|e| format!("Backend busy/disconnected: {e}"))
    }
    fn poll_events(&mut self) -> Vec<BackendEvent> {
        std::mem::take(&mut self.events)
    }
    fn camera_preview(&self, c: PreviewCamera) -> Option<&CameraPreviewFrame> {
        self.previews[match c {
            PreviewCamera::Ir1 => 0,
            PreviewCamera::Ir2 => 1,
            PreviewCamera::Rgb => 2,
        }]
        .as_ref()
    }
    fn set_preview_camera(&self, c: PreviewCamera) {
        let code = match c {
            PreviewCamera::Ir1 => 0,
            PreviewCamera::Ir2 => 1,
            PreviewCamera::Rgb => 2,
        };
        self.preview_cam.store(code, Ordering::Relaxed);
    }
    fn point_cloud_buffer(&self, id: SceneNodeId) -> Option<&PointCloudBuffer> {
        self.clouds.get(&id).map(Arc::as_ref)
    }
    fn mesh_buffer(&self, id: SceneNodeId) -> Option<&MeshBuffer> {
        self.meshes.get(&id).map(Arc::as_ref)
    }
}
impl Drop for WorkerBackend {
    fn drop(&mut self) {
        // Drain a pending response before joining, so the worker cannot block publishing.
        let _ = self.rx.try_recv();
        let _ = self.tx.send(Request::Stop);
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

impl Default for WorkerBackend {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A dead worker thread (panic or exit) must surface a fatal toast and make
    /// further commands fail loudly instead of freezing the UI on stale state.
    #[test]
    fn dead_worker_thread_surfaces_fatal_error() {
        let mut backend = WorkerBackend::new();
        // End the worker thread the same way a panic does: its snapshot sender
        // drops, disconnecting `rx`.
        let _ = backend.tx.send(Request::Stop);
        if let Some(w) = backend.worker.take() {
            let _ = w.join();
        }
        backend.tick(0.0);
        assert!(backend.worker_dead, "disconnected worker must be detected");
        let events = backend.poll_events();
        assert!(
            events
                .iter()
                .any(|e| matches!(e, BackendEvent::ToastError(_))),
            "fatal toast expected, got {events:?}"
        );
        // Commands must fail loudly, not queue into the void.
        let err = backend
            .send(UiCommand::Capture(CaptureCmd::StartScan))
            .unwrap_err();
        assert!(err.contains("crashed"), "{err}");
        // Ticks after death must not keep queueing snapshot requests.
        backend.tick(0.0);
        backend.tick(0.0);
    }
}
