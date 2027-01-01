//! The live backend owns capture/reconstruction on a Rust worker; the UI only consumes snapshots.
mod trim;

use super::live::LiveScannerBackend;
use super::performance::Stage;
use scan_api::*;
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

type JobToken = Arc<AtomicBool>;
thread_local! {
    static CURRENT_JOB: std::cell::RefCell<Option<JobToken>> = const { std::cell::RefCell::new(None) };
}

pub(crate) fn job_checkpoint() -> Result<(), String> {
    if CURRENT_JOB.with_borrow(|t| t.as_ref().is_some_and(|v| v.load(Ordering::Acquire))) {
        return Err("Berechnung abgebrochen".into());
    }
    Ok(())
}

pub(crate) fn with_job_token<T>(token: Option<JobToken>, f: impl FnOnce() -> T) -> T {
    struct Restore(Option<JobToken>);
    impl Drop for Restore {
        fn drop(&mut self) {
            CURRENT_JOB.replace(self.0.take());
        }
    }
    let _restore = Restore(CURRENT_JOB.replace(token));
    f()
}

fn cancellation_for(cmd: &UiCommand) -> Option<JobToken> {
    let cmd = match cmd {
        UiCommand::WithCloudSource { command, .. } => command.as_ref(),
        other => other,
    };
    match cmd {
        UiCommand::Mesh(
            MeshCmd::FusionPreview(..)
            | MeshCmd::GoalMesh { .. }
            | MeshCmd::PartMesh { .. }
            | MeshCmd::WithHoleLimit { .. }
            | MeshCmd::FeatureMesh { .. }
            | MeshCmd::Precision { action: PrecisionAction::Mesh, .. }
            | MeshCmd::Rebuild { .. }
            | MeshCmd::FusionModel(..)
            | MeshCmd::FusionApply(..),
        ) => Some(Arc::new(AtomicBool::new(false))),
        _ => None,
    }
}

enum Request {
    Command(UiCommand, Instant, Option<(u64, &'static str, Option<JobToken>)>),
    Snapshot,
    Stop,
}
/// Out-of-band stop: the lock protects only the token handoff, never device I/O.
#[derive(Default)]
pub(super) struct CaptureStop(Mutex<StopState>, AtomicBool);

#[derive(Default)]
struct StopState {
    pending: bool,
    latest: Option<Instant>,
    active: Option<Arc<AtomicBool>>,
}

impl CaptureStop {
    pub(super) fn begin_session(&self) -> Result<Arc<AtomicBool>, String> {
        let mut state = self.0.lock().unwrap();
        if state.pending { return Err("Scanner stop pending".into()); }
        let token = Arc::new(AtomicBool::new(false));
        state.active = Some(token.clone());
        Ok(token)
    }

    fn request(&self) {
        let mut state = self.0.lock().unwrap();
        state.pending = true;
        state.latest = Some(Instant::now());
        if let Some(active) = &state.active { active.store(true, Ordering::Release); }
    }

    fn take_pending(&self) -> bool {
        std::mem::take(&mut self.0.lock().unwrap().pending)
    }

    pub(super) fn pending(&self) -> bool { self.0.lock().unwrap().pending }

    fn predates_stop(&self, queued: Instant) -> bool {
        self.0.lock().unwrap().latest.is_some_and(|stop| queued <= stop)
    }
}

#[derive(Clone)]
struct Snapshot {
    completed_operation: u64,
    state: AppStateSnapshot,
    events: Vec<BackendEvent>,
    /// Per-camera delta: `None` means unchanged since previous snapshot; `Some(v)` replaces slot.
    preview_updates: [Option<Option<CameraPreviewFrame>>; 3],
    /// Full geometry presence, independent of node kind; payload maps remain deltas.
    cloud_ids: HashSet<SceneNodeId>,
    mesh_ids: HashSet<SceneNodeId>,
    clouds: HashMap<SceneNodeId, Arc<PointCloudBuffer>>,
    meshes: HashMap<SceneNodeId, Arc<MeshBuffer>>,
}
pub struct WorkerBackend {
    capture_stop: Arc<CaptureStop>,
    operation: Option<(u64, &'static str, Instant)>,
    operation_cancel: Option<JobToken>,
    next_operation: u64,
    running_operation: Arc<AtomicU64>,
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
    disconnected: bool,
}
impl WorkerBackend {
    /// Suspend before the first worker tick, even during slow GPU startup.
    pub fn for_dashboard() -> Self {
        Self::spawn(LiveScannerBackend::for_dashboard)
    }

    pub fn for_dashboard_with_storage(limit_mib: Option<u64>) -> Self {
        Self::spawn_with_storage(LiveScannerBackend::for_dashboard, limit_mib)
    }

    pub fn new() -> Self {
        Self::spawn(LiveScannerBackend::new)
    }

    fn spawn(make_backend: impl FnOnce() -> LiveScannerBackend + Send + 'static) -> Self {
        Self::spawn_with_storage(make_backend, Some(16384))
    }

    fn spawn_with_storage(make_backend: impl FnOnce() -> LiveScannerBackend + Send + 'static, _limit_mib: Option<u64>) -> Self {
        let (tx, requests) = mpsc::sync_channel(128);
        let (snapshots, rx) = mpsc::sync_channel(1);
        let preview_cam = Arc::new(AtomicU8::new(0));
        let running_operation = Arc::new(AtomicU64::new(0));
        let capture_stop = Arc::new(CaptureStop::default());
        let stop_worker = capture_stop.clone();
        let worker_running = Arc::clone(&running_operation);
        let worker_preview_cam = Arc::clone(&preview_cam);
        let worker = std::thread::spawn(move || {
            let mut backend = make_backend();
            #[cfg(not(test))]
            if let Err(e) = scan_slam::ssd::initialize_with_limit(_limit_mib) {
                backend.report_error(format!("SSD recovery disabled: {e}"));
            }
            backend.capture_stop = stop_worker.clone();
            backend.async_capture_finish = true;
            backend.set_preview_camera_handle(worker_preview_cam);
            let mut last = Instant::now();
            let mut revisions = HashMap::new();
            let mut mesh_revisions = HashMap::new();
            let mut preview_ts: [Option<i64>; 3] = [None, None, None];
            let mut completed_operation = 0;
            let mut trim = trim::TrimSchedule::default();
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
                if matches!(request, Some(Request::Stop)) || stop_worker.1.load(Ordering::Acquire) {
                    break;
                }
                if stop_worker.take_pending() {
                    let stop = UiCommand::Capture(CaptureCmd::StopScan);
                    if let Err(error) = backend.send(stop) {
                        backend.report_error(error);
                    }
                }
                if let Some(Request::Command(c, queued, operation)) = request.as_ref() {
                    if matches!(c, UiCommand::Capture(CaptureCmd::StartScan | CaptureCmd::ContinueScan { .. } | CaptureCmd::ToggleScan | CaptureCmd::ListenForStart(_)))
                        && stop_worker.predates_stop(*queued)
                    {
                        continue;
                    }
                    if let Some((id, _, _)) = operation {
                        worker_running.store(*id, Ordering::Release);
                    }
                    backend.record_timing(Stage::CommandWait, queued.elapsed());
                    let start = Instant::now();
                    let token = operation.as_ref().and_then(|op| op.2.clone());
                    let result = with_job_token(token, || {
                        job_checkpoint()?;
                        backend.send(c.clone())
                    });
                    trim.note(c);
                    if result.is_ok() {
                        backend.recovery.note(c);
                    }
                    if result.is_ok()
                        && matches!(
                            c,
                            UiCommand::Project(ProjectCmd::NewProject | ProjectCmd::DiscardProject { .. } | ProjectCmd::OpenProject(_))
                        )
                    {
                        // Project-local IDs/revisions may be reused, including when
                        // New and Open both finish before the next UI snapshot.
                        revisions.clear();
                        mesh_revisions.clear();
                    }
                    backend.record_timing(Stage::CommandRun, start.elapsed());
                    if let Some((id, label, _)) = operation {
                        completed_operation = *id;
                        match &result {
                            Ok(()) if matches!(c, UiCommand::Mesh(scan_api::MeshCmd::FuseAndMesh { .. }
                                | scan_api::MeshCmd::SmoothMesh { .. } | scan_api::MeshCmd::DecimateMesh { .. })) => {}
                            Ok(()) => backend.report_info(format!(
                                "{label} completed ({:.1}s)",
                                start.elapsed().as_secs_f32()
                            )),
                            Err(error) if error == "Berechnung abgebrochen" || error == "Vorschau abgebrochen" => {
                                backend.report_info(format!("{label}: {error}"));
                            }
                            Err(error) => backend.report_error(format!("{label} failed: {error}")),
                        }
                    } else if let Err(e) = result {
                        backend.report_error(e);
                    }
                }
                let now = Instant::now();
                backend.tick((now - last).as_secs_f32());
                backend.tick_journal(now);
                last = now;
                if matches!(request, Some(Request::Snapshot)) {
                    let start = Instant::now();
                    let state = backend.snapshot();
                    backend.poll_recovery(&state);
                    if trim.take_due(&state) {
                        trim::release();
                    }
                    let mut clouds = HashMap::new();
                    let mut meshes = HashMap::new();
                    let mut cloud_ids = HashSet::new();
                    let mut mesh_ids = HashSet::new();
                    for n in &state.scene {
                        if let Some(b) = backend.point_cloud_arc(n.id) {
                            cloud_ids.insert(n.id);
                            if revisions.get(&n.id) != Some(&b.revision) {
                                revisions.insert(n.id, b.revision);
                                clouds.insert(n.id, b);
                            }
                        }
                        if let Some(b) = backend.mesh_arc(n.id) {
                            mesh_ids.insert(n.id);
                            if mesh_revisions.get(&n.id) != Some(&b.revision) {
                                mesh_revisions.insert(n.id, b.revision);
                                meshes.insert(n.id, b);
                            }
                        }
                    }
                    // The consumer drops absent geometry. Forget the same revisions
                    // so history can republish the exact restored Arc/revision.
                    revisions.retain(|id, _| cloud_ids.contains(id));
                    mesh_revisions.retain(|id, _| mesh_ids.contains(id));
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
                            completed_operation,
                            state,
                            events: backend.poll_events(),
                            preview_updates,
                            cloud_ids,
                            mesh_ids,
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
            } else if stop_worker.1.load(Ordering::Acquire) {
                backend.finish_idle_fan();
            }
        });
        Self {
            capture_stop,
            operation: None,
            operation_cancel: None,
            next_operation: 1,
            running_operation,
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
            disconnected: false,
        }
    }
}
impl ScannerBackend for WorkerBackend {
    fn tick(&mut self, _: f32) {
        match self.rx.try_recv() {
            Ok(next) => self.accept_snapshot(next),
            Err(mpsc::TryRecvError::Disconnected) => {
                if !self.disconnected {
                    self.disconnected = true;
                    self.state.active_job = None;
                    self.state.job_cancel = None;
                    self.operation_cancel = None;
                    let label = self.operation.take().map(|(_, label, _)| label).unwrap_or("Backend view");
                    let message = format!("{label} failed: backend worker disconnected");
                    self.state.logs.push(LogEntry {
                        level: LogLevel::Error,
                        message: message.clone(),
                    });
                    self.events.push(BackendEvent::ToastError(message));
                }
                return;
            }
            Err(mpsc::TryRecvError::Empty) => {}
        }
        if !self.pending && self.tx.try_send(Request::Snapshot).is_ok() {
            self.pending = true;
        }
    }
    fn snapshot(&self) -> AppStateSnapshot {
        let mut state = self.state.clone();
        if let Some((id, label, queued)) = self.operation {
            let phase = if self.running_operation.load(Ordering::Acquire) >= id {
                "Läuft"
            } else {
                "Wartet"
            };
            state.job_cancel = self.operation_cancel.clone();
            state.active_job = Some(JobProgress {
                label: format!(
                    "{phase}: {label} · {:.0}s · Bearbeitung gesperrt; Kamera frei",
                    queued.elapsed().as_secs_f32()
                ),
                fraction: None,
            });
        }
        state
    }
    fn send(&mut self, c: UiCommand) -> Result<(), String> {
        if matches!(c, UiCommand::Capture(CaptureCmd::StopScan)) {
            self.capture_stop.request();
            return Ok(());
        }
        if self.disconnected {
            return Err("Backend worker crashed or disconnected; restart the application".into());
        }
        if matches!(c, UiCommand::Mesh(MeshCmd::CancelJob)) {
            let stop = if self.operation.is_some() {
                self.operation_cancel.as_ref()
            } else {
                self.state.job_cancel.as_ref()
            }.ok_or("No cancellable job running")?;
            stop.store(true, Ordering::Release);
            return Ok(());
        }
        if matches!(c, UiCommand::Mesh(MeshCmd::FusionCancel)) {
            return self.tx.try_send(Request::Command(c, Instant::now(), None))
                .map_err(|e| format!("Backend busy/disconnected: {e}"));
        }
        if let Some((_, label, _)) = self.operation
            && !matches!(
                &c,
                UiCommand::Scene(
                    SceneCmd::SelectNode(_)
                        | SceneCmd::SelectArchivedVariant(_)
                        | SceneCmd::ShowArchivedVariant(_)
                        | SceneCmd::SetNodeVisible(_, _)
                        | SceneCmd::SetSelectionTool(_)
                        | SceneCmd::SetShadingMode(_)
                ) | UiCommand::Capture(CaptureCmd::StopScan | CaptureCmd::CancelStartListener | CaptureCmd::SetIdleButtonsSuspended(_))
            )
        {
            return Err(format!(
                "{label} läuft bereits. Bitte warten; der Befehl wurde nicht eingereiht. Die Kamera bleibt bedienbar."
            ));
        }
        let label = match &c {
            UiCommand::Capture(CaptureCmd::SetMarkerRole { .. }) => Some("Markerrolle ändern"),
            UiCommand::Capture(CaptureCmd::DeleteScanMarkers { .. }) => Some("Scanmarker löschen"),
            UiCommand::Capture(CaptureCmd::SeekScan { .. }) => Some("Messstand rekonstruieren"),
            UiCommand::Capture(CaptureCmd::BalanceScan { .. }) => Some("Messdichte ausgleichen"),
            UiCommand::Capture(CaptureCmd::ContinueScan { .. }) => Some("Scan fortsetzen"),
            UiCommand::Mesh(scan_api::MeshCmd::FusionPreview(..)) => Some("Fusion · Vorschau"),
            UiCommand::Mesh(scan_api::MeshCmd::FusionApply(..)) => Some("Fusion · Punktwolke"),
            UiCommand::Mesh(scan_api::MeshCmd::FusionModel(..)) => Some("Fusion · Modell"),
            UiCommand::Mesh(_) | UiCommand::WithCloudSource { .. } => Some("Mesh processing"),
            UiCommand::Edit(_) => Some("Point cloud editing"),
            UiCommand::Metrology(_) => Some("Metrology"),
            UiCommand::Project(_) => Some("Project operation"),
            UiCommand::Scene(
                SceneCmd::Undo
                | SceneCmd::Redo
                | SceneCmd::DeleteNode(_)
                | SceneCmd::RenameNode(_, _),
            ) => Some("Scene change"),
            _ => None,
        };
        let queued = Instant::now();
        let ticket = label.map(|label| (self.next_operation, label, cancellation_for(&c)));
        self.tx
            .try_send(Request::Command(c, queued, ticket.clone()))
            .map_err(|e| format!("Backend busy/disconnected: {e}"))?;
        if let Some((id, label, token)) = ticket {
            self.operation_cancel = token;
            self.operation = Some((id, label, queued));
            self.next_operation += 1;
        }
        Ok(())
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
impl WorkerBackend {
    fn accept_snapshot(&mut self, mut next: Snapshot) {
        // A pre-command snapshot must not clear locally visible busy state.
        if self
            .operation
            .is_some_and(|(id, _, _)| next.completed_operation >= id)
        {
            self.operation = None;
            self.operation_cancel = None;
        }
        self.clouds.extend(next.clouds);
        self.meshes.extend(next.meshes);
        self.clouds
            .retain(|id, _| next.cloud_ids.contains(id));
        self.meshes
            .retain(|id, _| next.mesh_ids.contains(id));
        self.state = next.state;
        self.events.append(&mut next.events);
        for (slot, upd) in self.previews.iter_mut().zip(next.preview_updates) {
            if let Some(frame) = upd {
                *slot = frame;
            }
        }
        self.pending = false;
    }
}
impl Drop for WorkerBackend {
    fn drop(&mut self) {
        self.capture_stop.request();
        self.capture_stop.1.store(true, Ordering::Release);
        // Disconnect the response channel; a full snapshot channel must never
        // hold the worker inside send() while Drop waits for it.
        let (_, dead) = mpsc::sync_channel(0);
        drop(std::mem::replace(&mut self.rx, dead));
        let _ = self.tx.try_send(Request::Stop);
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
    use scan_io::project::{ProjectNode, ProjectNodeKind, RaptorProject};

    #[test]
    fn cancel_mesh_bypasses_fifo_and_does_not_cancel_next_or_capture() {
        let (tx, rx) = mpsc::channel();
        let mut worker = WorkerBackend::spawn(move || {
            let _ = rx.recv_timeout(Duration::from_secs(3));
            LiveScannerBackend::offline()
        });
        let hardware = worker.capture_stop.begin_session().unwrap();
        let goal = || UiCommand::Mesh(MeshCmd::GoalMesh {
            source: SceneNodeId(1),
            goals: Default::default(),
            topology: None,
            method: None,
        });
        worker.send(goal()).unwrap();
        let first = worker.snapshot().job_cancel.unwrap();
        worker.send(UiCommand::Mesh(MeshCmd::CancelJob)).unwrap();
        assert!(first.load(Ordering::Acquire));
        assert!(!hardware.load(Ordering::Acquire));
        tx.send(()).unwrap();
        let done = wait_idle(&mut worker);
        assert!(done.job_cancel.is_none());
        assert!(done.logs.iter().any(|e| e.message.contains("abgebrochen")));
        worker.send(goal()).unwrap();
        let second = worker.snapshot().job_cancel.unwrap();
        assert!(!second.load(Ordering::Acquire));
        assert!(!Arc::ptr_eq(&first, &second));
        wait_idle(&mut worker);
        worker.send(UiCommand::Project(ProjectCmd::NewProject)).unwrap();
        assert!(worker.snapshot().job_cancel.is_none());
    }

    #[test]
    fn disarm_signals_capture_even_while_worker_is_blocked_and_queue_is_full() {
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        let mut worker = WorkerBackend::spawn(move || {
            entered_tx.send(()).unwrap();
            release_rx.recv().unwrap();
            LiveScannerBackend::new()
        });
        entered_rx.recv_timeout(Duration::from_secs(2)).unwrap();
        let token = worker.capture_stop.begin_session().unwrap();
        for _ in 0..128 { worker.tx.try_send(Request::Snapshot).unwrap(); }
        let result = worker.send(UiCommand::Capture(CaptureCmd::StopScan));
        let cancelled = token.load(Ordering::Acquire);
        let _ = release_tx.send(());
        assert!(result.is_ok());
        assert!(cancelled, "hardware cancellation must not wait on the processing worker or command FIFO");
    }

    fn snapshot(worker: &mut WorkerBackend) -> Snapshot {
        if worker.pending {
            let next = worker.rx.recv_timeout(Duration::from_secs(5)).unwrap();
            worker.accept_snapshot(next);
        }
        worker.tx.send(Request::Snapshot).unwrap();
        let next = worker.rx.recv_timeout(Duration::from_secs(5)).unwrap();
        worker.accept_snapshot(next.clone());
        next
    }

    fn wait_idle(worker: &mut WorkerBackend) -> AppStateSnapshot {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            worker.tick(0.0);
            let state = worker.snapshot();
            if state.active_job.is_none() {
                return state;
            }
            assert!(Instant::now() < deadline, "operation did not finish");
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    fn history_worker(name: &str) -> (WorkerBackend, SceneNodeId, std::path::PathBuf) {
        let path = std::env::temp_dir().join(format!("worker-history-{name}-{}.raptor-proj", std::process::id()));
        let (mut store, mut state, source, _) = crate::ops::source_workflow_tests::archive_fixture();
        // Persist the real retained source, not a fabricated geometry buffer.
        assert!(store.undo(&mut state, &mut Vec::new()));
        crate::ops::handle_project_cmd(&mut store, &mut state, &mut Vec::new(), ProjectCmd::SaveProject(path.clone())).unwrap();
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
        snapshot(&mut worker);
        worker.send(UiCommand::Mesh(MeshCmd::GoalMesh {
            source,
            goals: MeshGoals {
                edge_sharpness: 0.0, surface_smoothness: 0.0, roundness: 0.0,
                contour_closing: 0.0, simplification: 0.0, ..MeshGoals::BALANCED
            },
            topology: None,
            method: None,
        })).unwrap();
        let created = snapshot(&mut worker);
        assert!(created.state.mesh_report.as_ref().unwrap().used_retained_volume);
        assert_eq!(created.state.archived_variants.len(), 1);
        assert!(created.state.selected_archive_detail.is_some());
        (worker, source, path)
    }

    fn assert_history_metadata(before: &AppStateSnapshot, after: &AppStateSnapshot) {
        assert_eq!(format!("{:?}", before.scene), format!("{:?}", after.scene));
        assert_eq!(before.active_node, after.active_node);
        assert_eq!(before.mesh_report_node, after.mesh_report_node);
        assert_eq!(format!("{:?}", before.mesh_report), format!("{:?}", after.mesh_report));
        assert_eq!(before.archived_variants, after.archived_variants);
        assert_eq!(before.selected_archived_variant, after.selected_archived_variant);
        assert_eq!(before.selected_archive_detail, after.selected_archive_detail);
    }

    fn assert_restored_mesh(worker: &mut WorkerBackend, result: SceneNodeId, original: &Arc<MeshBuffer>) {
        let restored = worker.mesh_buffer(result).expect("restored mesh must reach the consumer");
        assert_eq!(restored.revision, original.revision);
        assert_eq!(restored.positions, original.positions);
        assert_eq!(restored.normals, original.normals);
        assert_eq!(restored.indices, original.indices);
        assert_eq!(restored.quad_indices, original.quad_indices);
        // Deviation unknowns are NaNs: compare bits rather than float equality.
        assert_eq!(restored.deviation_mm.as_ref().map(|v| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>()),
            original.deviation_mm.as_ref().map(|v| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>()));
        assert!(Arc::ptr_eq(&worker.meshes[&result], original));
        let unchanged = snapshot(worker);
        assert!(unchanged.meshes.is_empty() && unchanged.clouds.is_empty(), "unchanged snapshots stay incremental");
    }

    #[test]
    fn history_publication_creation_undo_consumed_redo_restores_mesh() {
        let (mut worker, _, path) = history_worker("creation");
        let before = worker.snapshot();
        let result = before.active_node.unwrap();
        let original = worker.meshes[&result].clone();
        worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        let removed = snapshot(&mut worker);
        assert!(!removed.state.scene.iter().any(|n| n.id == result));
        assert!(worker.mesh_buffer(result).is_none());
        assert!(removed.state.archived_variants.is_empty());
        worker.send(UiCommand::Scene(SceneCmd::Redo)).unwrap();
        let restored = snapshot(&mut worker);
        assert_history_metadata(&before, &restored.state);
        assert_restored_mesh(&mut worker, result, &original);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn history_publication_result_delete_consumed_undo_restores_mesh() {
        let (mut worker, _, path) = history_worker("result-delete");
        let before = worker.snapshot();
        let result = before.active_node.unwrap();
        let original = worker.meshes[&result].clone();
        worker.send(UiCommand::Scene(SceneCmd::DeleteNode(result))).unwrap();
        let removed = snapshot(&mut worker);
        assert!(!removed.state.scene.iter().any(|n| n.id == result));
        assert!(worker.mesh_buffer(result).is_none());
        assert!(removed.state.archived_variants.is_empty());
        worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        let restored = snapshot(&mut worker);
        assert_history_metadata(&before, &restored.state);
        assert_restored_mesh(&mut worker, result, &original);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn history_publication_source_delete_consumed_undo_restores_cloud_and_retained_state() {
        let (mut worker, source, path) = history_worker("source-delete");
        let before = worker.snapshot();
        let result = before.active_node.unwrap();
        let mesh = worker.meshes[&result].clone();
        let cloud = worker.clouds[&source].clone();
        worker.send(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
        snapshot(&mut worker);
        let saved = std::fs::read(&path).unwrap();
        worker.send(UiCommand::Scene(SceneCmd::DeleteNode(source))).unwrap();
        let removed = snapshot(&mut worker);
        assert!(!removed.state.scene.iter().any(|n| n.id == source));
        assert!(worker.point_cloud_buffer(source).is_none());
        assert_eq!(removed.state.archived_variants, before.archived_variants);
        assert_eq!(removed.state.selected_archive_detail, before.selected_archive_detail);
        worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        let restored = snapshot(&mut worker);
        assert_history_metadata(&before, &restored.state);
        let buffer = worker.point_cloud_buffer(source).expect("restored cloud must reach the consumer");
        assert_eq!(buffer.revision, cloud.revision);
        assert_eq!(format!("{:?}", buffer), format!("{:?}", cloud));
        assert!(Arc::ptr_eq(&worker.clouds[&source], &cloud));
        assert_restored_mesh(&mut worker, result, &mesh);
        worker.send(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
        snapshot(&mut worker);
        assert_eq!(std::fs::read(&path).unwrap(), saved, "retained TSDF and archive remain byte-exact through source deletion/Undo");
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn lifecycle_worker_selection_is_project_bound_lightweight_and_view_only() {
        let path = std::env::temp_dir().join(format!("worker-lifecycle-{}.raptor-proj", std::process::id()));
        let (mut store, mut state, source, result) = crate::ops::source_workflow_tests::archive_fixture();
        crate::ops::handle_project_cmd(&mut store, &mut state, &mut Vec::new(), ProjectCmd::SaveProject(path.clone())).unwrap();
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
        let opened = wait_idle(&mut worker);
        assert_eq!(opened.archived_variants.len(), 1);
        let intent = ArchivedVariantSelection { project_epoch: opened.project_epoch, result_node: result, iteration_id: opened.archived_variants[0].iteration_id };
        let report = format!("{:?}", opened.mesh_report);
        let geometry = worker.meshes.get(&result).unwrap().clone();
        worker.send(UiCommand::Scene(SceneCmd::SelectNode(Some(source)))).unwrap();
        snapshot(&mut worker);
        worker.send(UiCommand::Scene(SceneCmd::SelectArchivedVariant(intent))).unwrap();
        assert!(worker.snapshot().active_job.is_none(), "view-only selection is not fusion");
        let selected = snapshot(&mut worker).state;
        assert_eq!(selected.active_node, Some(result));
        assert_eq!(selected.selected_archived_variant, Some(intent));
        assert_eq!(format!("{:?}", selected.mesh_report), report);
        assert!(Arc::ptr_eq(&geometry, &worker.meshes.get(&result).unwrap().clone()));
        assert_eq!(selected.can_undo, opened.can_undo);
        worker.send(UiCommand::Scene(SceneCmd::RenameNode(result, "renamed archive".into()))).unwrap();
        wait_idle(&mut worker);
        worker.send(UiCommand::Scene(SceneCmd::SetNodeVisible(result, false))).unwrap();
        let display_only = snapshot(&mut worker).state;
        assert_eq!(display_only.archived_variants, opened.archived_variants);
        assert_eq!(display_only.selected_archive_detail, opened.selected_archive_detail);
        assert_eq!(format!("{:?}", display_only.mesh_report), report);
        assert!(Arc::ptr_eq(&geometry, &worker.meshes[&result]));
        worker.send(UiCommand::Project(ProjectCmd::NewProject)).unwrap();
        let empty = wait_idle(&mut worker);
        assert!(empty.archived_variants.is_empty());
        assert!(empty.selected_archived_variant.is_none());
        assert!(empty.project_epoch > opened.project_epoch);
        // A different project at the same path deliberately reuses IDs/revisions.
        let (mut second_store, mut second_state, _, second_result) = crate::ops::source_workflow_tests::archive_fixture_with_offset(20.0);
        assert_eq!(second_result, result);
        second_state.scene.iter_mut().find(|n| n.id == result).unwrap().name = "Project B".into();
        crate::ops::handle_project_cmd(&mut second_store, &mut second_state, &mut Vec::new(), ProjectCmd::SaveProject(path.clone())).unwrap();
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
        // This view intent is allowed to queue while Open is busy, but may not
        // select the new project's reused IDs when it reaches the worker.
        worker.send(UiCommand::Scene(SceneCmd::SelectArchivedVariant(intent))).unwrap();
        assert!(worker.snapshot().active_job.is_some());
        let reopened = wait_idle(&mut worker);
        assert!(reopened.project_epoch > empty.project_epoch);
        assert_eq!(reopened.selected_archive_detail, second_state.selected_archive_detail);
        assert_eq!(reopened.archived_variants, second_state.archived_variants);
        assert_ne!(reopened.archived_variants, opened.archived_variants);
        assert_eq!(format!("{:?}", reopened.mesh_report), format!("{:?}", second_state.mesh_report));
        assert_eq!(worker.meshes[&result].revision, geometry.revision);
        assert_ne!(worker.meshes[&result].positions, geometry.positions);
        assert!(reopened.scene.iter().any(|n| n.name == "Project B"));
        let before = format!("{:?}", reopened.mesh_report);
        worker.send(UiCommand::Scene(SceneCmd::SelectNode(Some(source)))).unwrap();
        snapshot(&mut worker);
        worker.send(UiCommand::Scene(SceneCmd::SelectArchivedVariant(intent))).unwrap();
        let rejected = snapshot(&mut worker).state;
        assert_eq!(rejected.active_node, Some(source));
        assert_eq!(format!("{:?}", rejected.mesh_report), before);
        assert!(worker.poll_events().iter().any(|e| matches!(e, BackendEvent::ToastError(s) if s.contains("project"))));
        let current = ArchivedVariantSelection {project_epoch: rejected.project_epoch, ..intent};
        worker.send(UiCommand::Scene(SceneCmd::SelectArchivedVariant(current))).unwrap();
        assert_eq!(snapshot(&mut worker).state.selected_archived_variant, Some(current));
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn archived_show_is_atomic_epoch_bound_and_preserves_geometry() {
        let path = std::env::temp_dir().join(format!("worker-paired-show-{}.raptor-proj", std::process::id()));
        let (mut store, mut state, source, a) = crate::ops::source_workflow_tests::archive_fixture();
        crate::ops::handle_mesh_cmd(&mut store, &mut state, &mut Vec::new(), MeshCmd::GoalMesh {
            source, goals: MeshGoals::BALANCED, topology: None, method: None,
        }).unwrap();
        let b = state.active_node.unwrap();
        let expected_reports: HashMap<_,_> = [a,b].into_iter().map(|id| {
            let selection = ArchivedVariantSelection {project_epoch: state.project_epoch, result_node: id, iteration_id: store.iterations[&id][0].id};
            store.select_archived_variant(&mut state, selection).unwrap();
            (id, (format!("{:?}", state.mesh_report), state.selected_archive_detail.clone()))
        }).collect();
        state.scene.iter_mut().find(|n| n.id == a).unwrap().visible = false;
        crate::ops::handle_project_cmd(&mut store, &mut state, &mut Vec::new(), ProjectCmd::SaveProject(path.clone())).unwrap();
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
        let opened = snapshot(&mut worker).state;
        let selection = |id| ArchivedVariantSelection {
            project_epoch: opened.project_epoch, result_node: id,
            iteration_id: opened.archived_variants.iter().find(|v| v.result_node == id).unwrap().iteration_id,
        };
        let geometry = worker.meshes.clone();
        let cloud = worker.clouds[&source].clone();
        let persisted_before = RaptorProject::load(std::fs::File::open(&path).unwrap()).unwrap();
        let mut request = ArchivedVariantShow { selection: selection(a), peer: Some(selection(b)), request_id: 1 };
        for (number, target, peer) in [(1,a,b),(2,b,a),(3,a,b)] {
            request = ArchivedVariantShow { selection: selection(target), peer: Some(selection(peer)), request_id: number };
            worker.send(UiCommand::Scene(SceneCmd::ShowArchivedVariant(request))).unwrap();
            assert!(worker.snapshot().active_job.is_none());
            let shown = snapshot(&mut worker).state;
            assert_eq!(shown.archived_variant_show, Some(request));
            assert_eq!(shown.mesh_report_node, Some(target));
            assert_eq!(shown.selected_archive_detail.as_ref().unwrap().result_node, target);
            assert_eq!(format!("{:?}", shown.mesh_report), expected_reports[&target].0);
            assert_eq!(shown.selected_archive_detail, expected_reports[&target].1);
            assert!(shown.scene.iter().find(|n| n.id == target).unwrap().visible);
            assert!(!shown.scene.iter().find(|n| n.id == peer).unwrap().visible);
            assert_eq!(shown.scene.iter().find(|n| n.id == source).unwrap().visible, opened.scene.iter().find(|n| n.id == source).unwrap().visible);
            assert_eq!(shown.archived_variants, opened.archived_variants);
            assert_eq!(shown.can_undo, opened.can_undo);
            assert!(Arc::ptr_eq(&worker.clouds[&source], &cloud));
            for id in [a,b] { assert!(Arc::ptr_eq(&worker.meshes[&id], &geometry[&id])); }
        }
        for bad in [
            ArchivedVariantShow {peer: Some(selection(a)), ..request},
            ArchivedVariantShow {selection: ArchivedVariantSelection {iteration_id: u64::MAX, ..selection(a)}, ..request},
            ArchivedVariantShow {peer: Some(ArchivedVariantSelection {iteration_id: u64::MAX, ..selection(b)}), ..request},
            ArchivedVariantShow {peer: Some(ArchivedVariantSelection {project_epoch: u64::MAX, ..selection(b)}), ..request},
        ] {
            let before = worker.snapshot();
            worker.send(UiCommand::Scene(SceneCmd::ShowArchivedVariant(bad))).unwrap();
            let after = snapshot(&mut worker).state;
            assert_history_metadata(&before, &after);
            assert_eq!(after.archived_variant_show, before.archived_variant_show);
            assert!(worker.poll_events().iter().any(|e| matches!(e, BackendEvent::ToastError(_))));
        }
        worker.send(UiCommand::Project(ProjectCmd::SaveProject(path.clone()))).unwrap();
        snapshot(&mut worker);
        let persisted_after = RaptorProject::load(std::fs::File::open(&path).unwrap()).unwrap();
        assert!(!persisted_before.nodes.iter().find(|n| n.id == source.0).unwrap().reconstruction.is_empty());
        for before in &persisted_before.nodes {
            let after = persisted_after.nodes.iter().find(|n| n.id == before.id).unwrap();
            assert_eq!(before.reconstruction, after.reconstruction, "view switches preserve retained source bytes");
            assert_eq!(before.iterations, after.iterations, "view switches preserve complete archive bytes/history");
        }
        // Open is deliberately still locally busy when the stale view is queued.
        let (mut second_store, mut second_state, second_source, second_a) = crate::ops::source_workflow_tests::archive_fixture_with_offset(20.0);
        crate::ops::handle_mesh_cmd(&mut second_store, &mut second_state, &mut Vec::new(), MeshCmd::GoalMesh {
            source: second_source, goals: MeshGoals::BALANCED, topology: None, method: None,
        }).unwrap();
        assert_eq!((second_source,second_a,second_state.active_node), (source,a,Some(b)));
        second_state.scene.iter_mut().find(|n| n.id == a).unwrap().visible = false;
        crate::ops::handle_project_cmd(&mut second_store, &mut second_state, &mut Vec::new(), ProjectCmd::SaveProject(path.clone())).unwrap();
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(path.clone()))).unwrap();
        worker.send(UiCommand::Scene(SceneCmd::ShowArchivedVariant(request))).unwrap();
        let reopened = snapshot(&mut worker).state;
        assert_ne!(reopened.project_epoch, opened.project_epoch);
        assert_eq!(reopened.active_node, opened.active_node);
        assert_eq!(reopened.mesh_report_node, opened.mesh_report_node);
        assert_eq!(reopened.selected_archive_detail, second_state.selected_archive_detail);
        assert_eq!(format!("{:?}", reopened.mesh_report), format!("{:?}", second_state.mesh_report));
        assert_ne!(reopened.archived_variants, opened.archived_variants);
        for id in [source,a,b] {
            assert_eq!(reopened.scene.iter().find(|n| n.id == id).unwrap().visible, opened.scene.iter().find(|n| n.id == id).unwrap().visible);
        }
        assert_ne!(reopened.archived_variant_show, Some(request));
        let missing = path.with_extension("missing-project");
        assert!(!missing.exists());
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(missing))).unwrap();
        let failed_open = snapshot(&mut worker).state;
        assert_eq!(failed_open.project_epoch, reopened.project_epoch);
        assert_history_metadata(&reopened, &failed_open);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn pending_operation_is_immediately_visible_and_rejects_stale_edits() {
        let (release, gate) = mpsc::channel();
        let mut worker = WorkerBackend::spawn(move || {
            let _ = gate.recv_timeout(Duration::from_secs(5));
            LiveScannerBackend::offline()
        });
        worker.tx.send(Request::Snapshot).unwrap();
        worker
            .send(UiCommand::Mesh(MeshCmd::GoalMesh {
                source: SceneNodeId(999),
                goals: MeshGoals::BALANCED,
                topology: None,
                method: None,
            }))
            .unwrap();
        let pending = worker.snapshot();
        let conflict = worker.send(UiCommand::Edit(EditCmd::DeleteSelectedPoints));
        let navigation = worker.send(UiCommand::Scene(SceneCmd::SelectNode(None)));
        release.send(()).unwrap();
        assert!(
            pending.active_job.is_some(),
            "enqueued geometry must be visible before any worker snapshot"
        );
        let pending_job = pending.active_job.unwrap();
        assert!(pending_job.label.starts_with("Wartet:"));
        assert_eq!(pending_job.fraction, None, "no invented percentage");
        assert!(
            conflict.is_err(),
            "stale edits must not queue behind geometry"
        );
        assert!(navigation.is_ok(), "scene navigation remains available");
        let old = worker.rx.recv_timeout(Duration::from_secs(5)).unwrap();
        worker.accept_snapshot(old);
        assert!(
            worker.snapshot().active_job.is_some(),
            "old snapshots must not clear pending operation state"
        );
        let failed = wait_idle(&mut worker);
        assert!(failed.logs.iter().any(|e| e.level == LogLevel::Error));
        worker
            .send(UiCommand::Project(ProjectCmd::NewProject))
            .unwrap();
        assert!(worker.snapshot().active_job.is_some());
        let succeeded = wait_idle(&mut worker);
        assert!(
            succeeded
                .logs
                .iter()
                .any(|e| e.message.contains("completed")),
            "successful operation must leave explicit completion feedback"
        );
    }

    #[test]
    fn failed_enqueue_does_not_leave_an_operation_busy() {
        let (tx, requests) = mpsc::sync_channel(0);
        drop(requests);
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker.tx = tx;
        assert!(
            worker
                .send(UiCommand::Project(ProjectCmd::NewProject))
                .is_err()
        );
        assert!(worker.snapshot().active_job.is_none());
    }

    #[test]
    fn disconnected_worker_reports_failure_for_light_view_requests_once() {
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        assert!(worker.operation.is_none());
        let (sender, receiver) = mpsc::sync_channel(1);
        drop(sender);
        worker.rx = receiver;
        worker.tick(0.0);
        assert!(worker.poll_events().iter().any(|e| matches!(e, BackendEvent::ToastError(s) if s.contains("disconnected"))));
        worker.tick(0.0);
        assert!(worker.poll_events().is_empty(), "disconnect must not flood the UI");
    }

    #[test]
    fn disconnected_worker_clears_busy_with_an_explicit_failure() {
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker
            .send(UiCommand::Project(ProjectCmd::NewProject))
            .unwrap();
        let (sender, receiver) = mpsc::sync_channel(1);
        drop(sender);
        worker.rx = receiver;
        worker.tick(0.0);
        let failed = worker.snapshot();
        assert!(
            failed.active_job.is_none(),
            "disconnection must not leave the UI busy forever"
        );
        assert!(failed.logs.iter().any(|e| e.level == LogLevel::Error));
    }

    fn fixture(name: &str, x: f32) -> std::path::PathBuf {
        let path =
            std::env::temp_dir().join(format!("worker-{name}-{}.raptor-proj", std::process::id()));
        let nodes = [ProjectNodeKind::PointCloud, ProjectNodeKind::Mesh]
            .into_iter()
            .enumerate()
            .map(|(i, kind)| ProjectNode {
                id: i as u64 + 1,
                name: name.into(),
                kind,
                visible: true,
                locked: false,
                transform: crate::ops::identity_mat4(),
                positions: vec![[x, 0.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]],
                colors: vec![[255; 3]],
                indices: Vec::new(),
                uvs: Vec::new(),
                point_spacing_mm: 1.0,
                markers: Vec::new(),
                deviation_mm: None,
                cross_section: Vec::new(),
                reconstruction: Vec::new(),
                quality: None,
                quads: Vec::new(),
                iterations: Vec::new(),
            })
            .collect();
        RaptorProject {
            active_node_id: Some(1),
            nodes,
        }
        .save(std::fs::File::create(&path).unwrap())
        .unwrap();
        path
    }

    #[test]
    #[ignore = "read-only real project probe; set SCAN_DIAGNOSTIC_PROJECT"]
    fn real_project_opens_with_editable_selection_and_edits_in_memory() {
        let path = std::env::var_os("SCAN_DIAGNOSTIC_PROJECT").expect("SCAN_DIAGNOSTIC_PROJECT");
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        let start = Instant::now();
        worker
            .send(UiCommand::Project(ProjectCmd::OpenProject(path.into())))
            .unwrap();
        let opened = snapshot(&mut worker);
        let id = opened.state.active_node.expect("active node");
        let node = opened.state.scene.iter().find(|n| n.id == id).unwrap();
        println!(
            "open={:?} active={:?} kind={:?} visible={} locked={} points={}",
            start.elapsed(),
            id,
            node.kind,
            node.visible,
            node.locked,
            node.vertex_count
        );
        assert_eq!(node.kind, SceneNodeKind::PointCloud);
        assert!(node.visible && !node.locked);
        let count = opened.clouds[&id].positions.len();
        worker
            .send(UiCommand::Edit(EditCmd::SelectPoints {
                target: id,
                indices: vec![0],
                additive: false,
                deselect: false,
            }))
            .unwrap();
        let selected = snapshot(&mut worker);
        assert!(selected.clouds[&id].selected[0]);
        worker
            .send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
            .unwrap();
        let deleted = snapshot(&mut worker);
        assert_eq!(deleted.clouds[&id].positions.len(), count - 1);
        worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        let restored = snapshot(&mut worker);
        assert_eq!(restored.clouds[&id].positions.len(), count);
        assert!(
            !restored
                .state
                .logs
                .iter()
                .any(|e| e.level == LogLevel::Error)
        );
        println!(
            "select/delete/undo completed in {:?}; source file never saved",
            start.elapsed()
        );
        if std::env::var_os("SCAN_DIAGNOSTIC_GOAL_MESH").is_some() {
            let mesh_start = Instant::now();
            worker
                .send(UiCommand::Mesh(MeshCmd::GoalMesh {
                    source: id,
                    goals: MeshGoals::BALANCED,
                    topology: Some(MeshOutputTopology::Triangles),
                    method: Some(ReconstructionMethod::SurfaceNets),
                }))
                .unwrap();
            worker.tx.send(Request::Snapshot).unwrap();
            assert!(worker.snapshot().active_job.is_some());
            assert!(
                worker
                    .send(UiCommand::Edit(EditCmd::DeleteSelectedPoints))
                    .is_err()
            );
            let result = match worker.rx.recv_timeout(Duration::from_millis(100)) {
                Ok(result) => result,
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    println!("snapshot queued behind GoalMesh has not arrived after 100ms");
                    let busy = worker.snapshot().active_job.unwrap();
                    assert!(busy.label.starts_with("Läuft:"));
                    assert!(busy.fraction.is_none());
                    worker.rx.recv_timeout(Duration::from_secs(600)).unwrap()
                }
                Err(error) => panic!("worker disconnected: {error}"),
            };
            for log in &result.state.logs {
                println!("{:?}: {}", log.level, log.message);
            }
            println!(
                "GoalMesh+queued snapshot elapsed={:?}",
                mesh_start.elapsed()
            );
            assert!(!result.state.logs.iter().any(|e| e.level == LogLevel::Error));
            let mesh_id = result.state.active_node.expect("active mesh");
            let mesh = result.meshes.get(&mesh_id).expect("new mesh buffer");
            assert!(!mesh.indices.is_empty());
            println!(
                "mesh={:?} vertices={} triangles={}",
                mesh_id,
                mesh.positions.len(),
                mesh.indices.len()
            );
            worker.accept_snapshot(result);
            assert!(worker.snapshot().active_job.is_none());
        }
    }

    #[test]
    fn history_publication_open_kind_replacement_removes_stale_sibling_buffers() {
        let a = fixture("kind-a", 1.0);
        let b = fixture("kind-b", 9.0);
        let mut project = RaptorProject::load(std::fs::File::open(&b).unwrap()).unwrap();
        project.nodes[0].kind = ProjectNodeKind::CadReference;
        project.nodes[1].kind = ProjectNodeKind::PointCloud;
        project.save(std::fs::File::create(&b).unwrap()).unwrap();
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(a.clone()))).unwrap();
        snapshot(&mut worker);
        assert!(worker.point_cloud_buffer(SceneNodeId(1)).is_some());
        assert!(worker.mesh_buffer(SceneNodeId(2)).is_some());
        worker.send(UiCommand::Project(ProjectCmd::OpenProject(b.clone()))).unwrap();
        snapshot(&mut worker);
        assert!(worker.point_cloud_buffer(SceneNodeId(1)).is_none(), "CAD replacement must remove old cloud");
        assert!(worker.mesh_buffer(SceneNodeId(2)).is_none(), "cloud replacement must remove old mesh");
        assert_eq!(worker.mesh_buffer(SceneNodeId(1)).unwrap().positions[0][0], 9.0);
        assert_eq!(worker.point_cloud_buffer(SceneNodeId(2)).unwrap().positions[0][0], 9.0);
        let unchanged = snapshot(&mut worker);
        assert!(unchanged.meshes.is_empty() && unchanged.clouds.is_empty());
        worker.send(UiCommand::Scene(SceneCmd::DeleteNode(SceneNodeId(1)))).unwrap();
        snapshot(&mut worker);
        assert!(worker.mesh_buffer(SceneNodeId(1)).is_none());
        worker.send(UiCommand::Scene(SceneCmd::Undo)).unwrap();
        snapshot(&mut worker);
        assert_eq!(worker.mesh_buffer(SceneNodeId(1)).unwrap().positions[0][0], 9.0, "CAD mesh restores too");
        std::fs::remove_file(a).unwrap();
        std::fs::remove_file(b).unwrap();
    }

    #[test]
    fn new_then_open_resends_reused_cloud_and_mesh_ids() {
        // The disconnected factory never discovers, opens or starts a scanner.
        let mut worker = WorkerBackend::spawn(LiveScannerBackend::offline);
        let a = fixture("freshness-a", 1.0);
        let b = fixture("freshness-b", 9.0);
        worker
            .send(UiCommand::Project(ProjectCmd::OpenProject(a.clone())))
            .unwrap();
        let first = snapshot(&mut worker);
        assert_eq!(first.clouds[&SceneNodeId(1)].positions[0][0], 1.0);
        assert_eq!(first.meshes[&SceneNodeId(2)].positions[0][0], 1.0);
        worker
            .tx
            .send(Request::Command(
                UiCommand::Project(ProjectCmd::NewProject),
                Instant::now(),
                None,
            ))
            .unwrap();
        // New and Open can be processed between UI snapshots.
        worker
            .tx
            .send(Request::Command(
                UiCommand::Project(ProjectCmd::OpenProject(b.clone())),
                Instant::now(),
                None,
            ))
            .unwrap();
        let second = snapshot(&mut worker);
        std::fs::remove_file(a).unwrap();
        std::fs::remove_file(b).unwrap();
        assert!(
            second.clouds.contains_key(&SceneNodeId(1)),
            "replacement cloud omitted because revision 1 was cached across New/Open"
        );
        assert!(
            second.meshes.contains_key(&SceneNodeId(2)),
            "replacement mesh omitted because revision 1 was cached across New/Open"
        );
        assert_eq!(second.clouds[&SceneNodeId(1)].positions[0][0], 9.0);
        assert_eq!(second.meshes[&SceneNodeId(2)].positions[0][0], 9.0);
    }
}
