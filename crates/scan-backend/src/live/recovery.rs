use super::*;
use scan_api::ProjectCmd;
#[derive(Default)]
pub(crate) struct Recovery {
    dirty: bool,
    due: Option<std::time::Instant>,
    path: Option<std::path::PathBuf>,
    job: Option<std::thread::JoinHandle<Result<(), String>>>,
    warning: Option<String>,
    next_retry: Option<std::time::Instant>,
}
impl Recovery {
    // Continue draining a resumed timeline even when the window is minimized.
    pub(crate) fn tick_journal(&mut self, b: &mut LiveScannerBackend, now: std::time::Instant) {
        if self.next_retry.is_some_and(|due| now < due) {
            return;
        }
        self.next_retry = Some(now + std::time::Duration::from_millis(100));
        if let Some(log) = b
            .pending_resume
            .as_ref()
            .map(|p| &p.log)
            .or_else(|| b.active_scan_node.and_then(|id| b.store.timelines.get(&id)))
            && let Ok(mut t) = log.try_lock()
        {
            if b.session.is_some() {
                t.retry_journal();
            }
            if let Some(msg) = t.journal_error()
                && self.warning.as_ref() != Some(&msg)
            {
                self.warning = Some(msg.clone());
                push_log(
                    &mut b.state,
                    &mut b.events,
                    LogLevel::Warn,
                    format!("SSD journal: {msg}"),
                );
            }
        }
    }
    pub(crate) fn note(&mut self, c: &UiCommand) {
        use scan_api::{EditCmd, MeshCmd, SceneCmd};
        match c {
            UiCommand::Project(ProjectCmd::NewProject | ProjectCmd::OpenProject(_)) => {
                self.dirty = false;
                self.path = None;
                self.warning = None;
                return;
            }
            UiCommand::Project(
                ProjectCmd::CloneOriginal { .. } | ProjectCmd::ExtractSelection { .. },
            )
            | UiCommand::Scene(
                SceneCmd::Undo
                | SceneCmd::Redo
                | SceneCmd::SetNodeVisible(..)
                | SceneCmd::DeleteNode(_)
                | SceneCmd::RenameNode(..),
            )
            | UiCommand::Capture(
                CaptureCmd::StopScan | CaptureCmd::SeekScan { .. } | CaptureCmd::BalanceScan { .. },
            )
            | UiCommand::Metrology(_) => {}
            UiCommand::WithCloudSource { command, .. } => return self.note(command),
            UiCommand::Mesh(m)
                if !matches!(
                    m,
                    MeshCmd::SetResolution { .. }
                        | MeshCmd::FusionPreview(..)
                        | MeshCmd::FusionCancel
                        | MeshCmd::CancelJob
                ) => {}
            UiCommand::Edit(e)
                if !matches!(
                    e,
                    EditCmd::SelectPoints { .. }
                        | EditCmd::ClearSelection { .. }
                        | EditCmd::InvertSelection { .. }
                        | EditCmd::PreviewCleanup { .. }
                ) => {}
            _ => return,
        }
        self.dirty = true;
        self.due = Some(std::time::Instant::now() + std::time::Duration::from_secs(8));
    }
    pub(crate) fn poll(&mut self, b: &mut LiveScannerBackend, state: &AppStateSnapshot) {
        let Some(root) = scan_slam::ssd::workspace() else {
            return;
        };
        if std::mem::take(&mut b.checkpoint_after_stop) {
            self.note(&UiCommand::Capture(CaptureCmd::StopScan));
        }
        if self.job.as_ref().is_some_and(|job| job.is_finished()) {
            let job = self.job.take().unwrap();
            match job.join() {
                Ok(Ok(())) => {
                    if let Some(path) = &self.path {
                        b.report_info(format!("SSD checkpoint: {}", path.display()));
                    }
                }
                Ok(Err(e)) => b.report_error(e),
                Err(_) => b.report_error("SSD checkpoint failed".into()),
            }
        }
        if b.session.is_some()
            || state.recording_raw
            || b.final_surface.is_some()
            || b.capture_finish.is_some()
            || state.active_job.is_some()
            || !matches!(
                state.device.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            )
        {
            return;
        }
        b.store.poll_undo_disk();
        if !self.dirty
            || self.job.is_some()
            || self.due.is_some_and(|d| std::time::Instant::now() < d)
            || state.scene.is_empty()
        {
            return;
        }
        // Leave room for the existing project encoder, which stages reconstruction payloads.
        let points = state
            .scene
            .iter()
            .fold(0u64, |sum, n| sum.saturating_add(n.vertex_count as u64));
        if scan_api::memory::MemoryReading::read()
            .is_some_and(|m| m.available_mib < 1024 + points.saturating_mul(128) / (1 << 20))
        {
            self.due = Some(std::time::Instant::now() + std::time::Duration::from_secs(60));
            b.report_info("SSD checkpoint deferred: low memory".into());
            return;
        }
        self.dirty = false;
        let path = self.path.get_or_insert_with(|| {
            root.join(format!(
                "project-{}-{}-{}.o3dp",
                std::process::id(),
                state.project_epoch,
                std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_nanos()
            ))
        });
        match b.store.checkpoint_job(state, path) {
            Ok(job) => self.job = Some(job),
            Err(e) => b.report_error(e),
        }
    }
}
impl Drop for Recovery {
    fn drop(&mut self) {
        if let Some(job) = self.job.take() {
            let _ = job.join();
        }
    }
}
impl LiveScannerBackend {
    // Called after the final fusion reply, never on a frame or pause.
    pub(super) fn sync_scan_journal(&mut self, id: SceneNodeId) {
        if scan_slam::ssd::workspace().is_none() {
            return;
        }
        if let Some(log) = self.store.timelines.get(&id) {
            let result = log
                .lock()
                .map_err(|_| "Timeline locked".to_string())
                .and_then(|mut t| t.checkpoint());
            match result {
                Ok(Some(path)) => self.report_info(format!("SSD journal: {}", path.display())),
                Err(e) => self.report_error(format!("SSD journal: {e}")),
                Ok(None) => (),
            }
        }
        if let Some(v) = self.store.volumes.get(&id)
            && let Ok(mut volume) = v.try_lock()
        {
            volume.spill_cold();
        }
    }
    pub(super) fn restore_journal(&mut self, path: &std::path::Path) -> Result<(), String> {
        let mut t = crate::timeline::Timeline::recover(path)?;
        let frame = t
            .cursor
            .checked_sub(1)
            .and_then(|i| t.frames.get(i))
            .ok_or("Leere Zeitleiste")?;
        let markers = history::markers_from(&frame.markers);
        let budget = scan_api::memory::MemoryReading::read()
            .map(|m| (m.available_mib.saturating_mul(1 << 20) / 3) as usize)
            .unwrap_or(usize::MAX);
        let mut volume = t.rebuild_bounded(t.cursor, budget)?;
        let (weight, obs, faces) = t.thresholds();
        if !frame.markers.is_empty() {
            volume.fill_marker_holes(&frame.markers, weight);
        }
        let mut mesh = volume.extract_mesh_filtered(weight, obs, faces);
        if mesh.vertices.is_empty() && t.noise == scan_api::NoiseFilter::Classic {
            mesh = volume.extract_mesh(1.);
        }
        if mesh.vertices.is_empty() {
            return Err("Keine Oberfläche im Journal".into());
        }
        let cloud = PointCloudBuffer {
            positions: mesh.vertices,
            normals: mesh.normals,
            colors_rgba: mesh
                .colors
                .into_iter()
                .map(|[r, g, b]| [r, g, b, 255])
                .collect(),
            markers: markers.clone(),
            quality: (!mesh.quality.is_empty()).then_some(mesh.quality),
            point_spacing_mm: t.voxel,
            revision: 1,
            ..Default::default()
        };
        t.geometry = history::geometry(&cloud);
        // No replacement of the user's scene until decoding and extraction succeed.
        handle_project_cmd(
            &mut self.store,
            &mut self.state,
            &mut self.events,
            ProjectCmd::NewProject,
        )?;
        let id = self.store.alloc_id();
        self.state.scene.push(SceneNode {
            id,
            name: "Recovered scan".into(),
            kind: SceneNodeKind::PointCloud,
            visible: true,
            locked: false,
            vertex_count: cloud.positions.len(),
            triangle_count: 0,
            bounds_mm: compute_bounds(&cloud.positions),
            transform: identity_mat4(),
        });
        self.state.active_node = Some(id);
        self.state.markers = markers;
        self.state.device.detected_markers = self.state.markers.len();
        self.state.device.total_points = cloud.positions.len();
        self.store.clouds.insert(id, Arc::new(cloud));
        self.store
            .volumes
            .insert(id, Arc::new(std::sync::Mutex::new(volume)));
        self.store
            .timelines
            .insert(id, Arc::new(std::sync::Mutex::new(t)));
        self.store.retain_original(&mut self.state, id, true);
        self.events.push(BackendEvent::NodeCreated(id));
        self.report_info(
            "Scan aus SSD-Journal wiederhergestellt – bitte als Projekt speichern".into(),
        );
        Ok(())
    }
}
#[test]
fn schedule_mutations_not_selection() {
    let mut r = Recovery::default();
    r.note(&UiCommand::Scene(scan_api::SceneCmd::SelectNode(None)));
    assert!(!r.dirty);
    r.note(&UiCommand::Scene(scan_api::SceneCmd::Undo));
    assert!(r.dirty);
    r.note(&UiCommand::Project(ProjectCmd::NewProject));
    assert!(!r.dirty);
}
#[test]
fn journal_open_is_atomic_and_restores_timeline() {
    let dir = std::env::temp_dir().join(format!("journal-open-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 16 << 20);
    let mut t = crate::timeline::Timeline::new(0.5, 2., [0; 32], scan_api::NoiseFilter::Adaptive);
    let points: Vec<_> = (0..32)
        .flat_map(|x| (0..24).map(move |y| [x as f64 * 0.5, y as f64 * 0.5, 0.]))
        .collect();
    for i in 1..=6 {
        t.push(
            i * 20000,
            false,
            points.clone(),
            vec![[0., 0., 1.]; points.len()],
            None,
            vec![],
            None,
        );
    }
    let path = t.checkpoint().unwrap().unwrap();
    assert!(t.rebuild_bounded(t.cursor, 0).is_err());
    let mut b = LiveScannerBackend::offline();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path)))
        .unwrap();
    let id = b.state.active_node.unwrap();
    assert_eq!(b.snapshot().timelines[0].frames, 6);
    assert!(b.state.project_path.is_none());
    assert!(!b.store.clouds[&id].positions.is_empty());
    let broken = dir.join("broken.o3dt");
    std::fs::write(&broken, b"truncated").unwrap();
    let epoch = b.state.project_epoch;
    assert!(
        b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(broken)))
            .is_err()
    );
    assert_eq!(b.state.project_epoch, epoch);
    assert_eq!(b.state.active_node, Some(id));
    let mut recovery = Recovery::default();
    recovery.note(&UiCommand::Scene(scan_api::SceneCmd::Undo));
    recovery.due = None;
    let mut snap = b.snapshot();
    snap.device.session_state = ScanSessionState::Paused;
    recovery.poll(&mut b, &snap);
    assert!(recovery.job.is_none());
    snap.device.session_state = ScanSessionState::Disconnected;
    recovery.poll(&mut b, &snap);
    if recovery.job.is_none() {
        assert!(
            scan_api::memory::MemoryReading::read()
                .unwrap()
                .available_mib
                < 1025
        );
    } else {
        recovery.job.take().unwrap().join().unwrap().unwrap();
        let project = recovery.path.take().unwrap();
        b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(project)))
            .unwrap();
        assert_eq!(b.snapshot().timelines[0].frames, 6);
        assert!(b.state.project_path.is_none());
    }
    drop(t);
    drop(b);
    std::fs::remove_dir_all(dir).unwrap();
}
