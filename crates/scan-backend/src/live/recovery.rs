use super::*;
use scan_api::ProjectCmd;
#[derive(Default)]
pub(crate) struct Recovery {
    // Owned by this project generation, independent of node deletion and undo.
    generated: std::collections::BTreeSet<std::path::PathBuf>,
    source: Option<std::path::PathBuf>,
    dirty: bool,
    due: Option<std::time::Instant>,
    path: Option<std::path::PathBuf>,
    job: Option<std::thread::JoinHandle<Result<(), String>>>,
    warning: Option<String>,
    next_retry: Option<std::time::Instant>,
}
impl Recovery {
    fn join_checkpoint(&mut self) -> Result<(), String> {
        if let Some(job) = self.job.take() {
            job.join().map_err(|_| "SSD checkpoint failed")??;
        }
        Ok(())
    }

    fn retire(&mut self, include_source: bool) -> Result<(), String> {
        if let Some(path) = self.path.take() {
            self.generated.insert(path);
        }
        while let Some(path) = self.generated.first() {
            crate::ops::retire_recovery(path)?;
            self.generated.pop_first();
        }
        if include_source && let Some(path) = &self.source {
            crate::ops::retire_recovery(path)?;
            self.source = None;
        }
        Ok(())
    }
    pub(crate) fn note(&mut self, c: &UiCommand) {
        use scan_api::{EditCmd, MeshCmd, SceneCmd};
        match c {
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
            | UiCommand::Capture(CaptureCmd::SeekScan { .. } | CaptureCmd::BalanceScan { .. } | CaptureCmd::DeleteScanMarkers { .. } | CaptureCmd::SetMarkerRole { .. })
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
                    EditCmd::SelectBody { .. } | EditCmd::SelectPoints { .. }
                        | EditCmd::ClearSelection { .. }
                        | EditCmd::InvertSelection { .. }
                        | EditCmd::PreviewCleanup { .. }
                ) => {}
            _ => return,
        }
        self.mark_dirty();
    }

    pub(super) fn mark_dirty(&mut self) {
        self.dirty = true;
        self.due = Some(std::time::Instant::now() + std::time::Duration::from_secs(8));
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
    pub(super) fn project_command(&mut self, cmd: ProjectCmd) -> Result<(), String> {
        let epoch = self.state.project_epoch;
        let save = matches!(cmd, ProjectCmd::SaveProject(_));
        let discard = matches!(cmd, ProjectCmd::DiscardProject { .. });
        if let ProjectCmd::DiscardProject { epoch: expected } = &cmd
            && *expected != epoch
        {
            return Err("Project changed before discard".into());
        }
        if (save || discard)
            && (self.recorder.is_some()
                || self.state.recording_raw
                || self.state.active_job.is_some()
                || !matches!(
                    self.state.device.session_state,
                    ScanSessionState::Ready | ScanSessionState::Disconnected
                ))
        {
            return Err("Finish capture and processing before saving or discarding".into());
        }
        // An alias can refer to the manifest being replaced. Wait before reading
        // any recovery file, independently of whether we own its cleanup.
        let opening_recovery = matches!(&cmd, ProjectCmd::OpenProject(path)
            if path.extension().is_some_and(|ext| ext == "o3dt" || ext == "o3dp"));
        if save || discard || opening_recovery {
            self.recovery.join_checkpoint()?;
        }
        let source = match &cmd {
            ProjectCmd::OpenProject(path)
                if opening_recovery
                    && scan_slam::ssd::workspace()
                        .is_some_and(|root| path.parent() == Some(&root)) =>
            {
                Some(path.clone())
            }
            _ => None,
        };
        if let ProjectCmd::OpenProject(path) = &cmd
            && path.extension().is_some_and(|ext| ext == "o3dt")
        {
            self.restore_journal(path)?;
        } else {
            let cmd = if discard { ProjectCmd::NewProject } else { cmd };
            handle_project_cmd(&mut self.store, &mut self.state, &mut self.events, cmd)?;
        }
        if save || discard {
            // Commit succeeded. An unlink failure is a cleanup warning, not a
            // failed save or a reason to keep showing the discarded scene.
            self.recovery.dirty = false;
            self.recovery.due = None;
            if let Err(e) = self.recovery.retire(save) {
                self.report_error(format!("SSD recovery cleanup: {e}"));
            }
        }
        if self.state.project_epoch != epoch {
            // Implicit replacement preserves the previous project's files.
            if let Err(e) = self.recovery.join_checkpoint() {
                self.report_error(e);
            }
            self.recovery = Recovery::default();
            self.recovery.source = source;
        }
        Ok(())
    }
    // Continue draining a resumed timeline even when the window is minimized.
    pub(crate) fn tick_journal(&mut self, now: std::time::Instant) {
        if self.recovery.next_retry.is_some_and(|due| now < due) {
            return;
        }
        self.recovery.next_retry = Some(now + std::time::Duration::from_millis(100));
        if let Some(log) = self.pending_resume.as_ref().map(|p| &p.log).or_else(|| {
            self.active_scan_node
                .and_then(|id| self.store.timelines.get(&id))
        }) && let Ok(mut t) = log.try_lock()
        {
            if self.session.is_some() {
                t.retry_journal();
            }
            if let Some(msg) = t.journal_error()
                && self.recovery.warning.as_ref() != Some(&msg)
            {
                self.recovery.warning = Some(msg.clone());
                push_log(
                    &mut self.state,
                    &mut self.events,
                    LogLevel::Warn,
                    format!("SSD journal: {msg}"),
                );
            }
        }
    }
    pub(crate) fn poll_recovery(&mut self, state: &AppStateSnapshot) {
        let Some(root) = scan_slam::ssd::workspace() else {
            return;
        };
        if self
            .recovery
            .job
            .as_ref()
            .is_some_and(|job| job.is_finished())
        {
            let job = self.recovery.job.take().unwrap();
            match job.join() {
                Ok(Ok(())) => {
                    if let Some(path) = &self.recovery.path {
                        self.report_info(format!("SSD checkpoint: {}", path.display()));
                    }
                }
                Ok(Err(e)) => self.report_error(e),
                Err(_) => self.report_error("SSD checkpoint failed".into()),
            }
        }
        if self.session.is_some()
            || state.recording_raw
            || self.final_surface.is_some()
            || self.capture_finish.is_some()
            || state.active_job.is_some()
            || !matches!(
                state.device.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            )
        {
            return;
        }
        self.store.poll_undo_disk();
        if !self.recovery.dirty
            || self.recovery.job.is_some()
            || self
                .recovery
                .due
                .is_some_and(|d| std::time::Instant::now() < d)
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
            self.recovery.due =
                Some(std::time::Instant::now() + std::time::Duration::from_secs(60));
            self.report_info("SSD checkpoint deferred: low memory".into());
            return;
        }
        self.recovery.dirty = false;
        let path = self.recovery.path.get_or_insert_with(|| {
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
        match self.store.checkpoint_job(state, path) {
            Ok(job) => self.recovery.job = Some(job),
            Err(e) => self.report_error(e),
        }
    }

    // Called after the final fusion reply, never on a frame or pause.
    pub(super) fn sync_scan_journal(&mut self, id: SceneNodeId) {
        if scan_slam::ssd::workspace().is_none() {
            return;
        }
        if let Some(log) = self.store.timelines.get(&id) {
            let (path, result) = match log.lock() {
                Ok(mut t) => t.finish_journal(),
                Err(_) => (None, Err("Timeline locked".to_owned())),
            };
            if let Some(path) = path {
                if result.is_ok() {
                    self.report_info(format!("SSD journal: {}", path.display()));
                }
                self.recovery.generated.insert(path);
            }
            if let Err(e) = result {
                self.report_error(format!("SSD journal: {e}"));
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
        let holes = t.final_holes.as_deref().unwrap_or(&frame.markers);
        volume.fill_marker_holes(holes, weight);
        let mut mesh = volume.extract_mesh_filtered(weight, obs, faces);
        if mesh.vertices.is_empty() && t.noise == scan_api::NoiseFilter::Classic {
            volume.fill_marker_holes(holes, 1.);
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
        // A standalone frame journal contains footprints, not registration roles.
        // An empty Hybrid record treats every unknown position (also after seek)
        // as a frozen tracking reference, never as an object correspondence.
        if t.frames.iter().any(|frame| !frame.markers.is_empty()) {
            self.store.record_marker_roles(id, MarkerMode::Hybrid, &[], &[])?;
        }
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
}
#[cfg(test)]
fn journal_fixture() -> std::path::PathBuf {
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
            vec![scan_slam::MarkerHole {
                center_mm: [40., 30., 0.],
                normal: [0., 0., 1.],
                inner_diameter_mm: 6.,
            }],
            None,
        );
    }
    assert!(t.rebuild_bounded(t.cursor, 0).is_err());
    t.checkpoint().unwrap().unwrap()
}
#[test]
fn open_waits_for_pending_checkpoint_replacement() {
    let dir = std::env::temp_dir().join(format!("pending-open-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 16 << 20);
    let mut b = LiveScannerBackend::offline();
    let source = journal_fixture();
    b.project_command(ProjectCmd::OpenProject(source.clone()))
        .unwrap();
    let path = dir.join("project-12-0-123.o3dp");
    b.state.scene[0].name = "old".into();
    b.store
        .checkpoint_job(&b.snapshot(), &path)
        .unwrap()
        .join()
        .unwrap()
        .unwrap();
    b.state.scene[0].name = "new".into();
    let state = b.snapshot();
    let store = std::mem::take(&mut b.store);
    b.recovery.path = Some(path.clone());
    let target = path.clone();
    b.recovery.job = Some(std::thread::spawn(scan_slam::ssd::scoped_job(move || {
        std::thread::sleep(std::time::Duration::from_millis(50));
        store.checkpoint_job(&state, &target)?.join().unwrap()
    })));
    b.project_command(ProjectCmd::OpenProject(path.clone()))
        .unwrap();
    assert_eq!(b.state.scene[0].name, "new");
    assert!(path.exists() && source.exists());

    let epoch = b.state.project_epoch;
    b.recovery.job = Some(std::thread::spawn(|| Err("checkpoint failed".into())));
    let alias = dir
        .join("..")
        .join(dir.file_name().unwrap())
        .join(source.file_name().unwrap());
    let err = b
        .project_command(ProjectCmd::OpenProject(alias))
        .unwrap_err();
    assert_eq!(err, "checkpoint failed");
    assert_eq!(b.state.project_epoch, epoch);
    assert_eq!(b.recovery.source.as_ref(), Some(&path));
    assert!(path.exists() && source.exists());
    drop(b);
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn journal_open_is_atomic_and_restores_timeline() {
    let dir = std::env::temp_dir().join(format!("journal-open-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 16 << 20);
    let path = journal_fixture();
    let mut b = LiveScannerBackend::offline();
    b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
        .unwrap();
    let id = b.state.active_node.unwrap();
    assert_eq!(b.snapshot().timelines[0].frames, 6);
    assert!(b.state.project_path.is_none());
    assert!(!b.store.clouds[&id].positions.is_empty());
    assert_eq!(b.snapshot().marker_roles, [MarkerRole::Reference]);
    let broken = dir.join("broken.o3dt");
    std::fs::write(&broken, b"truncated").unwrap();
    let epoch = b.state.project_epoch;
    assert!(
        b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(broken)))
            .is_err()
    );
    assert_eq!(b.state.project_epoch, epoch);
    assert_eq!(b.state.active_node, Some(id));
    let saved = dir.with_extension("raptor-proj");
    assert!(
        b.send(UiCommand::Project(ProjectCmd::SaveProject(
            dir.join("protected")
        )))
        .is_err()
    );
    b.send(UiCommand::Project(ProjectCmd::SaveCompactCopy {
        path: saved.clone(),
        epoch,
    }))
    .unwrap();
    assert!(path.exists());
    let generated = b.store.timelines[&id]
        .lock()
        .unwrap()
        .checkpoint()
        .unwrap()
        .unwrap();
    b.sync_scan_journal(id);
    let pending = dir.join("project-12-0-123.o3dp");
    b.recovery.path = Some(pending.clone());
    b.recovery.job = Some(b.store.checkpoint_job(&b.snapshot(), &pending).unwrap());
    b.recovery.mark_dirty();
    b.send(UiCommand::Project(ProjectCmd::SaveProject(saved.clone())))
        .unwrap();
    assert!(
        !path.exists(),
        "full save must retire the recovered journal"
    );
    assert!(!generated.exists());
    assert!(!pending.exists());
    assert!(b.recovery.job.is_none());
    b.active_scan_node = Some(id);
    b.send(UiCommand::Capture(CaptureCmd::StopScan)).unwrap();
    assert!(!b.recovery.dirty);
    assert!(b.final_surface.is_none());
    let next = b.store.timelines[&id]
        .lock()
        .unwrap()
        .checkpoint()
        .unwrap()
        .unwrap();
    b.sync_scan_journal(id);
    assert!(
        next.exists(),
        "a later stop must not reuse an unlinked writer"
    );
    b.send(UiCommand::Project(ProjectCmd::SaveProject(saved.clone())))
        .unwrap();
    assert!(!next.exists());
    b.recovery.note(&UiCommand::Scene(scan_api::SceneCmd::Undo));
    b.recovery.due = None;
    let mut snap = b.snapshot();
    snap.device.session_state = ScanSessionState::Paused;
    b.poll_recovery(&snap);
    assert!(b.recovery.job.is_none());
    snap.device.session_state = ScanSessionState::Disconnected;
    b.poll_recovery(&snap);
    if b.recovery.job.is_none() {
        assert!(
            scan_api::memory::MemoryReading::read()
                .unwrap()
                .available_mib
                < 1025
        );
    } else {
        b.recovery.job.take().unwrap().join().unwrap().unwrap();
        let project = b.recovery.path.take().unwrap();
        b.send_inner(UiCommand::Project(ProjectCmd::OpenProject(project.clone())))
            .unwrap();
        assert_eq!(b.snapshot().timelines[0].frames, 6);
        assert!(b.state.project_path.is_none());
        b.send(UiCommand::Project(ProjectCmd::SaveProject(saved.clone())))
            .unwrap();
        assert!(!project.exists());
    }
    let outside = dir.with_extension("o3dt");
    std::fs::rename(journal_fixture(), &outside).unwrap();
    b.send(UiCommand::Project(ProjectCmd::OpenProject(outside.clone())))
        .unwrap();
    b.send(UiCommand::Project(ProjectCmd::SaveProject(saved.clone())))
        .unwrap();
    assert!(outside.exists());
    std::fs::remove_file(outside).unwrap();
    std::fs::remove_file(saved).unwrap();
    drop(b);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn stop_tracks_a_quota_limited_prefix_even_when_checkpoint_fails() {
    let dir = std::env::temp_dir().join(format!("partial-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 256);
    let mut b = LiveScannerBackend::offline();
    let id = b.store.alloc_id();
    let mut t = crate::timeline::Timeline::new(0.5, 2., [0; 32], scan_api::NoiseFilter::Classic);
    t.push(1, false, vec![[0.; 3]], vec![[1.; 3]], None, vec![], None);
    b.store
        .timelines
        .insert(id, Arc::new(std::sync::Mutex::new(t)));
    b.sync_scan_journal(id);
    let path = b
        .recovery
        .generated
        .first()
        .expect("missing durable prefix");
    assert_eq!(
        crate::timeline::Timeline::recover(path)
            .unwrap()
            .frames
            .len(),
        1
    );
    drop(b);
    assert_eq!(
        std::fs::read_dir(&dir).unwrap().count(),
        1,
        "exit preserves unsaved files"
    );
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn discard_only_retires_generated_branches_of_the_confirmed_project() {
    let dir = std::env::temp_dir().join(format!("discard-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _guard = scan_slam::ssd::test_workspace(&dir, 16 << 20);
    let source = journal_fixture();
    let mut b = LiveScannerBackend::offline();
    let mut branches = Vec::new();
    for _ in 0..2 {
        b.send(UiCommand::Project(ProjectCmd::OpenProject(source.clone())))
            .unwrap();
        let id = b.state.active_node.unwrap();
        for _ in 0..2 {
            let mut branch = b.store.timelines[&id].lock().unwrap().clone();
            branches.push(branch.checkpoint().unwrap().unwrap());
            b.store
                .timelines
                .insert(id, Arc::new(std::sync::Mutex::new(branch)));
            b.sync_scan_journal(id);
        }
        b.send(UiCommand::Scene(SceneCmd::DeleteNode(id))).unwrap();
    }
    let epoch = b.state.project_epoch;
    let discard = |epoch| UiCommand::Project(ProjectCmd::DiscardProject { epoch });
    assert!(b.send(discard(epoch - 1)).is_err());
    b.state.recording_raw = true;
    assert!(b.send(discard(epoch)).is_err());
    b.state.recording_raw = false;
    b.recovery.job = Some(std::thread::spawn(|| Err("checkpoint failed".into())));
    assert!(
        b.send(discard(epoch))
            .unwrap_err()
            .contains("checkpoint failed")
    );
    assert_eq!(b.state.project_epoch, epoch);
    assert!(branches.iter().all(|p| p.exists()));
    b.send(discard(epoch)).unwrap();
    assert!(b.state.project_epoch > epoch);
    assert!(source.exists());
    assert!(branches[..2].iter().all(|p| p.exists()));
    assert!(branches[2..].iter().all(|p| !p.exists()));
    drop(b);
    std::fs::remove_dir_all(dir).unwrap();
}
