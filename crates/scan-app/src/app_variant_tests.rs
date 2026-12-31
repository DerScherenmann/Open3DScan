//! Real application Egui frames with the installed eframe kittest constructors.
//! Synthetic snapshots/command sink only; never constructs a live device backend.
use super::*;
use crate::panels::mesh::variants::tests::{click, configured_panel, fixture, local_state};
use scan_api::*;
use std::sync::{Arc, Mutex};

#[path = "edit_actions_tests.rs"]
mod edit_actions_tests;
#[path = "original_cloud_tests.rs"]
mod original_cloud_tests;
#[path = "cloud_source_tests.rs"]
mod cloud_source_tests;
#[path = "paint_tests.rs"]
mod paint_tests;

#[test]
fn catalog_has_separate_overflow_and_action() {
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(
            Arc::new(Mutex::new(fixture())),
            Default::default(),
        )),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    let mut click_label = |label: &str| {
        if label == "Koordinaten" {
            app_frame_events(&mut app, &ctx, vec![egui::Event::Text("Coordinates".into())]);
        }
        app_frame(&mut app, &ctx);
        let shapes = app_frame_events(&mut app, &ctx, vec![]);
        let pos = shapes
            .iter()
            .find(|(t, _)| t == label)
            .unwrap_or_else(|| panic!("missing {label}"))
            .1;
        for pressed in [true, false] {
            app_frame_events(
                &mut app,
                &ctx,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: egui::Modifiers::NONE,
                    },
                ],
            );
        }
        app_frame(&mut app, &ctx);
        app_frame(&mut app, &ctx)
    };
    assert!(click_label("Werkzeuge suchen").contains("⋯"));
    let menu = click_label("⋯");
    assert!(menu.contains("Zu Favoriten hinzufügen"), "{menu}");
    assert!(menu.contains("Auf Standard zurücksetzen"));
    assert!(menu.contains("Lasso"));
    let pinned = click_label("Zu Favoriten hinzufügen");
    assert!(pinned.contains("Aus Favoriten entfernen"));
    assert!(pinned.contains("★"));
    let unpinned = click_label("Aus Favoriten entfernen");
    assert!(unpinned.contains("Zu Favoriten hinzufügen"));
    assert!(unpinned.contains("Rechteck"));
    click_label("Zu Favoriten hinzufügen");
    assert!(click_label("Auf Standard zurücksetzen").contains("Zu Favoriten hinzufügen"));
    click_label("Alle Werkzeuge durchsuchen");
    assert!(!click_label("Koordinaten").contains("⋯"));
    assert_eq!(app.stage, WorkflowStage::Align);
}

#[test]
fn studio_tabs_and_favorites_keep_their_position_on_hover() {
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(
            Arc::new(Mutex::new(fixture())),
            Default::default(),
        )),
        WindowState::default(),
        None,
    );
    let mut baseline = None;
    for stage in [
        WorkflowStage::Edit,
        WorkflowStage::Align,
        WorkflowStage::Mesh,
        WorkflowStage::Texture,
        WorkflowStage::Metrology,
    ] {
        app.stage = stage;
        let positions = |frame: Vec<(String, Pos2)>| {
            for object in ["Result 11", "Result 12"] {
                assert!(
                    !frame.iter().any(|(t, p)| t.contains(object) && p.y < 36.0),
                    "{object} duplicated in the global bar"
                );
                assert!(
                    frame.iter().any(|(t, p)| t.contains(object) && p.y > 148.0 && p.x < 420.0),
                    "{object} missing from the scene tree"
                );
            }
            [
                "Open3DScan",
                "Speichern",
                "Cloud",
                "Ausrichten",
                "Netz",
                "Textur",
                "Messen",
                "Werkzeuge suchen",
                "Favoriten",
            ]
            .map(|name| {
                frame
                    .iter()
                    .find(|(t, _)| t == name)
                    .unwrap_or_else(|| panic!("missing {name}"))
                    .1
            })
        };
        app_frame(&mut app, &ctx);
        assert!(
            !app_frame(&mut app, &ctx).contains("Bodenraster umschalten"),
            "tooltip without hovering the grid"
        );
        let before = positions(app_frame_events(&mut app, &ctx, vec![]));
        assert_eq!(before, *baseline.get_or_insert(before));
        for pos in before {
            assert_eq!(
                before,
                positions(app_frame_events(
                    &mut app,
                    &ctx,
                    vec![egui::Event::PointerMoved(pos)]
                ))
            );
        }
    }
}

#[derive(Default)]
struct Control {
    sends: usize,
    snapshot_reads: usize,
    fail_enqueue: bool,
    suspension: Vec<bool>,
    edits: Vec<UiCommand>,
    projects: Vec<ProjectCmd>,
    events: Vec<BackendEvent>,
    hole_fills: Vec<(SceneNodeId, HoleFillParams)>,
}
struct SnapshotBackend(Arc<Mutex<AppStateSnapshot>>, Arc<Mutex<Control>>);
impl ScannerBackend for SnapshotBackend {
    fn tick(&mut self, _: f32) {}
    fn snapshot(&self) -> AppStateSnapshot {
        self.1.lock().unwrap().snapshot_reads += 1;
        self.0.lock().unwrap().clone()
    }
    fn send(&mut self, command: UiCommand) -> Result<(), String> {
        self.1.lock().unwrap().sends += 1;
        if let UiCommand::Project(project) = &command {
            self.1.lock().unwrap().projects.push(project.clone());
        }
        if let UiCommand::Capture(CaptureCmd::SetIdleButtonsSuspended(value)) = &command {
            let mut control = self.1.lock().unwrap();
            control.suspension.push(*value);
            if !*value && control.fail_enqueue {
                return Err("Synthetic release error".into());
            }
        }
        if matches!(command, UiCommand::Mesh(MeshCmd::Rebuild {..})) && self.1.lock().unwrap().fail_enqueue {
            return Err("Synthetic enqueue error".into());
        }
        if matches!(command, UiCommand::WithCloudSource { .. } | UiCommand::Mesh(MeshCmd::Rebuild { .. } | MeshCmd::PartMesh { .. } | MeshCmd::SmoothFusion { .. } | MeshCmd::SolidCopy { .. } | MeshCmd::SmoothMesh { .. } | MeshCmd::FusionPreview(..) | MeshCmd::FusionApply(..) | MeshCmd::FusionModel(..) | MeshCmd::FusionCancel) | UiCommand::Edit(EditCmd::RemoveOutliers { .. } | EditCmd::ReviseCut { .. }) | UiCommand::Capture(CaptureCmd::BalanceScan { .. })) {
            self.1.lock().unwrap().edits.push(command);
            return Ok(());
        }
        if let UiCommand::Mesh(MeshCmd::FillHoles { target, params }) = &command {
            self.1.lock().unwrap().hole_fills.push((*target, *params));
        }
        if matches!(command, UiCommand::Scene(SceneCmd::ShowArchivedVariant(_)))
            && self.1.lock().unwrap().fail_enqueue
        {
            return Err("Synthetic enqueue error".into());
        }
        Ok(())
    }
    fn poll_events(&mut self) -> Vec<BackendEvent> {
        std::mem::take(&mut self.1.lock().unwrap().events)
    }
    fn camera_preview(&self, _: PreviewCamera) -> Option<&CameraPreviewFrame> {
        None
    }
    fn point_cloud_buffer(&self, _: SceneNodeId) -> Option<&PointCloudBuffer> {
        None
    }
    fn mesh_buffer(&self, _: SceneNodeId) -> Option<&MeshBuffer> {
        None
    }
}

#[test]
fn mesh_stage_is_accessible_for_surviving_results_without_cloud() {
    assert!(RaptorStudioApp::stage_enabled(
        WorkflowStage::Mesh,
        false,
        true,
        true
    ));
    assert!(RaptorStudioApp::stage_enabled(
        WorkflowStage::Edit,
        false,
        true,
        true
    ));
    assert!(!RaptorStudioApp::stage_enabled(
        WorkflowStage::Mesh,
        false,
        false,
        false
    ));
}

#[test]
fn job_cancel_click_is_bound_to_the_displayed_job() {
    use crate::preferences::Language;
    use std::sync::atomic::{AtomicBool, Ordering};
    for (language, cancel, pending) in [
        (Language::Deutsch, "Berechnung abbrechen", "Abbruch angefordert…"),
        (Language::English, "Cancel calculation", "Cancelling…"),
    ] {
        let ctx = egui::Context::default();
        let mut snap = fixture();
        snap.archived_variants.clear();
        snap.active_node = Some(snap.scene[0].id);
        let state = Arc::new(Mutex::new(snap.clone()));
        let sink = Arc::new(Mutex::new(Control::default()));
        let mut app = RaptorStudioApp::new(
            &eframe::CreationContext::_new_kittest(ctx.clone()),
            Box::new(SnapshotBackend(state.clone(), sink.clone())),
            WindowState::default(),
            None,
        );
        app.settings.saved.language = language;
        app.settings.saved.floating_tools = true;
        app.execute_tool(ribbon::catalog::Tool::Smooth, &snap, &mut vec![], &mut None);
        state.lock().unwrap().active_job = Some(JobProgress {
            label: "Fusion".into(),
            fraction: None,
        });
        assert!(!app_frame(&mut app, &ctx).contains(cancel));
        let first = Arc::new(AtomicBool::new(false));
        state.lock().unwrap().job_cancel = Some(first.clone());
        let stale = state.lock().unwrap().clone();
        app_frame(&mut app, &ctx);
        let target = |app: &mut RaptorStudioApp| {
            app_frame_events(app, &ctx, vec![])
                .into_iter()
                .find(|(text, _)| text == cancel)
                .unwrap_or_else(|| panic!("missing {cancel}"))
                .1
        };
        let pointer = |app: &mut RaptorStudioApp, pos: Pos2, pressed| {
            app_frame_events(app, &ctx, vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ]);
        };
        let pos = target(&mut app);
        pointer(&mut app, pos, true);
        let next = Arc::new(AtomicBool::new(false));
        state.lock().unwrap().job_cancel = Some(next.clone());
        pointer(&mut app, pos, false);
        assert!(!first.load(Ordering::Acquire));
        assert!(!next.load(Ordering::Acquire));

        // The global control must remain clickable above a modal backdrop too.
        if language == Language::English {
            app.settings.begin();
        }
        for _ in 0..4 {
            app_frame(&mut app, &ctx);
        }
        let pos = target(&mut app);
        assert!(pos.y > 1770.0 && pos.y < 1800.0);
        let sends = sink.lock().unwrap().sends;
        pointer(&mut app, pos, true);
        pointer(&mut app, pos, false);
        assert!(next.load(Ordering::Acquire));
        assert!(!stale.job_cancel.unwrap().load(Ordering::Acquire));
        let text = app_frame(&mut app, &ctx);
        assert!(text.contains(pending) && !text.contains(cancel));
        assert_eq!(sink.lock().unwrap().sends, sends);
        assert!(app.inspected_tool().is_some());
    }
}

#[test]
fn markerless_tracking_loss_renders_utf8_status() {
    let ctx=egui::Context::default();
    let mut snap=AppStateSnapshot::default();
    snap.device.session_state=ScanSessionState::Scanning;
    snap.device.tracking_mode=TrackingMode::Geometry;
    snap.device.tracking_health=TrackingHealth::Lost;
    let message="Tracking: Registrierung verloren (400 Punkte). Zur letzten erfassten Fläche zurückkehren.";
    snap.logs.push(LogEntry{level:LogLevel::Warn,message:message.into()});
    let creation=eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app=RaptorStudioApp::new(&creation,Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)),Default::default())),WindowState::default(),None);
    let text=app_frame(&mut app,&ctx);
    assert!(text.contains(&format!("{}…",message.chars().take(72).collect::<String>())),"{text}");
}

fn app_frame(app: &mut RaptorStudioApp, ctx: &egui::Context) -> String {
    app_frame_events(app, ctx, vec![])
        .into_iter()
        .map(|(t, _)| t)
        .collect::<Vec<_>>()
        .join("\n")
}

fn app_frame_events(
    app: &mut RaptorStudioApp,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
) -> Vec<(String, Pos2)> {
    let mut native_frame = eframe::Frame::_new_kittest();
    let mut out = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1440.0, 1800.0))),
            events,
            ..Default::default()
        },
        |ui| {
            eframe::App::ui(app, ui, &mut native_frame);
        },
    );
    out.textures_delta.clear();
    for shape in &out.shapes {
        if let egui::epaint::Shape::Text(t) = &shape.shape
            && t.galley.text() == "Löcher automatisch schließen"
        {
            assert!(t.galley.rows.len() <= 2, "tile intrudes into group footer");
        }
    }
    out.shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::epaint::Shape::Text(t) => Some((
                t.galley.text().to_string(),
                t.visual_bounding_rect().center(),
            )),
            _ => None,
        })
        .collect()
}

#[test]
fn cut_tree_is_studio_only_and_clamps_the_distance_on_apply() {
    let ctx = egui::Context::default();
    let snap = crate::panels::scene_tree::rebuild_tests::cut_tests::cut_fixture();
    let sink = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), sink.clone())),
        WindowState::default(), None,
    );
    app.settings.saved.language = crate::preferences::Language::English;
    for stage in [WorkflowStage::Scan, WorkflowStage::Export] {
        app.stage = stage;
        assert!(!app_frame(&mut app, &ctx).contains("Trim (2)"));
    }
    app.stage = WorkflowStage::Edit;
    let press = |app: &mut RaptorStudioApp, label: &str| {
        app_frame(app, &ctx);
        let rows = app_frame_events(app, &ctx, vec![]);
        let pos = rows.iter().rfind(|(t, _)| t == label)
            .unwrap_or_else(|| panic!("missing {label}: {rows:?}")).1;
        for pressed in [true, false] {
            app_frame_events(app, &ctx, vec![egui::Event::PointerMoved(pos),
                egui::Event::PointerButton { pos, button: egui::PointerButton::Primary,
                    pressed, modifiers: Default::default() }]);
        }
    };
    press(&mut app, "2. Floor · 2.5 mm");
    press(&mut app, "2.5");
    app_frame_events(&mut app, &ctx, vec![egui::Event::Text("0.01".into())]);
    press(&mut app, "Apply");
    let control = sink.lock().unwrap();
    assert!(matches!(control.edits.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut {
        index: 1, step, ..
    })] if step.distance_mm == 0.1), "{:?}", control.edits);
}

#[test]
fn dashboard_only_releases_physical_start_on_successful_scan_navigation() {
    let ctx = egui::Context::default();
    let control = Arc::new(Mutex::new(Control::default()));
    let state = Arc::new(Mutex::new(AppStateSnapshot::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    ).with_dashboard();
    app.dashboard = Some(dashboard::Dashboard::fixture("test.raptor-proj".into()));
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("Neuer Scan") || text.contains("New scan"));
    assert!(control.lock().unwrap().suspension.is_empty());
    control.lock().unwrap().fail_enqueue = true;
    app.enter_scan(&app.backend.snapshot());
    assert!(app.dashboard.is_some());
    control.lock().unwrap().fail_enqueue = false;
    app.enter_scan(&app.backend.snapshot());
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Scan);
    assert_eq!(control.lock().unwrap().suspension, [false, false]);
    assert!(control.lock().unwrap().projects.is_empty());
}

#[test]
fn dashboard_card_waits_for_confirmed_open_and_retries_after_failure() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(AppStateSnapshot::default()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    ).with_dashboard();
    let path = PathBuf::from("/test/Prüfstück.raptor-proj");
    app.dashboard = Some(dashboard::Dashboard::fixture(path.clone()));
    app.settings.saved.language = crate::preferences::Language::English;
    let press = |app: &mut RaptorStudioApp| {
        let pos = app_frame_events(app, &ctx, vec![]).into_iter()
            .find(|(t, _)| t == "Prüfstück").unwrap().1;
        for pressed in [true, false] {
            app_frame_events(app, &ctx, vec![egui::Event::PointerMoved(pos),
                egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE }]);
        }
    };
    assert!(app_frame(&mut app, &ctx).contains("No preview available"));
    press(&mut app);
    assert!(matches!(control.lock().unwrap().projects.as_slice(), [ProjectCmd::OpenProject(p)] if *p == path));
    assert!(app_frame(&mut app, &ctx).contains("My scans"));
    press(&mut app);
    state.lock().unwrap().active_job = Some(JobProgress { label: "Open".into(), fraction: None });
    assert!(app_frame(&mut app, &ctx).contains("Opening project"));
    press(&mut app);
    assert_eq!(control.lock().unwrap().projects.len(), 2);
    let mut opened = scan_backend::MockScannerBackend::new().snapshot();
    opened.project_epoch = 1;
    *state.lock().unwrap() = opened;
    app_frame(&mut app, &ctx);
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Edit);
    assert!(control.lock().unwrap().suspension.is_empty());
}

#[test]
fn ssd_recovery_chooser_only_offers_journals_and_projects() {
    let dir = std::env::temp_dir().join(format!("recovery-list-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let _scope = scan_slam::ssd::test_workspace(&dir, 4096);
    for name in ["scan.o3dt", "project.o3dp", "undo.tmp", "project.o3dp.part"] {
        std::fs::write(dir.join(name), b"data").unwrap();
    }
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(AppStateSnapshot::default()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    ).with_dashboard();
    app.settings.saved.language = crate::preferences::Language::English;
    app.open_project_dialog(ProjectDialogMode::Open, &state.lock().unwrap());
    app_frame(&mut app, &ctx);
    let screen = app_frame(&mut app, &ctx);
    assert!(screen.contains("Recovery") && screen.contains("scan.o3dt") && screen.contains("project.o3dp"));
    assert!(!screen.contains("undo.tmp") && !screen.contains(".part"));
    assert!(control.lock().unwrap().projects.is_empty());
    std::fs::remove_dir_all(dir).unwrap();
}

fn dashboard_key(app: &mut RaptorStudioApp, ctx: &egui::Context, key: Key) {
    for pressed in [true, false] {
        app_frame_events(app, ctx, vec![egui::Event::Key {
            key, physical_key: None, pressed, repeat: false,
            modifiers: egui::Modifiers { ctrl: key == Key::O, command: key == Key::O, ..Default::default() },
        }]);
    }
}

#[test]
fn dashboard_switcher_opens_from_studio_and_keeps_project_until_confirmed() {
    let ctx = egui::Context::default();
    let mut snap = scan_backend::MockScannerBackend::new().snapshot();
    snap.project_path = Some("A.raptor-proj".into());
    let state = Arc::new(Mutex::new(snap));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    );
    app.stage = WorkflowStage::Mesh;
    app.settings.saved.language = crate::preferences::Language::English;
    let click = |app: &mut RaptorStudioApp, label: &str| {
        app_frame(app, &ctx);
        let pos = app_frame_events(app, &ctx, vec![]).into_iter().rev()
            .find(|(t, _)| t == label).unwrap_or_else(|| panic!("missing {label}")).1;
        for pressed in [true, false] {
            app_frame_events(app, &ctx, vec![egui::Event::PointerMoved(pos),
                egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE }]);
        }
    };
    click(&mut app, "Open");
    assert!(app.dashboard.is_some() && app.project_dialog.is_none());
    assert!(app_frame(&mut app, &ctx).contains("My scans"));
    click(&mut app, "Back to project");
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Mesh);
    let key = |app: &mut RaptorStudioApp, key| dashboard_key(app, &ctx, key);
    key(&mut app, Key::O);
    assert!(app.dashboard.is_some() && app.project_dialog.is_none());
    key(&mut app, Key::O);
    assert!(app.project_dialog.is_some());
    key(&mut app, Key::Escape);
    assert!(app.dashboard.is_some() && app.project_dialog.is_none());
    key(&mut app, Key::Escape);
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Mesh);
    key(&mut app, Key::O);
    let choose = |app: &mut RaptorStudioApp, name: &str| {
        click(app, "Open project…");
        app.project_dialog.as_mut().unwrap().path = name.into();
        click(app, "Open Project");
    };
    choose(&mut app, "A.raptor-proj");
    assert!(app.dashboard.is_none(), "current document must not reload");
    key(&mut app, Key::O);
    choose(&mut app, "B.raptor-proj");
    let first = app_frame(&mut app, &ctx);
    let second = app_frame(&mut app, &ctx);
    assert!(second.contains("Unsaved changes"), "first: {first}\nsecond: {second}");
    assert!(control.lock().unwrap().projects.is_empty());
    key(&mut app, Key::Escape);
    assert!(app.dashboard.is_some());
    choose(&mut app, "B.raptor-proj");
    click(&mut app, "Switch project");
    assert!(matches!(control.lock().unwrap().projects.as_slice(),
        [ProjectCmd::OpenProject(p)] if p == std::path::Path::new("B.raptor-proj")));
    state.lock().unwrap().project_epoch += 1;
    app_frame(&mut app, &ctx);
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Edit);
    assert!(control.lock().unwrap().suspension.is_empty());
    app.set_stage(WorkflowStage::Export, &app.backend.snapshot(), &mut vec![]);
    app.execute_tool(ribbon::catalog::Tool::ExportProject, &app.backend.snapshot(), &mut vec![], &mut None);
    click(&mut app, "Open…");
    assert!(app.dashboard.is_some() && !app.export_panel.dialog_open());
    choose(&mut app, "C.raptor-proj");
    state.lock().unwrap().project_epoch += 1;
    app_frame(&mut app, &ctx);
    assert!(app.dashboard.is_none() && app.project_dialog.is_none());
    assert_eq!(control.lock().unwrap().projects.len(), 1, "stale confirmation was discarded");
}

#[test]
fn dashboard_switcher_respects_capture_and_scan_button_ownership() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(AppStateSnapshot::default()));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(), None,
    );
    let key = |app: &mut RaptorStudioApp, key| dashboard_key(app, &ctx, key);
    for session in [ScanSessionState::Scanning, ScanSessionState::Paused] {
        state.lock().unwrap().device.session_state = session;
        key(&mut app, Key::O);
        assert!(app.dashboard.is_none());
    }
    *state.lock().unwrap() = AppStateSnapshot::default();
    state.lock().unwrap().recording_raw = true;
    key(&mut app, Key::O);
    assert!(app.dashboard.is_none());
    state.lock().unwrap().recording_raw = false;
    key(&mut app, Key::O);
    assert!(app.dashboard.is_some());
    assert_eq!(control.lock().unwrap().suspension, [true]);
    control.lock().unwrap().fail_enqueue = true;
    key(&mut app, Key::Escape);
    assert!(app.dashboard.is_some());
    control.lock().unwrap().fail_enqueue = false;
    key(&mut app, Key::Escape);
    assert!(app.dashboard.is_none());
    assert_eq!(app.stage, WorkflowStage::Scan);
    assert_eq!(control.lock().unwrap().suspension, [true, false, false]);
    assert!(control.lock().unwrap().projects.is_empty());
}

#[test]
fn benchmark_owns_idle_buttons_until_return_to_scan() {
    let ctx = egui::Context::default();
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Default::default(), control.clone())),
        WindowState::default(), None,
    );
    let snap = app.backend.snapshot();
    app.open_benchmark(&snap, &mut vec![]);
    assert!(app.benchmark_panel.open);
    assert!(!app.can_open_switcher(&snap));
    app.dashboard = None;
    use crate::preferences::Language;
    for (lang, label) in [(Language::Deutsch, "Pfad simulieren"), (Language::English, "Simulate Path")] {
        app.settings.saved.language = lang;
        app_frame(&mut app, &ctx);
        let text = app_frame(&mut app, &ctx);
        assert!(text.contains(label), "{text}");
        assert!(!text.contains("Start Live Benchmark") && !text.contains("Live-Benchmark starten"));
    }
    app.set_stage(WorkflowStage::Export, &snap, &mut vec![]);
    assert!(!app.benchmark_panel.open);
    assert_eq!(control.lock().unwrap().suspension, [true]);
    app.set_stage(WorkflowStage::Scan, &snap, &mut vec![]);
    assert_eq!(control.lock().unwrap().suspension, [true, false]);
}

#[test]
fn calibration_release_retries_only_in_scan_until_accepted() {
    let ctx = egui::Context::default();
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Default::default(), control.clone())),
        WindowState::default(),
        None,
    );
    // A disconnected snapshot forces the wizard to close during the frame.
    assert!(app.set_idle_suspended(true));
    app.wizard.open = true;
    control.lock().unwrap().fail_enqueue = true;
    app_frame(&mut app, &ctx);
    assert!(!app.wizard.open);
    assert_eq!(control.lock().unwrap().suspension, [true, false]);
    app_frame(&mut app, &ctx);
    assert_eq!(control.lock().unwrap().suspension, [true, false, false]);
    assert_eq!(app.toasts.len(), 1);
    control.lock().unwrap().fail_enqueue = false;
    app_frame(&mut app, &ctx);
    app_frame(&mut app, &ctx);
    assert_eq!(control.lock().unwrap().suspension, [true, false, false, false]);

    app.wizard.open = true;
    control.lock().unwrap().fail_enqueue = true;
    app_frame(&mut app, &ctx);
    app.set_stage(WorkflowStage::Export, &app.backend.snapshot(), &mut vec![]);
    control.lock().unwrap().fail_enqueue = false;
    control.lock().unwrap().suspension.clear();
    app_frame(&mut app, &ctx);
    assert!(control.lock().unwrap().suspension.is_empty());
}

#[test]
fn actual_app_dispatch_and_disconnect_clear_pending_show() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(fixture()));
    let control = Arc::new(Mutex::new(Control {
        fail_enqueue: true,
        events: vec![],
        ..Default::default()
    }));
    let creation = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RaptorStudioApp::new(
        &creation,
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(),
        None,
    );
    app.mesh_panel = configured_panel(&state.lock().unwrap());
    app.stage = WorkflowStage::Metrology;
    app.execute_tool(ribbon::catalog::Tool::Variants, &app.backend.snapshot(), &mut vec![], &mut None);
    for fail in [true, false] {
        control.lock().unwrap().fail_enqueue = fail;
        let text = app_frame_events(&mut app, &ctx, vec![]);
        let pos = text.iter().find(|(t, _)| t == "A anzeigen").unwrap().1;
        app_frame_events(
            &mut app,
            &ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::NONE,
                },
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
        assert_eq!(local_state(&app.mesh_panel).1, !fail);
        if fail {
            assert!(app_frame(&mut app, &ctx).contains("Synthetic enqueue error"));
        }
    }
    control
        .lock()
        .unwrap()
        .events
        .push(BackendEvent::ToastError(
            "backend worker disconnected".into(),
        ));
    let text = app_frame(&mut app, &ctx);
    assert!(!local_state(&app.mesh_panel).1);
    assert!(text.contains("backend worker disconnected"));
}

#[test]
fn actual_hidden_mesh_panel_frames_invalidate_epoch_deletion_and_not_source_or_undo() {
    let ctx = egui::Context::default();
    let state = Arc::new(Mutex::new(fixture()));
    let creation = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RaptorStudioApp::new(
        &creation,
        Box::new(SnapshotBackend(
            state.clone(),
            Arc::new(Mutex::new(Control::default())),
        )),
        WindowState::default(),
        None,
    );
    let snapshot = state.lock().unwrap().clone();
    app.mesh_panel = configured_panel(&snapshot);
    click(
        &mut app.mesh_panel,
        &snapshot,
        &egui::Context::default(),
        "A anzeigen",
    );
    app.stage = WorkflowStage::Export; // MeshPanel is NOT rendered by the actual shell.
    let text = app_frame(&mut app, &ctx);
    assert!(!text.contains("Gespeicherte Varianten"));
    assert!(local_state(&app.mesh_panel).1);
    // Same path/IDs, New+Open completed before the next snapshot.
    state.lock().unwrap().project_epoch += 2;
    app_frame(&mut app, &ctx);
    assert_eq!(local_state(&app.mesh_panel), ([None; 2], false));
    app.mesh_panel = configured_panel(&state.lock().unwrap());
    let original = state.lock().unwrap().scene.clone();
    state
        .lock()
        .unwrap()
        .scene
        .retain(|n| n.id != SceneNodeId(11));
    app_frame(&mut app, &ctx);
    assert!(local_state(&app.mesh_panel).0[0].is_none());
    assert!(local_state(&app.mesh_panel).0[1].is_some());
    state.lock().unwrap().scene = original; // Undo republishes geometry.
    app_frame(&mut app, &ctx);
    assert!(local_state(&app.mesh_panel).0[0].is_none());
    let mut source = state.lock().unwrap().scene[0].clone();
    source.id = SceneNodeId(1);
    source.kind = SceneNodeKind::PointCloud;
    state.lock().unwrap().scene.push(source);
    app_frame(&mut app, &ctx);
    state
        .lock()
        .unwrap()
        .scene
        .retain(|n| n.id != SceneNodeId(1));
    app_frame(&mut app, &ctx);
    assert!(local_state(&app.mesh_panel).0[1].is_some());
    app.stage = WorkflowStage::Mesh;
    let text = app_frame(&mut app, &ctx);
    assert!(!text.contains("Gespeicherte Varianten"));
    assert!(!text.contains("Abweichungsanalyse"));
    assert!(text.contains("Löcher automatisch schließen"));
    app.stage = WorkflowStage::Metrology;
    app.execute_tool(ribbon::catalog::Tool::Variants, &app.backend.snapshot(), &mut vec![], &mut None);
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("Gespeicherte Varianten"));
    assert!(text.contains("A wählen"));
    app.execute_tool(ribbon::catalog::Tool::Deviation, &app.backend.snapshot(), &mut vec![], &mut None);
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("ABWEICHUNGSANALYSE"));
    assert!(text.contains("NETZVERGLEICH") && text.contains("Suchradius"), "{text}");
    app.settings.saved.language = crate::preferences::Language::English;
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("MESH COMPARISON") && text.contains("Search radius"), "{text}");
}

#[test]
fn floating_and_docked_operations_share_values_and_cancel_on_retarget() {
    use ribbon::catalog::Tool;
    let ctx=egui::Context::default();
    let mut snap=fixture();
    snap.archived_variants.clear();
    snap.active_node=Some(snap.scene[0].id);
    let state=Arc::new(Mutex::new(snap.clone()));
    let sink=Arc::new(Mutex::new(Control::default()));
    let mut app=RaptorStudioApp::new(&eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(),sink.clone())), WindowState::default(),None);
    let mut commands=vec![];
    app.execute_tool(Tool::Smooth,&snap,&mut commands,&mut None);
    assert!(app_frame(&mut app,&ctx).contains("Neue Vorlage"));
    let parameters=app.mesh_panel.parameters(Tool::Smooth);
    app.settings.saved.floating_tools=true;
    app.settings.saved.language=crate::preferences::Language::English;
    app_frame(&mut app,&ctx);
    let text=app_frame(&mut app,&ctx);
    for label in ["New preset", "Apply", "Cancel"] {assert!(text.contains(label), "{text}");}
    assert_eq!(app.mesh_panel.parameters(Tool::Smooth),parameters);
    state.lock().unwrap().active_node=Some(snap.scene[1].id);
    app_frame(&mut app,&ctx);
    assert!(app.inspected_tool().is_none());
    assert!(sink.lock().unwrap().edits.is_empty());
    assert!(commands.iter().all(|c|!matches!(c,UiCommand::Mesh(_)|UiCommand::Edit(_))));
}

#[test]
fn recording_and_pause_lock_navigation_to_scan() {
    let mut snap = fixture();
    let mut app = mesh_test_app(&snap);
    for state in [ScanSessionState::Scanning, ScanSessionState::Paused] {
        snap.device.session_state = state;
        let mut cmds = Vec::new();
        for stage in WorkflowStage::ALL {
            app.set_stage(stage, &snap, &mut cmds);
            assert_eq!(app.stage, WorkflowStage::Scan);
        }
        app.execute_tool(ribbon::catalog::Tool::Smooth, &snap, &mut cmds, &mut None);
        assert_eq!(app.stage, WorkflowStage::Scan);
        assert!(app.inspected_tool().is_none());
        assert!(cmds.is_empty());
    }
}

#[test]
fn laser_plus_timeline_follows_diagnostics_and_language() {
    let mut snap = fixture();
    let node = snap.scene[0].id;
    snap.active_node = Some(node);
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.timelines.push(ScanTimeline {
        node, cursor: 1, frames: 1, voxel_mm: 0.5, noise: NoiseFilter::Classic,
        steps: Arc::new(vec![ScanStep {
            parent: 0, timestamp_us: 0, sample: vec![],
            laser: Some(LaserSummary { counts: [1; 7], camera_mm: [0.; 3], marker_rms_mm: None }),
        }]),
    });
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap.clone())), Arc::default())),
        WindowState::default(), None,
    );
    app.execute_tool(ribbon::catalog::Tool::ScanDiagnostics, &snap, &mut vec![], &mut None);
    assert!(app_frame(&mut app, &ctx).contains("Laser+ · 7 Punkte"));
    app.settings.saved.language = crate::preferences::Language::English;
    assert!(app_frame(&mut app, &ctx).contains("Laser+ · 7 points"));
    app.set_stage(WorkflowStage::Edit, &snap, &mut vec![]);
    assert!(!app_frame(&mut app, &ctx).contains("Laser+ · 7 points"));
}

#[test]
fn scanner_controls_do_not_leak_into_other_workspaces() {
    let ctx = egui::Context::default();
    let mut snap = fixture();
    snap.device.connected = true;
    snap.device.product_name = "SCOPE_SENTINEL".into();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap)), Default::default())),
        WindowState::default(), None,
    );
    for stage in WorkflowStage::ALL.into_iter().skip(1) {
        app.stage = stage;
        let text = app_frame(&mut app, &ctx);
        for forbidden in ["SCOPE_SENTINEL", "Scanner Cam", "Start Scan", "SCANNER ARMED", "TRACKING LOST"] {
            assert!(!text.contains(forbidden), "{stage:?} leaks {forbidden}");
        }
    }
}

#[test]
fn export_suppresses_marker_overlays_without_changing_preference() {
    let mut snap = fixture();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_node = Some(snap.scene[0].id);
    snap.markers.push(DetectedMarker {
        position_mm: [0.; 3], image_uv: [0.; 2], normal: [0.,0.,1.],
        curvature: [0.;3], distance_mm: 200., diameter_mm: 6., visible: true,
    });
    let mut app = mesh_test_app(&snap);
    let ctx = egui::Context::default();
    for stage in [WorkflowStage::Edit, WorkflowStage::Export, WorkflowStage::Edit] {
        app.set_stage(stage, &snap, &mut vec![]);
        app.interaction.single_pick_mode = SinglePickMode::SelectMarkers;
        app.interaction.selected_markers = vec![0];
        let labels = app_frame(&mut app, &ctx);
        assert_eq!(labels.lines().any(|label| label == "M1"), stage != WorkflowStage::Export, "{stage:?}");
        assert!(app.viewport.show_markers);
    }
}

#[test]
fn scan_marker_commands_are_scan_only() {
    assert!(transport(&UiCommand::Capture(CaptureCmd::SetMarkerMode(scan_api::MarkerMode::Local))));
    assert!(transport(&UiCommand::Capture(CaptureCmd::SetMarkerRole {
        node: scan_api::SceneNodeId(1), epoch: 0, expected: vec![], indices: vec![0],
        role: scan_api::MarkerRole::Object,
    })));
    assert!(transport(&UiCommand::Capture(CaptureCmd::LoadGlobalMarkers("map".into()))));
    assert!(transport(&UiCommand::Capture(CaptureCmd::SaveGlobalMarkers("map".into()))));
    assert!(transport(&UiCommand::Capture(CaptureCmd::ClearGlobalMarkers)));
    assert!(transport(&UiCommand::Capture(CaptureCmd::SetTurntablePlane(true))));
    assert!(transport(&UiCommand::Capture(CaptureCmd::DeleteScanMarkers {
        node: scan_api::SceneNodeId(1), epoch: 0, expected: vec![], indices: vec![0],
    })));
}

#[test]
fn physical_start_is_disarmed_until_returning_to_scan() {
    let snap = fixture();
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(egui::Context::default()),
        Box::new(SnapshotBackend(Arc::new(Mutex::new(snap.clone())), control.clone())),
        WindowState::default(), None,
    );
    let mut commands = Vec::new();
    app.set_stage(WorkflowStage::Edit, &snap, &mut commands);
    app.set_stage(WorkflowStage::Export, &snap, &mut commands);
    for tool in [ribbon::catalog::Tool::Exposure, ribbon::catalog::Tool::Device] {
        app.execute_tool(tool, &snap, &mut commands, &mut None);
        assert_eq!(app.stage, WorkflowStage::Export);
    }
    app.set_stage(WorkflowStage::Scan, &snap, &mut commands);
    assert_eq!(control.lock().unwrap().suspension, [true, false]);
    assert!(!commands.iter().any(transport));
}

pub(super) fn mesh_test_app(snap: &AppStateSnapshot) -> RaptorStudioApp {
    RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(egui::Context::default()),
        Box::new(SnapshotBackend(
            Arc::new(Mutex::new(snap.clone())),
            Default::default(),
        )),
        WindowState::default(),
        None,
    )
}

#[test]
fn inspection_catalog_guards_unavailable_measurements() {
    use ribbon::catalog::Tool::*;
    let mut snap = fixture();
    snap.active_node = Some(snap.scene[0].id);
    snap.scene[0].vertex_count = 0;
    let app = mesh_test_app(&snap);
    assert!(app.missing_for_apply(Datum, &snap).is_some());
    assert!(app.missing_for_apply(Heatmap, &snap).is_some());
    snap.scene[0].vertex_count = 12;
    assert!(app.missing_for_apply(Heatmap, &snap).is_none());
    assert!(matches!(SmoothFusion.item().icon, crate::icons::Icon::SmoothFusion));
    assert!(matches!(SolidCopy.item().icon, crate::icons::Icon::SolidCopy));
}

#[test]
fn mesh_only_reconstruct_requires_raw_support_and_never_fuses_a_mesh() {
    use ribbon::catalog::Tool::Reconstruct;
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.active_node = Some(snap.scene[0].id);
    let mut app = mesh_test_app(&snap);
    let mut commands = vec![];
    app.execute_tool(Reconstruct, &snap, &mut commands, &mut None);
    assert_eq!(
        app.inspected_tool(),
        cfg!(feature = "experimental-t14").then_some(Reconstruct)
    );
    assert!(app.missing_for_apply(Reconstruct, &snap).is_some());
    let mut ctx = PanelCtx {
        snap: &snap,
        commands: &mut commands,
        fit_node: &mut None,
        selected_points: 0,
        interaction: &mut app.interaction,
    };
    assert!(!app.mesh_panel.apply_operation(&mut ctx, Reconstruct));
    assert!(!commands.iter().any(|c| matches!(c, UiCommand::Mesh(_))));
}

#[test]
fn cancel_preserves_generate_draft_across_shared_mesh_controls() {
    use ribbon::catalog::Tool::{Features, Generate, Reconstruct};
    use serde_json::json;
    let mut snap = fixture();
    snap.archived_variants.clear();
    snap.scene[0].kind = SceneNodeKind::PointCloud;
    snap.active_node = Some(snap.scene[0].id);
    let mut app = mesh_test_app(&snap);
    let mut commands = vec![];
    app.execute_tool(Generate, &snap, &mut commands, &mut None);
    let mut saved = app.mesh_panel.parameters(Generate);
    saved["resolution"] = json!({"voxel_mm": 0.25});
    saved["gap"] = json!("small");
    saved["gap_mm"] = json!(8.0);
    assert!(app.mesh_panel.restore(Generate, &saved));
    app.finish_operation(&snap, &mut commands, false);
    app.execute_tool(Generate, &snap, &mut commands, &mut None);
    let mut edited = saved.clone();
    edited["resolution"] = json!({"voxel_mm": 0.5});
    assert!(app.mesh_panel.restore(Generate, &edited));
    app.finish_operation(&snap, &mut commands, true);

    app.execute_tool(Reconstruct, &snap, &mut commands, &mut None);
    let mut reconstruction = app.mesh_panel.parameters(Reconstruct);
    reconstruction["resolution"] = json!({"voxel_mm": 1.0});
    assert!(app.mesh_panel.restore(Reconstruct, &reconstruction));
    app.execute_tool(Features, &snap, &mut commands, &mut None);
    let mut features = app.mesh_panel.parameters(Features);
    features["gap"] = json!("off");
    features["gap_mm"] = json!(4.0);
    assert!(app.mesh_panel.restore(Features, &features));
    app.execute_tool(Generate, &snap, &mut commands, &mut None);
    assert_eq!(app.mesh_panel.parameters(Generate), saved);
}

#[test]
fn mesh_ribbon_is_contextual_and_only_auto_fill_edits_the_selected_mesh() {
    let ctx = egui::Context::default();
    let mut snap = fixture();
    let mut editable = snap.scene[0].clone();
    editable.id = SceneNodeId(99);
    snap.scene.push(editable);
    snap.active_node = Some(SceneNodeId(11)); // archived
    let state = Arc::new(Mutex::new(snap));
    let control = Arc::new(Mutex::new(Control::default()));
    let creation = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RaptorStudioApp::new(
        &creation,
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(),
        None,
    );
    const AUTO: &str = "Löcher automatisch schließen";
    let press = |app: &mut RaptorStudioApp, label| {
        let (_, pos) = app_frame_events(app, &ctx, vec![])
            .into_iter()
            .find(|(t, _)| t == label)
            .unwrap_or_else(|| panic!("missing {label}"));
        let mut events = vec![egui::Event::PointerMoved(pos)];
        for pressed in [true, false] {
            events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed,
                modifiers: egui::Modifiers::NONE,
            });
        }
        app_frame_events(app, &ctx, events);
    };
    app.stage = WorkflowStage::Metrology;
    assert!(!app_frame(&mut app, &ctx).contains("Region malen"));
    app.stage = WorkflowStage::Mesh;
    press(&mut app, AUTO);
    state.lock().unwrap().active_node = Some(SceneNodeId(99));
    press(&mut app, "Region malen");
    press(&mut app, "Löcher füllen");
    assert!(control.lock().unwrap().hole_fills.is_empty());
    press(&mut app, AUTO);
    assert!(control.lock().unwrap().hole_fills.is_empty(), "opening a tool must not edit geometry");
    press(&mut app, "Anwenden");
    let control = control.lock().unwrap();
    assert_eq!(control.hole_fills.len(), 1);
    assert_eq!(control.hole_fills[0].0, SceneNodeId(99));
    assert_eq!(control.hole_fills[0].1.max_perimeter_mm, 40.0);
}
