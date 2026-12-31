use super::*;

#[test]
fn original_cloud_busy_blocks_clone_and_failed_estimate_stops_waiting() {
    let (mut app, ctx, state, control) = setup();
    state.lock().unwrap().active_job = Some(JobProgress {
        label: "busy".into(),
        fraction: None,
    });
    assert!(!app_frame(&mut app, &ctx).contains("Klonen"));
    click_button(&mut app, &ctx, "Werkstück", egui::PointerButton::Secondary);
    click_text(&mut app, &ctx, "Klonen");
    assert!(control.lock().unwrap().projects.is_empty());
    state.lock().unwrap().active_job = None;
    click_text(&mut app, &ctx, "Speichern");
    state.lock().unwrap().active_job = Some(JobProgress {
        label: "estimate".into(),
        fraction: None,
    });
    assert!(app_frame(&mut app, &ctx).contains("Größen werden einmalig ermittelt"));
    click_text(&mut app, &ctx, "Projekt speichern");
    assert_eq!(control.lock().unwrap().projects.len(), 1);
    state.lock().unwrap().active_job = None;
    assert!(app_frame(&mut app, &ctx).contains("Größenschätzung nicht verfügbar"));
}

#[test]
fn original_cloud_empty_scene_shortcuts_allow_full_saving() {
    let (mut app, ctx, state, control) = setup();
    state.lock().unwrap().scene.clear();
    state.lock().unwrap().project_path = Some("empty.raptor-proj".into());
    for shift in [false, true] {
        app_frame_events(
            &mut app,
            &ctx,
            vec![egui::Event::Key {
                key: Key::S,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers {
                    ctrl: true,
                    command: true,
                    shift,
                    ..Default::default()
                },
            }],
        );
        app_frame_events(
            &mut app,
            &ctx,
            vec![egui::Event::Key {
                key: Key::S,
                physical_key: None,
                pressed: false,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
    }
    assert!(
        matches!(control.lock().unwrap().projects.first(), Some(ProjectCmd::SaveProject(p)) if p == &PathBuf::from("empty.raptor-proj"))
    );
    assert!(app.project_dialog.is_some());
}

#[test]
fn original_cloud_closed_dialog_does_not_read_snapshot() {
    let (mut app, ctx, _, control) = setup();
    let before = control.lock().unwrap().snapshot_reads;
    app.ui_project_dialog(&ctx, &mut Vec::new());
    assert_eq!(control.lock().unwrap().snapshot_reads, before);
}

#[test]
fn original_cloud_missing_source_has_no_clone_row() {
    let (mut app, ctx, state, _) = setup();
    state.lock().unwrap().cloud_originals.clear();
    let text = app_frame(&mut app, &ctx);
    assert!(
        !text.contains("Klonen") && !text.contains("Ausgangsstand"),
        "{text}"
    );
}

fn setup() -> (
    RaptorStudioApp,
    egui::Context,
    Arc<Mutex<AppStateSnapshot>>,
    Arc<Mutex<Control>>,
) {
    let ctx = egui::Context::default();
    let mut snap = scan_backend::MockScannerBackend::new().snapshot();
    snap.scene[0].name = "Werkstück".into();
    snap.cloud_originals = vec![CloudOriginalInfo {
        node: snap.scene[0].id,
        points: 12345,
        from_scan: true,
    }];
    let state = Arc::new(Mutex::new(snap));
    let control = Arc::new(Mutex::new(Control::default()));
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(SnapshotBackend(state.clone(), control.clone())),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    (app, ctx, state, control)
}
fn click_text(app: &mut RaptorStudioApp, ctx: &egui::Context, label: &str) {
    click_button(app, ctx, label, egui::PointerButton::Primary);
}
fn click_button(
    app: &mut RaptorStudioApp,
    ctx: &egui::Context,
    label: &str,
    button: egui::PointerButton,
) {
    app_frame(app, ctx);
    let shapes = app_frame_events(app, ctx, vec![]);
    let pos = shapes
        .iter()
        .rev()
        .find(|(t, _)| t == label)
        .unwrap_or_else(|| panic!("missing {label}: {shapes:?}"))
        .1;
    for pressed in [true, false] {
        app_frame_events(
            app,
            ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
}
#[test]
fn original_cloud_empty_scene_allows_full_but_not_compact() {
    let (mut app, ctx, state, control) = setup();
    state.lock().unwrap().scene.clear();
    click_text(&mut app, &ctx, "Speichern");
    assert!(app.project_dialog.is_some());
    click_text(&mut app, &ctx, "Nur aktueller Stand als neue Datei");
    assert!(!app.project_dialog.as_ref().unwrap().compact);
    assert!(app_frame(&mut app, &ctx).contains("Leere Szene"));
    click_text(&mut app, &ctx, "Projekt speichern");
    assert!(matches!(
        control.lock().unwrap().projects.last(),
        Some(ProjectCmd::SaveProject(_))
    ));
}
#[test]
fn original_cloud_scene_cleared_before_compact_submit() {
    let (mut app, ctx, state, control) = setup();
    click_text(&mut app, &ctx, "Speichern");
    click_text(&mut app, &ctx, "Nur aktueller Stand als neue Datei");
    state.lock().unwrap().scene.clear();
    click_text(&mut app, &ctx, "Projekt speichern");
    assert!(app.project_dialog.is_some());
    assert!(
        !control
            .lock()
            .unwrap()
            .projects
            .iter()
            .any(|c| matches!(c, ProjectCmd::SaveCompactCopy { .. }))
    );
}
#[test]
fn original_cloud_full_default_escape_and_unique_requests() {
    let (mut app, ctx, state, control) = setup();
    click_text(&mut app, &ctx, "Speichern");
    assert!(!app.project_dialog.as_ref().unwrap().compact);
    let first = app.project_dialog.as_ref().unwrap().request;
    app_frame_events(
        &mut app,
        &ctx,
        vec![egui::Event::Key {
            key: Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    assert!(app.project_dialog.is_none());
    assert_eq!(control.lock().unwrap().projects.len(), 1);
    click_text(&mut app, &ctx, "Speichern");
    assert_ne!(app.project_dialog.as_ref().unwrap().request, first);
    state.lock().unwrap().project_sizes = Some(ProjectSizes {
        request: first,
        full_bytes: 987654,
        compact_bytes: 456789,
    });
    assert!(!app_frame(&mut app, &ctx).contains("987654 B"));
    click_text(&mut app, &ctx, "Projekt speichern");
    assert!(matches!(
        control.lock().unwrap().projects.last(),
        Some(ProjectCmd::SaveProject(_))
    ));
}
#[test]
fn original_cloud_english_baseline_and_save_shortcuts() {
    let (mut app, ctx, state, control) = setup();
    app.settings.saved.language = crate::preferences::Language::English;
    state.lock().unwrap().cloud_originals[0].from_scan = false;
    state.lock().unwrap().project_path = Some("known.raptor-proj".into());
    assert!(app_frame(&mut app, &ctx).contains("Baseline"));
    let key = |shift| egui::Event::Key {
        key: Key::S,
        physical_key: None,
        pressed: true,
        repeat: false,
        modifiers: egui::Modifiers {
            ctrl: true,
            command: true,
            shift,
            ..Default::default()
        },
    };
    app_frame_events(&mut app, &ctx, vec![key(false)]);
    assert!(
        matches!(control.lock().unwrap().projects.last(), Some(ProjectCmd::SaveProject(p)) if p == &PathBuf::from("known.raptor-proj"))
    );
    app_frame_events(
        &mut app,
        &ctx,
        vec![egui::Event::Key {
            key: Key::S,
            physical_key: None,
            pressed: false,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        }],
    );
    app_frame_events(&mut app, &ctx, vec![key(true)]);
    assert!(app.project_dialog.is_some());
    let text = app_frame(&mut app, &ctx);
    assert!(
        text.contains("Full project") && text.contains("Current state only as a new file"),
        "{text}"
    );
    click_text(&mut app, &ctx, "Cancel");
    assert!(app.project_dialog.is_none());
}
#[test]
fn original_cloud_clone_click_is_epoch_bound() {
    let (mut app, ctx, state, control) = setup();
    assert!(app_frame(&mut app, &ctx).contains("Original"));
    assert!(!app_frame(&mut app, &ctx).contains("Klonen"));
    click_button(&mut app, &ctx, "Werkstück", egui::PointerButton::Secondary);
    click_text(&mut app, &ctx, "Klonen");
    let s = state.lock().unwrap();
    assert!(
        matches!(control.lock().unwrap().projects.as_slice(), [ProjectCmd::CloneOriginal { node, epoch }] if *node == s.scene[0].id && *epoch == s.project_epoch)
    );
}
#[test]
fn original_cloud_estimates_are_labelled_and_human_readable() {
    for (language, save, estimate, unavailable) in [
        (
            crate::preferences::Language::Deutsch,
            "Speichern",
            "Schätzung (Stand bei Dialogöffnung)",
            "Größenschätzung nicht verfügbar",
        ),
        (
            crate::preferences::Language::English,
            "Save",
            "Estimate (state when dialog opened)",
            "Size estimate unavailable",
        ),
    ] {
        let (mut app, ctx, state, _) = setup();
        app.settings.saved.language = language;
        click_text(&mut app, &ctx, save);
        assert!(app_frame(&mut app, &ctx).contains(unavailable));
        let request = app.project_dialog.as_ref().unwrap().request;
        for (full_bytes, compact_bytes, full, compact) in [
            (1024, 45, "1.0 KiB", "45 B"),
            (1073741824, 1048576, "1.0 GiB", "1.0 MiB"),
        ] {
            state.lock().unwrap().project_sizes = Some(ProjectSizes {
                request,
                full_bytes,
                compact_bytes,
            });
            let text = app_frame(&mut app, &ctx);
            assert!(
                text.contains(estimate) && text.contains(full) && text.contains(compact),
                "{text}"
            );
        }
    }
}
#[test]
fn original_cloud_save_dialog_requests_once_and_cancels() {
    let (mut app, ctx, state, control) = setup();
    click_text(&mut app, &ctx, "Speichern");
    for _ in 0..3 {
        app_frame(&mut app, &ctx);
    }
    let request = match control.lock().unwrap().projects.as_slice() {
        [ProjectCmd::EstimateProject { request, .. }] => *request,
        other => panic!("{other:?}"),
    };
    state.lock().unwrap().project_sizes = Some(ProjectSizes {
        request,
        full_bytes: 123,
        compact_bytes: 45,
    });
    let text = app_frame(&mut app, &ctx);
    assert!(text.contains("123 B") && text.contains("45 B"), "{text}");
    click_text(&mut app, &ctx, "Abbrechen");
    assert!(app.project_dialog.is_none());
    assert_eq!(control.lock().unwrap().projects.len(), 1);
}
#[test]
fn original_cloud_compact_suggests_new_name_without_replacing_custom_path() {
    let (mut app, ctx, state, _) = setup();
    state.lock().unwrap().project_path = Some("folder/session.raptor-proj".into());
    click_text(&mut app, &ctx, "Speichern");
    click_text(&mut app, &ctx, "Nur aktueller Stand als neue Datei");
    assert_eq!(
        app.project_dialog.as_ref().unwrap().path,
        "folder/session-compact.raptor-proj"
    );
    click_text(&mut app, &ctx, "Vollständig");
    assert_eq!(
        app.project_dialog.as_ref().unwrap().path,
        "folder/session.raptor-proj"
    );
    app.project_dialog.as_mut().unwrap().path = "my-choice.raptor-proj".into();
    click_text(&mut app, &ctx, "Nur aktueller Stand als neue Datei");
    assert_eq!(
        app.project_dialog.as_ref().unwrap().path,
        "my-choice.raptor-proj"
    );
}
#[test]
fn original_cloud_compact_click_and_stale_dialog() {
    let (mut app, ctx, state, control) = setup();
    click_text(&mut app, &ctx, "Speichern");
    click_text(&mut app, &ctx, "Nur aktueller Stand als neue Datei");
    app.project_dialog.as_mut().unwrap().path = "original-cloud-ui-test-new.raptor-proj".into();
    click_text(&mut app, &ctx, "Projekt speichern");
    assert!(
        matches!(control.lock().unwrap().projects.last(), Some(ProjectCmd::SaveCompactCopy { epoch, .. }) if *epoch == state.lock().unwrap().project_epoch)
    );
    click_text(&mut app, &ctx, "Speichern");
    state.lock().unwrap().project_epoch += 1;
    app_frame(&mut app, &ctx);
    assert!(app.project_dialog.is_none());
}
