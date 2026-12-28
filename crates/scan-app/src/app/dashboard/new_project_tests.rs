use super::*;
use crate::preferences::Language;

fn frame(
    app: &mut RaptorStudioApp,
    ctx: &egui::Context,
    events: Vec<egui::Event>,
) -> Vec<(String, Pos2)> {
    let mut native = eframe::Frame::_new_kittest();
    let mut out = ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(960., 620.))),
            events,
            ..Default::default()
        },
        |ui| eframe::App::ui(app, ui, &mut native),
    );
    out.textures_delta.clear();
    out.shapes
        .iter()
        .filter_map(|s| match &s.shape {
            egui::epaint::Shape::Text(t) => {
                Some((t.galley.text().into(), t.visual_bounding_rect().center()))
            }
            _ => None,
        })
        .collect()
}

fn click(app: &mut RaptorStudioApp, ctx: &egui::Context, label: &str) {
    frame(app, ctx, vec![]);
    let pos = frame(app, ctx, vec![])
        .into_iter()
        .find(|(t, _)| t == label)
        .unwrap_or_else(|| panic!("missing {label}"))
        .1;
    for pressed in [true, false] {
        frame(
            app,
            ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    pressed,
                    button: egui::PointerButton::Primary,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
}

#[test]
fn new_project_preserves_unsaved_scene_until_confirmed() {
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(scan_backend::MockScannerBackend::new()),
        WindowState::default(),
        None,
    );
    app.stage = WorkflowStage::Edit;
    app.settings.saved.language = Language::English;
    let before = app.backend.snapshot();
    assert!(!before.scene.is_empty());
    app.open_switcher(&before, &mut vec![]);
    app.dashboard.as_mut().unwrap().ready = true;
    click(&mut app, &ctx, "New project");
    click(&mut app, &ctx, "Cancel");
    assert_eq!(app.backend.snapshot().project_epoch, before.project_epoch);
    assert_eq!(app.backend.snapshot().scene.len(), before.scene.len());
    app.settings.saved.language = Language::Deutsch;
    click(&mut app, &ctx, "Neues Projekt");
    click(&mut app, &ctx, "Projekt verwerfen");
    frame(&mut app, &ctx, vec![]);
    assert!(app.dashboard.is_none());
    assert!(app.backend.snapshot().scene.is_empty());
    assert_ne!(app.backend.snapshot().project_epoch, before.project_epoch);
}

#[test]
fn startup_new_project_rejects_stale_confirmation_and_creates_when_empty() {
    let ctx = egui::Context::default();
    let mut app = RaptorStudioApp::new(
        &eframe::CreationContext::_new_kittest(ctx.clone()),
        Box::new(scan_backend::MockScannerBackend::new()),
        WindowState::default(),
        None,
    )
    .with_dashboard();
    app.settings.saved.language = Language::English;
    app.dashboard.as_mut().unwrap().ready = true;
    click(&mut app, &ctx, "New project");
    frame(&mut app, &ctx, vec![]);
    let labels = frame(&mut app, &ctx, vec![]);
    assert!(labels.iter().any(|(t, _)| t.contains("Unsaved changes")));
    app.backend
        .send(UiCommand::Project(ProjectCmd::NewProject))
        .unwrap();
    let epoch = app.backend.snapshot().project_epoch;
    let labels = frame(&mut app, &ctx, vec![]);
    assert!(!labels.iter().any(|(t, _)| t == "Discard project"));
    assert_eq!(app.backend.snapshot().project_epoch, epoch);
    app = app.with_dashboard();
    app.dashboard.as_mut().unwrap().ready = true;
    click(&mut app, &ctx, "New project");
    frame(&mut app, &ctx, vec![]);
    assert_ne!(app.backend.snapshot().project_epoch, epoch);
    assert!(app.dashboard.is_none());
}
