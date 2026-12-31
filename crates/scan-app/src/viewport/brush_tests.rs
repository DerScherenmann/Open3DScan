use super::*;
use egui::{Event, Modifiers, PointerButton, pos2};
use scan_api::{EditCmd, SelectionTool};
use scan_backend::MockScannerBackend;

fn stroke(xs: &[f32], additive: bool, shift: bool, switch_project: bool) -> Vec<UiCommand> {
    let backend = MockScannerBackend::new();
    let mut snap = backend.snapshot();
    let target = snap.active_node.unwrap();
    let cloud = backend.point_cloud_buffer(target).unwrap();
    snap.selection_tool = SelectionTool::Brush { radius_px: 24.0 };
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = cloud.positions[0];
    view.selection_additive = additive;
    let ctx = egui::Context::default();
    let prefs = crate::preferences::Preferences::default();
    let mut commands = Vec::new();
    let modifiers = Modifiers {
        shift,
        ..Default::default()
    };
    for i in 0..=xs.len() {
        let mut events = vec![Event::ModifiersChanged(modifiers)];
        if i > 0 {
            let pos = pos2(xs[i - 1], 400.0);
            events.push(Event::PointerMoved(pos));
            if i == 1 || i == xs.len() {
                events.push(Event::PointerButton {
                    pos,
                    button: PointerButton::Primary,
                    pressed: i == 1,
                    modifiers,
                });
            }
        }
        if switch_project && i == xs.len() {
            snap.project_epoch += 1;
        }
        let mut out = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1000.0, 800.0))),
                events,
                ..Default::default()
            },
            |ui| {
                view.ui(
                    ui,
                    None,
                    &backend,
                    &snap,
                    &mut commands,
                    0.0,
                    true,
                    &mut ViewportInteraction::default(),
                    &prefs,
                );
            },
        );
        out.textures_delta.clear();
        if i < xs.len() {
            assert!(commands.is_empty(), "worker edit before pointer release");
        }
    }
    commands
}

#[test]
fn brush_one_worker_edit_per_stroke() {
    let cmds = stroke(&[400., 490., 500., 510., 500., 600.], false, false, false);
    assert_eq!(cmds.len(), 1);
    assert!(matches!(&cmds[0], UiCommand::Edit(EditCmd::SelectPoints {
        indices, additive: false, deselect: false, ..
    }) if indices.contains(&0) && indices.windows(2).all(|p| p[0] < p[1])));
}

#[test]
fn brush_sweeps_between_frames_and_supports_single_dabs() {
    for xs in [
        &[400., 430., 600.][..],
        &[500., 500.],
        &[500., 500., 500., 500.],
    ] {
        for shift in [false, true] {
            let cmds = stroke(xs, true, shift, false);
            assert!(
                matches!(cmds.as_slice(), [UiCommand::Edit(EditCmd::SelectPoints {
                indices, additive: true, deselect, ..
            })] if indices.contains(&0) && *deselect == shift)
            );
        }
    }
}

#[test]
fn brush_discards_stroke_on_project_switch() {
    assert!(stroke(&[400., 500., 510.], true, false, true).is_empty());
}
