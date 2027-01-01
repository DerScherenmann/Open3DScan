use super::*;
use egui::{Event, Modifiers, PointerButton, pos2};
use scan_api::{EditCmd, SelectionTool};
use scan_backend::MockScannerBackend;

fn stroke(xs: &[f32], additive: bool, shift: bool, switch_project: bool) -> Vec<UiCommand> {
    gesture(xs, additive, shift, switch_project, SelectionTool::Brush { radius_px: 24.0 })
}

#[test]
fn connected_body_click_is_bound_and_drag_is_not_a_click() {
    for shift in [false, true] {
        let cmd = gesture(&[500., 500.], false, shift, false, SelectionTool::ConnectedBody);
        assert!(matches!(cmd.as_slice(), [UiCommand::Edit(EditCmd::SelectBody {
            gap_mm: 0.5, deselect, ..
        })] if *deselect == shift));
    }
    assert!(gesture(&[500., 500.], false, false, true, SelectionTool::ConnectedBody).is_empty());
    assert!(gesture(&[500., 560., 600.], false, false, false, SelectionTool::ConnectedBody).is_empty());
}

#[test]
fn connected_body_seed_is_frontmost_not_first_in_buffer() {
    let view = ViewportWidget::new(None);
    let camera = &view.main_pane.camera;
    let eye = camera.eye();
    let front = std::array::from_fn(|i| (camera.target[i] + eye[i]) * 0.5);
    let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(800., 800.));
    let seed = picking::pick_surface_index(camera, rect, 1., scan_compute::camera::identity_mat4(),
        &[camera.target, front], rect.center(), 5.);
    assert_eq!(seed, Some(1));
}

fn gesture(xs: &[f32], additive: bool, shift: bool, switch_project: bool, tool: SelectionTool) -> Vec<UiCommand> {
    let backend = MockScannerBackend::new();
    let mut snap = backend.snapshot();
    let target = snap.active_node.unwrap();
    let cloud = backend.point_cloud_buffer(target).unwrap();
    snap.selection_tool = tool;
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = cloud.positions[0];
    view.selection_additive = additive;
    let ctx = egui::Context::default();
    use crate::preferences::{Language, Preferences};
    let prefs = Preferences {
        language: if shift { Language::Deutsch } else { Language::English },
        ..Preferences::default()
    };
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
