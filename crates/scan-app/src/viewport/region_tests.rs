use super::*;
use egui::{Event, Modifiers, PointerButton, Rect, Sense, pos2, vec2};

fn stroke(xs: &[f32], shift: bool) -> Option<PaintStroke> {
    let ctx = egui::Context::default();
    let mut gesture = Gesture::default();
    let mut result = None;
    for i in 0..=xs.len() {
        let mut events = vec![];
        if i > 0 {
            let pos = pos2(xs[i - 1], 100.);
            let modifiers = Modifiers {
                shift: shift && i == 1,
                ..Default::default()
            };
            events.extend([Event::ModifiersChanged(modifiers), Event::PointerMoved(pos)]);
            if i == 1 || i == xs.len() {
                events.push(Event::PointerButton {
                    pos,
                    button: PointerButton::Primary,
                    pressed: i == 1,
                    modifiers,
                });
            }
        }
        ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(400., 200.))),
                events,
                ..Default::default()
            },
            |ui| {
                let (_, response) =
                    ui.allocate_exact_size(vec2(380., 180.), Sense::click_and_drag());
                let completed = gesture.update(&response, 4., |p| {
                    Some((([p.x * 0.5, p.y * 0.5, 0.], [0., 0., 1.]), 2.))
                });
                if completed.is_some() {
                    assert_eq!(i, xs.len());
                    result = completed;
                }
            },
        )
        .textures_delta
        .clear();
    }
    result
}
#[test]
fn single_click_and_swept_erase_lock_shift_on_press() {
    let dab = stroke(&[50., 50.], false).unwrap();
    assert!(!dab.erase);
    assert_eq!(dab.samples.len(), 1);
    assert_eq!(dab.radius_mm, 2.);
    let drag = stroke(&[40., 160., 200.], true).unwrap();
    assert!(drag.erase);
    assert_eq!(drag.samples[0].0[0], 20.);
    assert_eq!(drag.samples.last().unwrap().0[0], 100.);
    assert!(
        drag.samples
            .windows(2)
            .all(|p| (p[0].0[0] - p[1].0[0]).abs() <= 2.001)
    );
}
use super::super::{ViewportWidget, variant_tests::ScriptedBackend};
use crate::paint;
fn scene() -> ScriptedBackend {
    let mut state = crate::panels::scene_tree::rebuild_tests::fixture();
    state.scene[2].transform = scan_compute::camera::identity_mat4();
    state.active_node = Some(state.scene[2].id);
    state.selection_tool = scan_api::SelectionTool::Brush { radius_px: 15. };
    ScriptedBackend {
        state,
        mesh: MeshBuffer {
            positions: vec![
                [0., 0., 0.],
                [30., -30., 0.],
                [30., 30., 0.],
                [-30., 30., 0.],
                [-30., -30., 0.],
            ],
            normals: vec![[0., 0., 1.]; 5],
            indices: vec![[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 1]],
            ..Default::default()
        },
    }
}
fn frame(ctx: &egui::Context, view: &mut ViewportWidget, b: &ScriptedBackend, events: Vec<Event>) {
    let mut commands = vec![];
    ctx.run_ui(
        egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800., 600.))),
            events,
            ..Default::default()
        },
        |ui| {
            view.ui(
                ui,
                None,
                b,
                &b.state,
                &mut commands,
                0.,
                true,
                &mut Default::default(),
                &Default::default(),
            );
        },
    )
    .textures_delta
    .clear();
    assert!(commands.is_empty());
}
fn click(pressed: bool) -> Vec<Event> {
    let pos = pos2(400., 300.);
    vec![
        Event::PointerMoved(pos),
        Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        },
    ]
}
#[test]
fn fill_stops_at_crease_and_does_not_jump_to_nearby_sheet() {
    let mut m = scene().mesh;
    m.positions
        .extend([[0., 0., 0.01], [1., 0., 0.01], [1., 1., 0.01]]);
    m.normals.extend([[0., 0., 1.]; 3]);
    m.indices.push([5, 6, 7]);
    m.normals[1] = [1., 0., 0.];
    assert_eq!(fill(&m, [0.; 3], [0., 0., 1.], 35.), vec![0, 2, 3, 4]);
}
#[test]
fn lasso_around_center_does_not_fill_whole_plane() {
    let b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = [0.; 3];
    view.main_pane.camera.distance = 100.;
    paint::begin(&ctx, &b.state);
    let mut e = paint::get(&ctx).unwrap();
    e.mode = paint::Mode::Lasso;
    paint::put(&ctx, e);
    frame(&ctx, &mut view, &b, vec![]);
    let start = pos2(390., 290.);
    let button = |pressed| Event::PointerButton {
        pos: start,
        button: PointerButton::Primary,
        pressed,
        modifiers: Default::default(),
    };
    frame(
        &ctx,
        &mut view,
        &b,
        vec![Event::PointerMoved(start), button(true)],
    );
    for pos in [pos2(410., 290.), pos2(410., 310.), pos2(390., 310.), start] {
        frame(&ctx, &mut view, &b, vec![Event::PointerMoved(pos)]);
    }
    frame(&ctx, &mut view, &b, vec![button(false)]);
    let e = paint::get(&ctx).unwrap();
    assert_eq!(
        e.draft.paint.mask(&b.mesh),
        vec![Some(0), None, None, None, None]
    );
}
#[test]
fn click_fill_selects_plane_in_one_stroke() {
    let b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = [0.; 3];
    paint::begin(&ctx, &b.state);
    let mut e = paint::get(&ctx).unwrap();
    e.mode = paint::Mode::Fill;
    paint::put(&ctx, e);
    frame(&ctx, &mut view, &b, vec![]);
    frame(&ctx, &mut view, &b, click(true));
    frame(&ctx, &mut view, &b, click(false));
    let e = paint::get(&ctx).unwrap();
    assert_eq!(e.draft.paint.regions[0].strokes.len(), 1);
    assert_eq!(e.draft.paint.mask(&b.mesh), vec![Some(0); 5]);
}
#[test]
fn viewport_appends_only_to_current_visible_draft() {
    for change in 0..5 {
        let mut b = scene();
        let ctx = egui::Context::default();
        let mut view = ViewportWidget::new(None);
        view.main_pane.camera.target = [0.; 3];
        paint::begin(&ctx, &b.state);
        frame(&ctx, &mut view, &b, vec![]);
        frame(&ctx, &mut view, &b, click(true));
        match change {
            1 => b.state.scene[2].visible = false,
            2 => b.state.project_epoch += 1,
            3 => b.state.parametric[0].version += 1,
            4 => b.mesh.revision += 1,
            _ => (),
        }
        frame(&ctx, &mut view, &b, click(false));
        let e = paint::get(&ctx).unwrap();
        assert_eq!(
            e.draft.paint.regions[0].strokes.len(),
            usize::from(change == 0)
        );
        assert!(e.old.paint.regions.is_empty());
    }
}
#[test]
fn ctrl_wheel_only_changes_diameter_regular_wheel_zooms() {
    let b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    paint::begin(&ctx, &b.state);
    frame(&ctx, &mut view, &b, vec![]);
    let wheel = |modifiers| {
        vec![
            Event::PointerMoved(pos2(400., 300.)),
            Event::ModifiersChanged(modifiers),
            Event::MouseWheel {
                phase: egui::TouchPhase::Move,
                source: egui::MouseWheelSource::Unknown,
                unit: egui::MouseWheelUnit::Point,
                delta: vec2(0., 120.),
                modifiers,
            },
        ]
    };
    let distance = view.main_pane.camera.distance;
    let diameter = paint::get(&ctx).unwrap().diameter_mm;
    frame(&ctx, &mut view, &b, wheel(Modifiers::CTRL));
    let resized = paint::get(&ctx).unwrap().diameter_mm;
    frame(&ctx, &mut view, &b, vec![]);
    assert!(resized > diameter);
    assert_eq!(distance, view.main_pane.camera.distance);
    frame(&ctx, &mut view, &b, wheel(Modifiers::NONE));
    assert_ne!(distance, view.main_pane.camera.distance);
    assert_eq!(resized, paint::get(&ctx).unwrap().diameter_mm);
}
#[test]
fn cached_mask_and_matching_displacement_do_not_recolor_source() {
    let mut b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = [0.; 3];
    paint::begin(&ctx, &b.state);
    let overlay = |view: &ViewportWidget| {
        let m = &view.region.as_ref().unwrap().overlay;
        (m.revision, m.colors_rgba.clone())
    };
    frame(&ctx, &mut view, &b, vec![]);
    frame(&ctx, &mut view, &b, click(true));
    frame(&ctx, &mut view, &b, click(false));
    let mask = overlay(&view);
    assert_eq!(mask.1.len(), 5);
    assert_ne!(mask.1[0], mask.1[1]);
    frame(&ctx, &mut view, &b, vec![]);
    assert_eq!(mask, overlay(&view));
    b.state.rebuild_preview = Some(scan_api::RebuildPreview {
        detail_probe: None,
        detail_scores: vec![],
        detail_status: Default::default(),
        draft: paint::get(&ctx).unwrap().draft,
        displacement: Arc::from([0., 0.25, 0.5, 0.75, 1.]),
        vertices: 5,
        triangles: 4,
        open_edges: 0,
        overfull_edges: 0,
        old_open_edges: 0,
        old_overfull_edges: 0,
    });
    frame(&ctx, &mut view, &b, vec![]);
    let heat = overlay(&view);
    assert_ne!(mask.0, heat.0);
    assert_eq!(heat.1[0], [0, 0, 255, 255]);
    assert_eq!(heat.1[4], [255, 0, 0, 255]);
    frame(&ctx, &mut view, &b, vec![]);
    assert_eq!(heat, overlay(&view));
    b.state.rebuild_preview.as_mut().unwrap().draft.version += 1;
    frame(&ctx, &mut view, &b, vec![]);
    assert_eq!(mask.1, overlay(&view).1);
    assert!(b.mesh.colors_rgba.is_empty());
}
#[test]
fn detail_overlay_reserves_red_for_rescan_and_tracks_status_changes() {
    let mut b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    paint::begin(&ctx, &b.state);
    let mut editor = paint::get(&ctx).unwrap();
    editor.draft.paint.regions[0].detail_mm = Some(0.375);
    b.state.rebuild_preview = Some(scan_api::RebuildPreview {
        draft: editor.draft.clone(),
        displacement: Arc::from([0., 0.25, 0.5, 0.75, 1.]),
        detail_probe: None,
        detail_scores: vec![],
        detail_status: Arc::from([2, 0, 0, 0, 1]),
        vertices: 5,
        triangles: 4,
        open_edges: 0,
        overfull_edges: 0,
        old_open_edges: 0,
        old_overfull_edges: 0,
    });
    paint::put(&ctx, editor);
    frame(&ctx, &mut view, &b, vec![]);
    let overlay = &view.region.as_ref().unwrap().overlay;
    assert_eq!(overlay.colors_rgba[0], theme::STATUS_RED.to_array());
    assert_eq!(overlay.colors_rgba[4], [255, 255, 0, 255]);
    let rev = overlay.revision;
    frame(&ctx, &mut view, &b, vec![]);
    assert_eq!(view.region.as_ref().unwrap().overlay.revision, rev);
    b.state.rebuild_preview.as_mut().unwrap().detail_status = Arc::from([1, 0, 0, 0, 7]);
    frame(&ctx, &mut view, &b, vec![]);
    let overlay = &view.region.as_ref().unwrap().overlay;
    assert_eq!(overlay.colors_rgba[0], [0, 0, 255, 255]);
    assert_eq!(overlay.colors_rgba[4], theme::STATUS_RED.to_array());
    assert_ne!(overlay.revision, rev);
    assert!(b.mesh.colors_rgba.is_empty());
}

#[test]
fn grazing_surface_recasts_between_distant_anchors() {
    let mut drag = Drag {
        stroke: PaintStroke {
            radius_mm: 1.,
            ..Default::default()
        },
        last: pos2(0., 0.),
        trail: vec![],
    };
    drag.sweep(pos2(20., 0.), &|p| {
        Some((([p.x, 0., p.x * 4.], [0., 0., 1.]), 1.))
    });
    assert!(
        drag.stroke
            .samples
            .windows(2)
            .all(|s| (s[1].0[2] - s[0].0[2]).abs() <= 1.)
    );
}
#[test]
fn coalesced_pointer_motion_after_release_does_not_paint() {
    let b = scene();
    let ctx = egui::Context::default();
    let mut view = ViewportWidget::new(None);
    view.main_pane.camera.target = [0.; 3];
    paint::begin(&ctx, &b.state);
    frame(&ctx, &mut view, &b, vec![]);
    frame(&ctx, &mut view, &b, click(true));
    let mut release = click(false);
    release.push(Event::PointerMoved(pos2(420., 300.)));
    frame(&ctx, &mut view, &b, release);
    let e = paint::get(&ctx).unwrap();
    assert_eq!(e.draft.paint.regions[0].strokes[0].samples.len(), 1);
}
