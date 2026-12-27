use super::PanelCtx;
use crate::interaction::{PickedPoint, SinglePickMode};
use scan_api::{
    AppStateSnapshot, CoordAlignAction, EditCmd, SceneNode, SceneNodeId, SceneNodeKind, UiCommand,
};

use super::AlignPanel;
use crate::app::ribbon::catalog::Tool;
use serde_json::json;

#[test]
fn coordinate_presets_are_independent_and_atomic() {
    let mut panel = AlignPanel::default();
    let base = panel.parameters(Tool::Base);
    let auto = json!({"mode":"pca", "place_on_xz":false, "center_xz":false});
    assert!(panel.restore(Tool::Coordinates, &auto));
    assert_eq!(panel.parameters(Tool::Base), base);
    for invalid in [
        json!({"mode":"pca","place_on_xz":true,"center_xz":0}),
        json!({"mode":"?","place_on_xz":true,"center_xz":true}),
    ] {
        assert!(!panel.restore(Tool::Coordinates, &invalid));
        assert_eq!(panel.parameters(Tool::Coordinates), auto);
    }
}

#[test]
fn reusable_settings_round_trip_without_targets_or_picks() {
    let mut panel = AlignPanel::default();
    for (tool, valid, bad) in [
        (
            Tool::Base,
            json!({"center_xz":false,"flip_up":true}),
            json!({"center_xz":true,"flip_up":0}),
        ),
        (
            Tool::Transform,
            json!({"rot_deg":[90.0,-180.0,0.0],"translate_mm":[1.0,0.0,250.0]}),
            json!({"rot_deg":[0,0,0],"translate_mm":[1,2,-251]}),
        ),
        (
            Tool::Multi,
            json!({"snap_to_markers":false,"refine_icp":false}),
            json!({"snap_to_markers":true,"refine_icp":null}),
        ),
        (
            Tool::Register,
            json!({"method":"markers"}),
            json!({"method":"manual"}),
        ),
        (Tool::Merge, json!({"voxel_mm":0.5}), json!({"voxel_mm":0})),
    ] {
        assert!(panel.restore(tool, &valid));
        let mut extra = valid.clone();
        extra["target"] = json!(42);
        assert!(!panel.restore(tool, &extra));
        assert!(!panel.restore(tool, &bad));
        assert_eq!(panel.parameters(tool), valid);
    }
}

fn with_target(f: impl FnOnce(&mut PanelCtx<'_>)) {
    let id = SceneNodeId(8);
    let mut snap = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
    snap.scene.push(SceneNode {
        id,
        name: "A".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: 5,
        triangle_count: 0,
        bounds_mm: [[0.; 3], [10.; 3]],
        transform: [[0.; 4]; 4],
    });
    f(&mut PanelCtx {
        snap: &snap,
        commands: &mut vec![],
        fit_node: &mut None,
        selected_points: 0,
        interaction: &mut Default::default(),
    });
}

#[test]
fn merge_requires_explicit_opt_in_for_hidden_parent() {
    with_target(|ctx| {
        let mut snap = ctx.snap.clone();
        let mut parent = snap.scene[0].clone();
        parent.id = SceneNodeId(5);
        parent.name = "Parent".into();
        parent.visible = false;
        snap.scene.insert(0, parent);
        for n in &snap.scene {
            snap.cloud_sources.push(scan_api::CloudSourceInfo {
                node: n.id,
                revision: 3,
                kind: scan_api::CloudSourceKind::Original,
                oriented_import: false,
                has_selection: false,
            });
        }
        let mut panel = AlignPanel::default();
        let egui = egui::Context::default();
        let mut frame = |events| {
            let mut out = egui.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    panel.operation_ui(
                        ui,
                        &mut PanelCtx {
                            snap: &snap,
                            commands: ctx.commands,
                            fit_node: ctx.fit_node,
                            selected_points: 0,
                            interaction: ctx.interaction,
                        },
                        Tool::Merge,
                        true,
                    );
                },
            );
            out.textures_delta.clear();
            out.shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::epaint::Shape::Text(t) => Some((
                        t.galley.text().to_owned(),
                        t.visual_bounding_rect().center(),
                    )),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        frame(vec![]);
        let mut click = |name: &str| {
            let labels = frame(vec![]);
            let pos = labels
                .iter()
                .find(|(t, _)| t.contains(name))
                .unwrap_or_else(|| panic!("missing {name}: {labels:?}"))
                .1;
            for pressed in [true, false] {
                frame(vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        pressed,
                        button: egui::PointerButton::Primary,
                        modifiers: Default::default(),
                    },
                ]);
            }
        };
        click("Alle sichtbaren");
        click("Parent · ausgeblendet");
        click("2 Scans vereinen");
        assert!(
            matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::MergeCloudInputs {sources, ..})] if sources == &[(SceneNodeId(8),3),(SceneNodeId(5),3)])
        );
    });
}

#[test]
fn roi_multi_drops_hidden_parent_from_pair_and_keeps_visible_region() {
    with_target(|ctx| {
        let mut snap = ctx.snap.clone();
        let mut parent = snap.scene[0].clone();
        parent.id = SceneNodeId(5);
        parent.visible = false;
        snap.scene.insert(0, parent);
        let ctx = &mut PanelCtx {
            snap: &snap,
            commands: ctx.commands,
            fit_node: ctx.fit_node,
            selected_points: 0,
            interaction: ctx.interaction,
        };
        let mut panel = AlignPanel::default();
        for tool in [Tool::Multi, Tool::Register, Tool::Merge] {
            ctx.interaction.split_align.left_node = Some(SceneNodeId(5));
            ctx.interaction.split_align.right_node = Some(SceneNodeId(8));
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| {
                panel.operation_ui(ui, ctx, tool, true);
            });
            output.textures_delta.clear();
            assert_eq!(ctx.interaction.split_align.left_node, None);
            assert_eq!(ctx.interaction.split_align.right_node, Some(SceneNodeId(8)));
            assert!(ctx.commands.is_empty());
        }
    });
}

#[test]
fn transform_previews_without_edits_until_applied() {
    with_target(|ctx| {
        let mut panel = AlignPanel::default();
        let t = Tool::Transform;
        assert!(!panel.apply_operation(ctx, t));
        let values = json!({"rot_deg":[90,0,0],"translate_mm":[0,0,2]});
        assert!(panel.restore(t, &values));
        let mut output = egui::Context::default().run_ui(Default::default(), |ui| {
            panel.operation_ui(ui, ctx, t, true)
        });
        output.textures_delta.clear();
        assert!(ctx.interaction.preview_transform.is_some());
        panel.cancel_operation(t, ctx);
        assert!(ctx.interaction.preview_transform.is_none());
        assert!(ctx.commands.is_empty());
        assert!(panel.restore(t, &values));
        assert!(panel.apply_operation(ctx, t));
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::AlignToCoordSystem {
                target: SceneNodeId(8),
                action: CoordAlignAction::Transform {
                    rot_deg: [90., 0., 0.],
                    translate_mm: [0., 0., 2.]
                }
            })]
        ));
        assert!(ctx.interaction.preview_transform.is_none());
    });
}

#[test]
fn base_requires_three_non_collinear_points_and_clears_picking() {
    with_target(|ctx| {
        let mut panel = AlignPanel::default();
        ctx.interaction.single_pick_mode = SinglePickMode::CoordThreePoint;
        for x in 0..3 {
            ctx.interaction.coord_pick_points.push(PickedPoint {
                pos_mm: [x as f32, 0., 0.],
                marker_index: None,
            });
            assert!(!panel.apply_operation(ctx, Tool::Base));
        }
        assert!(ctx.commands.is_empty());
        ctx.interaction.coord_pick_points[2].pos_mm = [0., 0., 1.];
        assert!(panel.apply_operation(ctx, Tool::Base));
        assert_eq!(ctx.commands.len(), 1);
        assert!(ctx.interaction.coord_pick_points.is_empty());
        assert_eq!(ctx.interaction.single_pick_mode, SinglePickMode::None);
    });
}
#[test]
fn opening_any_alignment_inspector_never_edits_geometry() {
    with_target(|ctx| {
        let mut panel = AlignPanel::default();
        let egui = egui::Context::default();
        for tool in [
            Tool::Coordinates,
            Tool::Base,
            Tool::Transform,
            Tool::Multi,
            Tool::Register,
            Tool::Merge,
        ] {
            for de in [false, true] {
                let mut out = egui.run_ui(Default::default(), |ui| {
                    panel.operation_ui(ui, ctx, tool, de)
                });
                out.textures_delta.clear();
                assert!(ctx.commands.is_empty());
                panel.cancel_operation(tool, ctx);
            }
        }
        assert!(panel.apply_operation(ctx, Tool::Coordinates));
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::AlignToCoordSystem {
                action: CoordAlignAction::AutoPca {
                    place_on_xz: true,
                    center_xz: true
                },
                ..
            })]
        ));
    });
}
