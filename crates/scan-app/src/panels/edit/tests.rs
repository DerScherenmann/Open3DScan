use super::*;
use crate::app::ribbon::catalog::Tool;
use serde_json::json;

#[test]
fn roi_object_tools_never_silently_run_on_full_cloud() {
    let panel = EditPanel::default();
    let snap = scan_api::AppStateSnapshot { active_cloud_revision: Some(5), ..Default::default() };
    for tool in [Tool::SmoothFusion, Tool::Generate, Tool::Reconstruct, Tool::Features, Tool::Precision,
        Tool::Coordinates, Tool::Transform, Tool::Base, Tool::Multi, Tool::Register, Tool::Merge,
        Tool::Cylinder, Tool::FitCylinder, Tool::Plane, Tool::Sphere, Tool::Cone,
        Tool::Section, Tool::Datum, Tool::Heatmap, Tool::Deviation] {
        assert!(panel.scope_block_reason(&snap, tool, 0, true).is_none());
        assert!(panel.scope_block_reason(&snap, tool, 9, true).unwrap().contains("Teilwolke"));
        assert!(panel.scope_block_reason(&snap, tool, 9, false).unwrap().contains("subcloud"));
    }
    for tool in [Tool::Outliers, Tool::Quality, Tool::Islands, Tool::Floor, Tool::Selection, Tool::DeletePoints] {
        assert!(panel.scope_block_reason(&snap, tool, 9, false).is_none());
    }
}

#[test]
fn roi_selection_requires_revision_and_dispatches_one_bound_command() {
    with_cloud(|ctx| {
        ctx.selected_points = 3;
        let mut panel = EditPanel::default();
        for tool in [Tool::Outliers, Tool::Islands, Tool::Quality] {
            assert!(!panel.select_matches(tool, ctx.snap, ctx.selected_points, ctx.commands));
            assert!(ctx.commands.is_empty());
        }
        for tool in [Tool::Outliers, Tool::Islands, Tool::Quality, Tool::Floor, Tool::Balance] {
            assert!(!panel.apply_operation(ctx, tool));
            assert!(ctx.commands.is_empty());
        }
        let mut snap = ctx.snap.clone();
        snap.active_cloud_revision = Some(42);
        snap.timelines.push(scan_api::ScanTimeline {
            node: SceneNodeId(5), cursor: 1, frames: 1, voxel_mm: 0.5,
            noise: scan_api::NoiseFilter::Classic, steps: std::sync::Arc::new(vec![]),
        });
        let ctx = &mut PanelCtx { snap: &snap, commands: ctx.commands,
            fit_node: ctx.fit_node, selected_points: 3, interaction: ctx.interaction };
        for tool in [Tool::Outliers, Tool::Islands, Tool::Quality] {
            assert!(panel.select_matches(tool, ctx.snap, ctx.selected_points, ctx.commands));
            assert!(matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::OnSelection {
                target: SceneNodeId(5), epoch: 0, revision: 42, command,
            })] if matches!(command.as_ref(), EditCmd::PreviewCleanup { target: SceneNodeId(5), .. })));
            ctx.commands.clear();
        }
        for tool in [Tool::Outliers, Tool::Islands, Tool::Quality, Tool::Floor] {
            assert!(panel.apply_operation(ctx, tool));
            assert!(matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::OnSelection {
                target: SceneNodeId(5), epoch: 0, revision: 42, ..
            })]));
            ctx.commands.clear();
        }
        assert!(!panel.apply_operation(ctx, Tool::Balance));
        assert!(ctx.commands.is_empty());
        assert!(panel.restore(Tool::Floor, &json!({"distance_mm":1.0,"manual":true,"remove_below":false})));
        ctx.interaction.floor_pick_points = [[0.,0.,0.], [1.,0.,0.], [0.,1.,0.]].map(|pos_mm|
            crate::interaction::PickedPoint { pos_mm, marker_index: None }).to_vec();
        assert!(panel.apply_operation(ctx, Tool::Floor));
        assert!(matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::OnSelection { command, .. })]
            if matches!(command.as_ref(), EditCmd::RemoveFloorPlane { .. })));
    });
}


#[test]
fn presets_are_scoped_and_invalid_values_leave_state_unchanged() {
    let mut panel = EditPanel::default();
    let before = panel.parameters(Tool::Outliers);
    assert!(panel.restore(Tool::Outliers, &json!({"std_ratio": 3.5})));
    assert_ne!(before, panel.parameters(Tool::Outliers));
    assert!(!panel.restore(Tool::Outliers, &json!({"std_ratio": 5.1})));
    assert_eq!(panel.parameters(Tool::Outliers), json!({"std_ratio": 3.5}));
    assert!(panel.restore(Tool::Outliers, &before));
    assert_eq!(before, panel.parameters(Tool::Outliers));
}
#[test]
fn floor_preset_is_atomic_and_excludes_picks() {
    let mut panel = EditPanel::default();
    let floor = json!({"distance_mm": 4.0, "remove_below": false, "manual": true});
    assert!(panel.restore(Tool::Floor, &floor));
    for invalid in [
        json!({"distance_mm": 7.0,"manual": false,"remove_below": "true"}),
        json!({"distance_mm": 30.0,"manual": false,"remove_below": true}),
        json!({"target": 1}),
    ] {
        assert!(!panel.restore(Tool::Floor, &invalid));
        assert_eq!(floor, panel.parameters(Tool::Floor));
    }
    for tool in [Tool::Selection, Tool::DeletePoints, Tool::DeleteMarkers] {
        assert_eq!(panel.parameters(tool), json!({}));
        assert!(!panel.restore(tool, &json!({"indices":[2]})));
    }
}

#[test]
fn roi_scope_is_visible_and_preview_does_not_replace_selection() {
    with_cloud(|ctx| {
        ctx.selected_points = 12;
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        for (de, prefix) in [(true, "Bereich: ausgewählte Punkte"), (false, "Scope: selected points")] {
            for tool in [Tool::Outliers, Tool::Islands, Tool::Quality, Tool::Floor] {
                let mut out = gui.run_ui(Default::default(), |ui| panel.operation_ui(ui, ctx, tool, de));
                out.textures_delta.clear();
                assert!(out.shapes.iter().any(|s| matches!(&s.shape, egui::epaint::Shape::Text(t) if t.galley.text().starts_with(prefix))));
                assert!(ctx.commands.is_empty());
            }
        }
    });
}

#[test]
fn roi_subcloud_button_is_localized_and_bound_to_revision() {
    with_cloud(|ctx| {
        let mut snap = ctx.snap.clone();
        snap.active_cloud_revision = Some(17);
        snap.project_epoch = 9;
        let ctx = &mut PanelCtx { snap: &snap, commands: ctx.commands,
            fit_node: ctx.fit_node, selected_points: 3, interaction: ctx.interaction };
        for (de, label) in [(true, "Auswahl als Teilwolke"), (false, "Extract selection as subcloud")] {
            let gui = egui::Context::default();
            let mut panel = EditPanel::default();
            let mut frame = |events, count| {
                ctx.selected_points = count;
                let mut out = gui.run_ui(egui::RawInput { events, ..Default::default() },
                    |ui| panel.operation_ui(ui, ctx, Tool::Selection, de));
                out.textures_delta.clear();
                out.shapes.iter().find_map(|s| match &s.shape {
                    egui::epaint::Shape::Text(t) if t.galley.text() == label => Some(t.pos + t.galley.size() * 0.5),
                    _ => None,
                }).expect("localized extraction button")
            };
            for count in [2, 3] {
                let pos = frame(vec![], count);
                for pressed in [true, false] {
                    frame(vec![egui::Event::PointerMoved(pos), egui::Event::PointerButton {
                        pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
                    }], count);
                }
            }
            assert!(matches!(ctx.commands.as_slice(), [UiCommand::Project(scan_api::ProjectCmd::ExtractSelection {
                node: SceneNodeId(5), epoch: 9, revision: 17,
            })]));
            ctx.commands.clear();
        }
    });
}

fn with_cloud(f: impl FnOnce(&mut PanelCtx<'_>)) {
    let mut snap = scan_api::AppStateSnapshot::default();
    let id = scan_api::SceneNodeId(5);
    snap.scene.push(scan_api::SceneNode {
        id,
        name: "Cloud".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: 100,
        triangle_count: 0,
        bounds_mm: Default::default(),
        transform: Default::default(),
    });
    snap.active_node = Some(id);
    f(&mut PanelCtx {
        snap: &snap,
        commands: &mut Vec::new(),
        fit_node: &mut None,
        selected_points: 0,
        interaction: &mut Default::default(),
    });
}

#[test]
fn selection_survives_close_until_confirmed_deletion() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        assert!(!panel.apply_operation(ctx, Tool::DeletePoints));
        assert!(!panel.apply_operation(ctx, Tool::DeleteMarkers));
        ctx.interaction.single_pick_mode = SinglePickMode::SelectMarkers;
        ctx.interaction.selected_markers.push(2);
        panel.cancel_operation(Tool::Selection, ctx);
        assert_eq!(ctx.interaction.single_pick_mode, SinglePickMode::None);
        assert!(ctx.commands.is_empty());
        assert!(panel.apply_operation(ctx, Tool::DeleteMarkers));
        assert!(
            matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::DeleteMarkers { target: scan_api::SceneNodeId(5),indices })] if indices==&[2])
        );
        assert!(ctx.interaction.selected_markers.is_empty());
    });
}

#[test]
fn rendering_is_non_destructive_and_apply_uses_only_current_filter() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let egui = egui::Context::default();
        for de in [true, false] {
            for tool in [
                Tool::Outliers,
                Tool::Quality,
                Tool::Islands,
                Tool::Selection,
                Tool::DeleteMarkers,
                Tool::DeletePoints,
                Tool::Floor,
            ] {
                let mut output = egui.run_ui(Default::default(), |ui| {
                    panel.operation_ui(ui, ctx, tool, de)
                });
                output.textures_delta.clear();
                if tool == Tool::Outliers {
                    let warning = if de { "Endpunkte" } else { "endpoints" };
                    assert!(output.shapes.iter().any(|s| matches!(
                        &s.shape, egui::epaint::Shape::Text(t) if t.galley.text().contains(warning)
                    )));
                    let label = if de {
                        "Ausreißergrenze"
                    } else {
                        "Outlier threshold"
                    };
                    assert!(output.shapes.iter().any(|s| matches!(&s.shape,egui::epaint::Shape::Text(t) if t.galley.text()==label)));
                }
                panel.cancel_operation(tool, ctx);
                if matches!(tool, Tool::Quality | Tool::Islands | Tool::Outliers) {
                    assert!(matches!(
                        ctx.commands.as_slice(),
                        [UiCommand::Edit(EditCmd::ClearSelection { .. })]
                    ));
                    ctx.commands.clear();
                }
            }
        }
        assert!(ctx.commands.is_empty());
        assert!(panel.restore(Tool::Islands, &json!({"min_ratio":0.25})));
        assert!(panel.restore(Tool::Quality, &json!({"min_quality":0.5})));
        assert!(panel.apply_operation(ctx, Tool::Islands));
        assert!(panel.apply_operation(ctx, Tool::Quality));
        assert!(matches!(
            ctx.commands.as_slice(),
            [
                UiCommand::Edit(EditCmd::RemoveIsolatedComponents {
                    min_ratio: 0.25,
                    ..
                }),
                UiCommand::Edit(EditCmd::RemoveLowQualityPoints {
                    min_quality: 0.5,
                    ..
                })
            ]
        ));
    });
}

#[test]
fn floor_manual_keeps_world_up_independent_of_pick_order_and_can_flip() {
    with_cloud(|ctx| {
        let mut snap = ctx.snap.clone();
        snap.scene[0].transform = [[1.,0.,0.,0.],[0.,0.,-1.,0.],[0.,1.,0.,0.],[4.,5.,50.,1.]];
        let ctx = &mut PanelCtx { snap: &snap, commands: ctx.commands,
            fit_node: ctx.fit_node, selected_points: 0, interaction: ctx.interaction };
        let mut panel = EditPanel::default();
        assert!(panel.restore(Tool::Floor, &json!({"distance_mm":1.0,"manual":true,"remove_below":true})));
        for reverse in [false, true] {
            for flip in [false, true] {
                let mut pts = [[0., -3., 0.], [0., -3., 1.], [1., -3., 0.]];
                if reverse { pts.reverse(); }
                ctx.interaction.floor_pick_points = pts.map(|pos_mm| crate::interaction::PickedPoint {
                    pos_mm, marker_index: None,
                }).to_vec();
                ctx.interaction.floor_flip_normal = flip;
                assert!(panel.apply_operation(ctx, Tool::Floor));
                let Some(UiCommand::Edit(EditCmd::RemoveFloorPlane {plane_normal, plane_d, remove_below: true, ..})) = ctx.commands.pop() else { panic!() };
                let sign = if flip { 1. } else { -1. };
                assert_eq!(plane_normal, [0., sign, 0.]);
                assert_eq!(plane_d, 3. * sign);
            }
        }
    });
}

#[test]
fn floor_settings_show_world_axes_and_cut_mode() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        for manual in [false, true] {
            assert!(panel.restore(Tool::Floor, &json!({"distance_mm":1.0,"manual":manual,"remove_below":true})));
            for de in [false, true] {
                let mut out = gui.run_ui(egui::RawInput::default(), |ui| panel.operation_ui(ui, ctx, Tool::Floor, de));
                out.textures_delta.clear();
                let labels: String = out.shapes.iter().filter_map(|s| match &s.shape {
                    egui::epaint::Shape::Text(t) => Some(t.galley.text()), _ => None,
                }).collect();
                assert!(labels.contains("+Z"), "{labels}");
                if !manual { assert!(labels.contains("XY") && labels.contains("15°")); }
            }
        }
        assert!(ctx.commands.is_empty());
    });
}

#[test]
fn manual_floor_never_falls_back_to_auto() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        assert!(panel.restore(
            Tool::Floor,
            &json!({"distance_mm":1.0,"manual":true,"remove_below":false})
        ));
        assert!(!panel.apply_operation(ctx, Tool::Floor));
        ctx.interaction.floor_pick_points = [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]]
            .map(|pos_mm| crate::interaction::PickedPoint {
                pos_mm,
                marker_index: None,
            })
            .to_vec();
        assert!(!panel.apply_operation(ctx, Tool::Floor));
        assert!(ctx.commands.is_empty());
        ctx.interaction.floor_pick_points[2].pos_mm = [0., 1., 0.];
        assert!(panel.apply_operation(ctx, Tool::Floor));
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::RemoveFloorPlane {
                distance_mm: 1.0,
                remove_below: false,
                ..
            })]
        ));
        assert!(ctx.interaction.floor_pick_points.is_empty());
    });
}
#[test]
fn changing_filter_waits_for_previous_mask_to_clear() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        let show = |panel: &mut EditPanel, ctx: &mut PanelCtx<'_>, tool| {
            let mut out = gui.run_ui(Default::default(), |ui| {
                panel.operation_ui(ui, ctx, tool, false)
            });
            out.textures_delta.clear();
        };
        show(&mut panel, ctx, Tool::Outliers);
        ctx.commands.clear();
        panel.cancel_operation(Tool::Outliers, ctx);
        show(&mut panel, ctx, Tool::Quality);
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::ClearSelection { .. })]
        ));
        ctx.commands.clear();
        show(&mut panel, ctx, Tool::Quality);
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::PreviewCleanup {
                min_quality: Some(_),
                ..
            })]
        ));
    });
}

#[test]
fn confirmed_filter_sends_one_edit_without_clearing_first() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        for tool in [Tool::Outliers, Tool::Quality, Tool::Islands] {
            let mut out = gui.run_ui(Default::default(), |ui| {
                panel.operation_ui(ui, ctx, tool, false)
            });
            out.textures_delta.clear();
            assert!(matches!(
                ctx.commands.as_slice(),
                [UiCommand::Edit(EditCmd::PreviewCleanup { .. })]
            ));
            ctx.commands.clear();
            assert!(panel.apply_operation(ctx, tool));
            panel.cancel_operation(tool, ctx);
            assert!(matches!(
                ctx.commands.as_slice(),
                [UiCommand::Edit(
                    EditCmd::RemoveOutliers { .. }
                        | EditCmd::RemoveLowQualityPoints { .. }
                        | EditCmd::RemoveIsolatedComponents { .. }
                )]
            ));
            ctx.commands.clear();
        }
    });
}

#[test]
fn cleanup_preview_is_transient_and_scoped_to_its_target() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        let mut frame = |events, ctx: &mut PanelCtx<'_>| {
            let mut out = gui.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| panel.operation_ui(ui, ctx, Tool::Quality, false),
            );
            out.textures_delta.clear();
            out.shapes
                .iter()
                .find_map(|s| match &s.shape {
                    egui::epaint::Shape::Text(t) if t.galley.text() == "Live preview" => {
                        Some(t.pos + t.galley.size() * 0.5)
                    }
                    _ => None,
                })
                .unwrap()
        };
        let pos = frame(vec![], ctx);
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::PreviewCleanup {
                target: scan_api::SceneNodeId(5),
                std_ratio: None,
                min_island_ratio: None,
                min_quality: Some(0.2)
            })]
        ));
        ctx.commands.clear(); // The first frame has been dispatched.
        for pressed in [true, false] {
            frame(
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed,
                        modifiers: Default::default(),
                    },
                ],
                ctx,
            );
        }
        panel.cancel_operation(Tool::Quality, ctx);
        panel.cancel_operation(Tool::Quality, ctx);
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Edit(EditCmd::ClearSelection {
                target: scan_api::SceneNodeId(5)
            })]
        ));
    });
}

#[test]
fn roi_preview_apply_sends_one_global_filter_not_clear_or_selection_wrapper() {
    with_cloud(|ctx| {
        let mut panel = EditPanel::default();
        let gui = egui::Context::default();
        // Opening without a manual selection starts the preview automatically.
        let mut out = gui.run_ui(Default::default(), |ui| panel.operation_ui(ui, ctx, Tool::Quality, false));
        out.textures_delta.clear();
        assert!(out.shapes.iter().any(|s| matches!(&s.shape,
            egui::epaint::Shape::Text(t) if t.galley.text() == "Live preview")));
        assert!(matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::PreviewCleanup { .. })]));
        ctx.commands.clear();
        // A threshold edit can queue a new preview during the same frame as Apply.
        ctx.commands.push(UiCommand::Edit(EditCmd::PreviewCleanup {
            target: SceneNodeId(5), std_ratio: None, min_island_ratio: None, min_quality: Some(0.2),
        }));
        ctx.selected_points = 5; // highlights from the completed preview, not a user ROI
        assert!(panel.apply_operation(ctx, Tool::Quality));
        panel.cancel_operation(Tool::Quality, ctx);
        assert!(matches!(ctx.commands.as_slice(), [UiCommand::Edit(EditCmd::RemoveLowQualityPoints { .. })]));
    });
}

#[test]
fn out_of_range_inputs_are_not_rounded_into_range() {
    let mut panel = EditPanel::default();
    assert!(!panel.restore(Tool::Outliers, &json!({"std_ratio":5.00000001})));
    for (tool, v) in [
        (Tool::Quality, json!({"min_quality":0.95})),
        (Tool::Islands, json!({"min_ratio":0.01})),
        (
            Tool::Floor,
            json!({"distance_mm":0.2,"manual":false,"remove_below":false}),
        ),
    ] {
        assert!(panel.restore(tool, &v));
        assert!(panel.restore(tool, &panel.parameters(tool)));
    }
}
