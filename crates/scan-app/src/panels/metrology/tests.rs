use super::*;
use crate::app::ribbon::catalog::Tool;
use serde_json::json;

#[test]
fn section_preset_roundtrips_and_rejects_invalid_edits_atomically() {
    let mut panel = MetrologyPanel::default();
    let valid = json!({"axis":1, "offset_mm":-10.5});
    assert!(panel.restore(Tool::Section, &valid));
    for invalid in [
        json!({"axis":0, "offset_mm":201}),
        json!({"axis":3, "offset_mm":0}),
        json!({"axis":"1", "offset_mm":0}),
        json!({"axis":1, "offset_mm":0,"target":9}),
    ] {
        assert!(!panel.restore(Tool::Section, &invalid));
        assert_eq!(panel.parameters(Tool::Section), valid);
    }
    assert!(matches!(
        panel.slice(scan_api::SceneNodeId(5)),
        UiCommand::Metrology(MetrologyCmd::SliceCrossSection {
            plane_normal: [0., 1., 0.],
            offset_mm: -10.5,
            ..
        })
    ));
}

#[test]
fn cylinder_preset_validates_optional_dimensions_before_replacing_recipe() {
    let mut panel = MetrologyPanel::default();
    let default = panel.parameters(Tool::Cylinder);
    let recipe = json!({"sigma_factor":2.5,"held_radius_mm":3.0,"window_inset_mm":[0.5,1.0]});
    assert!(panel.restore(Tool::Cylinder, &recipe));
    for (key, value) in [
        ("sigma_factor", json!(7)),
        ("held_radius_mm", json!(0)),
        ("window_inset_mm", json!([0, 51])),
        ("window_inset_mm", json!([true, 1])),
        ("window_inset_mm", json!([0])),
    ] {
        let mut bad = default.clone();
        bad[key] = value;
        assert!(!panel.restore(Tool::Cylinder, &bad));
        assert_eq!(panel.parameters(Tool::Cylinder), recipe);
    }
    assert!(panel.restore(Tool::Cylinder, &default));
    assert_eq!(panel.parameters(Tool::Cylinder), default);
}

use scan_api::{AppStateSnapshot, SceneNode, SceneNodeId, SceneNodeKind};

fn scene() -> AppStateSnapshot {
    AppStateSnapshot {
        active_node: Some(SceneNodeId(1)),
        scene: [1, 2]
            .into_iter()
            .map(|id| SceneNode {
                id: SceneNodeId(id),
                name: id.to_string(),
                kind: SceneNodeKind::Mesh,
                visible: true,
                locked: false,
                vertex_count: 10,
                triangle_count: 4,
                bounds_mm: Default::default(),
                transform: Default::default(),
            })
            .collect(),
        ..Default::default()
    }
}

fn with_ctx(f: impl FnOnce(&mut PanelCtx<'_>)) {
    f(&mut PanelCtx {
        snap: &scene(),
        commands: &mut Vec::new(),
        fit_node: &mut None,
        selected_points: 0,
        interaction: &mut Default::default(),
    });
}

#[test]
fn heatmap_needs_an_explicit_distinct_reference_in_the_current_project() {
    with_ctx(|ctx| {
        let mut panel = MetrologyPanel::default();
        for choice in [
            None,
            Some((0, SceneNodeId(1))),
            Some((0, SceneNodeId(3))),
            Some((1, SceneNodeId(2))),
        ] {
            panel.reference = choice;
            assert!(!panel.apply_operation(ctx, Tool::Heatmap));
            assert!(ctx.commands.is_empty());
        }
        panel.reference = Some((ctx.snap.project_epoch, SceneNodeId(2)));
        assert_eq!(panel.parameters(Tool::Heatmap), json!({}));
        assert!(panel.apply_operation(ctx, Tool::Heatmap));
        assert!(matches!(
            ctx.commands.as_slice(),
            [UiCommand::Metrology(MetrologyCmd::ComputeDeviationMap {
                scan: SceneNodeId(1),
                reference: SceneNodeId(2)
            })]
        ));
        panel.cancel_operation(Tool::Heatmap, ctx);
        assert!(!panel.apply_operation(ctx, Tool::Heatmap));
    });
}

#[test]
fn heatmap_rejects_empty_geometry() {
    with_ctx(|ctx| {
        let mut panel = MetrologyPanel {
            reference: Some((ctx.snap.project_epoch, SceneNodeId(2))),
            ..Default::default()
        };
        for index in [0, 1] {
            let mut snap = scene();
            snap.scene[index].vertex_count = 0;
            let mut empty = PanelCtx {
                snap: &snap,
                commands: ctx.commands,
                fit_node: ctx.fit_node,
                selected_points: 0,
                interaction: ctx.interaction,
            };
            assert!(!panel.apply_operation(&mut empty, Tool::Heatmap));
            assert!(empty.commands.is_empty());
        }
    });
}

#[test]
fn staged_wall_picks_bind_direction_and_clear_on_cancel() {
    with_ctx(|ctx| {
        let mut panel=MetrologyPanel::default();
        let pick=&mut ctx.interaction.surface;
        pick.multi=true;
        pick.axis=Some(scan_api::AxisConstraint::WorldAxis(2));
        pick.automatic=4;
        for x in [1.,1.,2.] {pick.add(ctx.snap.project_epoch,SceneNodeId(1),3,[x,0.,0.]);}
        assert!(matches!(pick.command(ctx.snap,Default::default()),Some(MetrologyCmd::FitSurface {seeds,automatic:4,constraint:Some(scan_api::AxisConstraint::WorldAxis(2)),..}) if seeds.len()==2));
        panel.cancel_operation(Tool::Cylinder,ctx);
        assert!(ctx.interaction.surface.seeds.is_empty());
        assert!(ctx.interaction.surface.axis.is_none());
    });
}
#[test]
fn apply_dispatches_only_the_selected_operation() {
    with_ctx(|ctx| {
        let mut panel = MetrologyPanel::default();
        for (tool, expected) in [
            (Tool::Plane, PrimitiveKind::Plane),
            (Tool::Sphere, PrimitiveKind::Sphere),
            (Tool::FitCylinder, PrimitiveKind::Cylinder),
            (Tool::Cone, PrimitiveKind::Cone),
        ] {
            assert!(panel.apply_operation(ctx, tool));
            assert!(
                matches!(ctx.commands.pop(),Some(UiCommand::Metrology(MetrologyCmd::FitPrimitive{target: SceneNodeId(1),kind})) if kind==expected)
            );
        }
        assert!(!panel.apply_operation(ctx, Tool::Datum));
        assert!(ctx.commands.is_empty());
        assert!(panel.apply_operation(ctx, Tool::Section));
        assert!(matches!(
            ctx.commands.as_slice(),
            [
                UiCommand::Metrology(MetrologyCmd::SliceCrossSection {
                    target: SceneNodeId(1),
                    plane_normal: [0., 0., 1.],
                    ..
                })
            ]
        ));
        ctx.commands.clear();
        for bad in [" ", "file.obj", "bad\0.step"] {
            panel.step_path = bad.into();
            assert!(!panel.apply_operation(ctx, Tool::ImportCad));
        }
        panel.step_path = "reference.STP".into();
        assert_eq!(panel.parameters(Tool::ImportCad), json!({}));
        assert!(panel.apply_operation(ctx, Tool::ImportCad));
        assert!(
            matches!(ctx.commands.as_slice(),[UiCommand::Metrology(MetrologyCmd::ImportCadStep(path))] if path==std::path::Path::new("reference.STP"))
        );
    });
}

#[test]
fn report_refit_preset_is_independent_of_the_viewport_pick() {
    let mut panel = MetrologyPanel::default();
    let original = panel.parameters(Tool::Cylinder);
    let recipe = json!({"sigma_factor":2.0,"held_radius_mm":null,"window_inset_mm":null});
    assert!(panel.restore(Tool::Reports, &recipe));
    assert_eq!(panel.parameters(Tool::Reports), recipe);
    assert_eq!(panel.parameters(Tool::Cylinder), original);
    assert!(!panel.restore(Tool::Reports, &json!({"report_index":2})));
    assert_eq!(panel.parameters(Tool::Reports), recipe);
}

#[test]
fn inspector_render_and_cancel_never_dispatch_and_pick_uses_restored_settings() {
    with_ctx(|ctx| {
        let mut panel = MetrologyPanel::default();
        let egui = egui::Context::default();
        let recipe = json!({"sigma_factor":2.0,"held_radius_mm":5.0,"window_inset_mm":[1.0,2.0]});
        assert!(panel.restore(Tool::Cylinder, &recipe));
        for de in [false, true] {
            for tool in [
                Tool::Cylinder,
                Tool::Reports,
                Tool::Plane,
                Tool::Sphere,
                Tool::FitCylinder,
                Tool::Cone,
                Tool::Datum,
                Tool::Section,
                Tool::Heatmap,
                Tool::ImportCad,
            ] {
                if tool == Tool::Cylinder {
                    ctx.interaction.single_pick_mode = SinglePickMode::MetrologyCyl;
                }
                let saved = panel.parameters(tool);
                assert!(panel.restore(tool, &saved));
                egui.run_ui(Default::default(), |ui| {
                    panel.operation_ui(ui, ctx, tool, de)
                })
                .textures_delta
                .clear();
                if tool == Tool::Cylinder {
                    let p = ctx.interaction.metrology_pick_params;
                    assert_eq!(p.sigma_factor, 2.0);
                    assert_eq!(p.held_radius_mm, Some(5.0));
                    assert_eq!(p.window_inset_mm, Some([1.0, 2.0]));
                }
                panel.cancel_operation(tool, ctx);
                assert_eq!(ctx.interaction.single_pick_mode, SinglePickMode::None);
                assert!(ctx.commands.is_empty());
            }
        }
    });
}
