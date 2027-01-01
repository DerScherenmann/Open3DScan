use super::*;
use scan_api::*;

pub(crate) fn fixture() -> AppStateSnapshot {
    let mut snap = AppStateSnapshot::default();
    snap.project_epoch = 17;
    for (id, name) in [(1, "Scan A"), (2, "Cloud B"), (3, "Mesh C")] {
        snap.scene.push(SceneNode {
            id: SceneNodeId(id),
            name: name.into(),
            kind: if id == 3 {
                SceneNodeKind::Mesh
            } else {
                SceneNodeKind::PointCloud
            },
            visible: id == 3,
            locked: false,
            vertex_count: 50,
            triangle_count: if id == 3 { 80 } else { 0 },
            bounds_mm: [[0.; 3]; 2],
            transform: [[0.; 4]; 4],
        });
    }
    snap.parametric.push(ParametricMesh {
        pending_merge: None,
        paint: Default::default(),
        direct: false,
        import_mm: None,
        target: SceneNodeId(3),
        version: 7,
        source: SceneNodeId(2),
        goals: MeshGoals::BALANCED,
        method: Default::default(),
        topology: Default::default(),
        max_perimeter_mm: 6.,
        solid: false,
        main_only: false,
        enabled: true,
        fusion: Some(FusionRequest {
            source: SceneNodeId(1),
            epoch: 17,
            cursor: 4,
            revision: 6,
            voxel: 0.25,
            band: 0.5,
            support: 2,
            filter: false,
            raster: 0.,
            optimize: false,
            robust: false,
            balance: true,
            local_normals: false,
            v2: None,
        }),
    });
    snap
}

#[derive(Default)]
struct Harness {
    eg: egui::Context,
    tree: SceneTreePanel,
    commands: Vec<UiCommand>,
    de: bool,
}
impl Harness {
    fn frame(
        &mut self,
        snap: &AppStateSnapshot,
        events: Vec<egui::Event>,
    ) -> Vec<(String, egui::Pos2)> {
        let mut out = self.eg.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960., 620.),
                )),
                events,
                ..Default::default()
            },
            |ui| {
                ui.set_width(248.);
                self.tree.ui(
                    ui,
                    &mut PanelCtx {
                        snap,
                        commands: &mut self.commands,
                        fit_node: &mut None,
                        selected_points: 0,
                        interaction: &mut Default::default(),
                    },
                    self.de,
                );
            },
        );
        out.textures_delta.clear();
        out.shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some((
                    t.galley.text().to_owned(),
                    t.visual_bounding_rect().center(),
                )),
                _ => None,
            })
            .collect()
    }
    fn menu(&mut self, s: &AppStateSnapshot, action: &str) {
        self.frame(s, vec![]);
        let labels = self.frame(s, vec![]);
        let pos = labels.iter().find(|(t, _)| t == "Mesh C").unwrap().1;
        self.pointer(s, pos, egui::PointerButton::Secondary);
        self.click(s, action);
    }
    fn click(&mut self, s: &AppStateSnapshot, text: &str) {
        self.frame(s, vec![]);
        let labels = self.frame(s, vec![]);
        let pos = labels
            .iter()
            .rfind(|(l, _)| l == text)
            .unwrap_or_else(|| panic!("missing {text}: {labels:?}"))
            .1;
        self.click_at(s, pos);
    }
    fn click_at(&mut self, s: &AppStateSnapshot, pos: egui::Pos2) {
        self.pointer(s, pos, egui::PointerButton::Primary);
    }
    fn pointer(&mut self, s: &AppStateSnapshot, pos: egui::Pos2, button: egui::PointerButton) {
        for pressed in [true, false] {
            self.frame(
                s,
                vec![
                    egui::Event::PointerMoved(pos),
                    egui::Event::PointerButton {
                        pos,
                        button,
                        pressed,
                        modifiers: Default::default(),
                    },
                ],
            );
        }
    }
}

#[path = "cut_tests.rs"]
pub(crate) mod cut_tests;
#[path = "merge_tests.rs"]
mod merge_tests;

#[test]
fn rebuild_tree_edits_nested_fusion_without_retargeting_or_unhiding() {
    let mut s = fixture();
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    s.active_node = Some(SceneNodeId(1));
    h.click(&s, "Robust weighting");
    h.click(&s, "Local normals (test)");
    assert!(h.commands.is_empty());
    h.click(&s, "Preview");
    let [
        UiCommand::Mesh(MeshCmd::Rebuild {
            project_epoch: 17,
            expected,
            draft,
            action: RebuildAction::Preview,
        }),
    ] = h.commands.as_slice()
    else {
        panic!("{:?}", h.commands)
    };
    assert_eq!(**expected, s.parametric[0]);
    let mut wanted = s.parametric[0].clone();
    wanted.fusion.as_mut().unwrap().robust = true;
    wanted.fusion.as_mut().unwrap().local_normals = true;
    assert_eq!(**draft, wanted);
    h.click(&s, "Cancel");
    assert!(matches!(
        h.commands.last(),
        Some(UiCommand::Mesh(MeshCmd::Rebuild {
            action: RebuildAction::Discard,
            ..
        }))
    ));
}
#[test]
fn rebuild_fusion_v2_switch_preserves_v1_normals_and_tuning() {
    let s = fixture();
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    h.click(&s, "V2");
    h.click(&s, "Isolated measurements");
    h.click(&s, "V1 (comparison)");
    h.click(&s, "Preview");
    let [UiCommand::Mesh(MeshCmd::Rebuild { draft, .. })] = h.commands.as_slice() else {
        panic!()
    };
    assert_eq!(draft.fusion, s.parametric[0].fusion);
}

#[test]
fn rebuild_fusion_ultra_defaults_once_and_preserves_saved_edits() {
    let mut s = fixture();
    let f = s.parametric[0].fusion.as_mut().unwrap();
    f.voxel = 0.02;
    f.band = 0.04;
    f.raster = 0.5;
    f.filter = true;
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    h.click(&s, "Ultra Detail");
    assert!(h.commands.is_empty());
    h.click(&s, "Preview");
    let [UiCommand::Mesh(MeshCmd::Rebuild { draft, .. })] = h.commands.as_slice() else {
        panic!()
    };
    let mut saved = draft.fusion.unwrap();
    let v = saved.v2.unwrap();
    assert!(v.ultra && !v.isolated && !v.outliers && v.valid_for(saved.voxel));
    assert_eq!((saved.voxel, saved.band, saved.support, saved.raster), (0.02, 0.06, 1, 0.));
    assert!(!saved.filter && !saved.balance);
    saved.v2.as_mut().unwrap().radius_mm = 0.12;
    assert!(v.supported);
    saved.support = 3;
    saved.band = 0.1;
    saved.raster = 0.3;
    saved.filter = true;
    s.parametric[0].fusion = Some(saved);
    let mut h = Harness { de: true, ..Default::default() };
    h.menu(&s, "Fusion bearbeiten");
    h.click(&s, "Lokale Ausreißer");
    h.click(&s, "Vorschau");
    let [UiCommand::Mesh(MeshCmd::Rebuild { draft, .. })] = h.commands.as_slice() else {
        panic!()
    };
    saved.v2.as_mut().unwrap().outliers = true;
    assert_eq!(draft.fusion, Some(saved));
}

#[test]
fn rebuild_fusion_ultra_rejects_single_frame_branch_even_with_high_cursor() {
    let mut s = fixture();
    let f = s.parametric[0].fusion.as_mut().unwrap();
    f.v2 = Some(FusionV2 { ultra: true, ..Default::default() });
    s.timelines.push(ScanTimeline {
        node: f.source, cursor: 3, frames: 4, voxel_mm: 0.25, noise: NoiseFilter::Classic,
        steps: std::sync::Arc::new([0, 1, 2, 0].into_iter().map(|parent| ScanStep {
            parent, timestamp_us: 0, sample: vec![], laser: None,
        }).collect()),
    });
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    h.click(&s, "Preview");
    assert!(h.commands.is_empty());
    h.click(&s, "V1 (comparison)");
    h.click(&s, "Preview");
    assert_eq!(h.commands.len(), 1);
}

#[test]
fn rebuild_fusion_v2_small_grid_requires_explicit_radius_edit() {
    let mut s = fixture();
    let f = s.parametric[0].fusion.as_mut().unwrap();
    f.voxel = 0.04;
    f.band = 0.08;
    let mut h = Harness { de: true, ..Default::default() };
    h.menu(&s, "Fusion bearbeiten");
    h.click(&s, "V2");
    let labels = h.frame(&s, vec![]);
    assert!(labels.iter().any(|(l, _)| l.contains("0.32 mm")), "{labels:?}");
    h.click(&s, "Vorschau");
    assert!(h.commands.is_empty());
    h.click(&s, "V1 (Vergleich)");
    h.click(&s, "Vorschau");
    assert_eq!(h.commands.len(), 1);
}

#[test]
fn rebuild_fusion_v2_saved_recipe_exposes_both_filters_without_reset() {
    let mut s = fixture();
    let f = s.parametric[0].fusion.as_mut().unwrap();
    f.v2 = Some(FusionV2 { ultra: false, supported: false, radius_mm: 0.6, isolated: false, outliers: true });
    f.local_normals = true;
    f.filter = true;
    f.raster = 0.7;
    let mut wanted = *f;
    wanted.v2.as_mut().unwrap().supported = true;
    wanted.v2.as_mut().unwrap().isolated = true;
    wanted.v2.as_mut().unwrap().outliers = false;
    let mut h = Harness { de: true, ..Default::default() };
    h.menu(&s, "Fusion bearbeiten");
    h.click(&s, "Nach Messstützung gewichten");
    h.click(&s, "Isolierte Messungen");
    h.click(&s, "Lokale Ausreißer");
    h.click(&s, "Vorschau");
    let [UiCommand::Mesh(MeshCmd::Rebuild { draft, .. })] = h.commands.as_slice() else {
        panic!()
    };
    assert_eq!(draft.fusion, Some(wanted));
}

#[test]
fn rebuild_fusion_v2_out_of_range_draft_is_not_silently_clamped() {
    let mut s = fixture();
    s.parametric[0].fusion.as_mut().unwrap().v2 = Some(FusionV2 {
        radius_mm: 1.1,
        ..Default::default()
    });
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    h.click(&s, "Preview");
    assert!(h.commands.is_empty());
}

#[test]
fn rebuild_fusion_local_normals_w3g_is_explicit_and_frame_only() {
    let mut s = fixture();
    let f = s.parametric[0].fusion.as_mut().unwrap();
    f.voxel = 0.4;
    f.band = 1.2;
    f.raster = 0.8;
    f.optimize = true;
    f.robust = true;
    f.filter = true;
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.menu(&s, "Fusion bearbeiten");
    h.click(&s, "W3g-Profil");
    assert!(h.commands.is_empty());
    h.click(&s, "Vorschau");
    let [UiCommand::Mesh(MeshCmd::Rebuild { draft, .. })] = h.commands.as_slice() else {
        panic!()
    };
    let f = draft.fusion.unwrap();
    assert_eq!((f.voxel, f.band, f.support, f.raster), (0.25, 0.5, 1, 0.));
    assert!(f.local_normals && !f.filter && !f.optimize && !f.robust && !f.balance);
    s.parametric[0].fusion.as_mut().unwrap().cursor = 0;
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.menu(&s, "Fusion bearbeiten");
    assert!(
        !h.frame(&s, vec![])
            .iter()
            .any(|(l, _)| matches!(l.as_str(), "Lokale Normalen (Test)" | "W3g-Profil"))
    );
}

#[test]
fn pending_merge_painted_only_offers_clean_variant() {
    let mut s = fixture();
    s.parametric[0].fusion = None;
    s.parametric[0].pending_merge = Some(5);
    s.parametric[0].paint.regions.push(PaintRegion {
        name: "Logo".into(),
        ..Default::default()
    });
    let mut h = Harness::default();
    h.menu(&s, "Edit mesh");
    h.click(&s, "Preview");
    let mut clean = s.parametric[0].clone();
    clean.paint = Default::default();
    assert!(
        matches!(h.commands.pop(),Some(UiCommand::Mesh(MeshCmd::Rebuild{draft,..})) if *draft==clean)
    );
    s.rebuild_preview = Some(RebuildPreview {
        draft: clean,
        detail_probe: None,
        detail_scores: vec![],
        detail_status: Default::default(),
        displacement: Default::default(),
        vertices: 100,
        triangles: 150,
        open_edges: 8,
        overfull_edges: 4,
        old_open_edges: 12,
        old_overfull_edges: 6,
    });
    h.click(&s, "Replace mesh");
    assert!(h.commands.is_empty());
    h.click(&s, "Save variant");
    assert!(matches!(
        h.commands.pop(),
        Some(UiCommand::Mesh(MeshCmd::Rebuild {
            action: RebuildAction::Variant,
            ..
        }))
    ));
}

#[test]
fn pending_merge_requires_preview_in_tree() {
    let mut s = fixture();
    s.parametric[0].fusion = None;
    s.parametric[0].pending_merge = Some(5);
    s.merges.push(MergeRecipe {
        target: SceneNodeId(2),
        revision: 5,
        sources: vec![SceneNodeId(1), SceneNodeId(0)],
        voxel_mm: 0.5,
        edited: false,
        stale: false,
    });
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    assert!(
        h.frame(&s, vec![])
            .iter()
            .any(|(l, _)| l.contains("Zusammenführung geändert"))
    );
    h.menu(&s, "Netz bearbeiten");
    h.click(&s, "Netz ersetzen");
    assert!(h.commands.is_empty());
    h.click(&s, "Vorschau");
    assert!(matches!(
        h.commands.as_slice(),
        [UiCommand::Mesh(MeshCmd::Rebuild {
            action: RebuildAction::Preview,
            ..
        })]
    ));
}

#[test]
fn rebuild_replace_and_variant_preserve_cloud_binding_without_preview() {
    for (de, button, wanted) in [
        (true, "Netz ersetzen", RebuildAction::Apply),
        (false, "Save variant", RebuildAction::Variant),
    ] {
        let mut s = fixture();
        s.parametric[0].fusion = None;
        let mut h = Harness {
            de,
            ..Default::default()
        };
        assert!(
            !h.frame(&s, vec![])
                .iter()
                .any(|(t, _)| t.contains("Fusion"))
        );
        h.menu(&s, if de { "Netz bearbeiten" } else { "Edit mesh" });
        h.click(
            &s,
            if de {
                "Nur Hauptfläche"
            } else {
                "Main surface only"
            },
        );
        h.click(&s, button);
        let [
            UiCommand::Mesh(MeshCmd::Rebuild {
                project_epoch: 17,
                expected,
                draft,
                action,
            }),
        ] = h.commands.as_slice()
        else {
            panic!("{:?}", h.commands)
        };
        assert_eq!(*action, wanted);
        assert_eq!(**expected, s.parametric[0]);
        let mut edited = s.parametric[0].clone();
        edited.main_only = true;
        assert_eq!(**draft, edited);
        assert!(h.tree.editor.is_none());
    }
}

#[test]
fn rebuild_blocks_invalid_sources_capture_and_reused_ids() {
    let mut s = fixture();
    let mut h = Harness::default();
    s.parametric[0].enabled = false;
    h.menu(&s, "Edit fusion");
    assert!(h.tree.editor.is_none());
    s.parametric[0].enabled = true;
    s.scene[1].locked = true;
    h.menu(&s, "Edit mesh");
    assert!(h.tree.editor.is_none());
    s.scene[1].locked = false;
    h.menu(&s, "Edit mesh");
    assert!(h.tree.editor.is_some());
    s.recording_raw = true;
    h.click(&s, "Replace mesh");
    s.recording_raw = false;
    s.parametric[0].version += 1;
    h.click(&s, "Save variant");
    s.project_epoch += 1;
    h.frame(&s, vec![]);
    assert!(h.commands.is_empty() && h.tree.editor.is_none());
}

#[test]
fn rebuild_detail_rejects_pose_optimization_on_saved_region() {
    let mut s = fixture();
    s.parametric[0].paint.regions.push(PaintRegion {
        name: "Marking".into(),
        protect: true,
        detail_mm: Some(0.3),
        strokes: vec![],
    });
    let mut h = Harness::default();
    h.menu(&s, "Edit fusion");
    h.click(&s, "Optimize poses");
    h.click(&s, "Preview");
    assert!(h.commands.is_empty());
    h.click(&s, "Optimize poses");
    h.click(&s, "Preview");
    assert_eq!(h.commands.len(), 1);
}

#[test]
fn rebuild_preview_metrics_require_exact_draft() {
    let mut s = fixture();
    let mut h = Harness::default();
    h.menu(&s, "Edit mesh");
    h.click(&s, "Preview");
    s.rebuild_preview = Some(RebuildPreview {
        detail_probe: None,
        detail_scores: vec![],
        detail_status: Default::default(),
        displacement: Default::default(),
        draft: s.parametric[0].clone(),
        vertices: 100,
        triangles: 150,
        open_edges: 8,
        overfull_edges: 4,
        old_open_edges: 12,
        old_overfull_edges: 6,
    });
    let metrics = |h: &mut Harness| {
        h.frame(&s, vec![]);
        h.frame(&s, vec![])
            .iter()
            .any(|(t, _)| t.contains("12 → 8") && t.contains("6 → 4"))
    };
    assert!(metrics(&mut h));
    h.click(&s, "Main surface only");
    assert!(!metrics(&mut h));
    h.click(&s, "Cancel");
    assert!(
        matches!(h.commands.last(),Some(UiCommand::Mesh(MeshCmd::Rebuild{draft,action:RebuildAction::Discard,..})) if **draft==s.parametric[0])
    );
}
#[test]
fn rebuild_select_then_edit_filter_preserves_fusion_and_visibility() {
    let s = fixture();
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.click(&s, "Mesh C");
    assert!(matches!(
        h.commands.as_slice(),
        [UiCommand::Scene(SceneCmd::SelectNode(Some(SceneNodeId(3))))]
    ));
    h.commands.clear();
    h.menu(&s, "Netz bearbeiten");
    h.click(&s, "Netzfilter");
    let labels = h.frame(&s, vec![]);
    let point = |key| labels.iter().find(|(t, _)| t == key).unwrap().1;
    let a = point("Kantenschärfe");
    let b = point("Flächenglättung");
    h.click_at(&s, egui::pos2(a.x + 35., (a.y + b.y) * 0.5));
    h.click(&s, "Als Variante");
    let [
        UiCommand::Mesh(MeshCmd::Rebuild {
            draft,
            expected,
            action: RebuildAction::Variant,
            ..
        }),
    ] = h.commands.as_slice()
    else {
        panic!("{:?}", h.commands)
    };
    assert_ne!(draft.goals.edge_sharpness, expected.goals.edge_sharpness);
    assert_eq!(draft.fusion, expected.fusion);
}

#[test]
fn cad_mesh_history_opens_saved_mesh_parameters() {
    let s = fixture();
    let mut h = Harness::default();
    h.click(&s, "Meshing · v7");
    assert!(h.tree.editor.is_some());
    assert!(h.commands.is_empty());
}

#[test]
fn cad_tree_keeps_scene_order_without_category_or_action_rows() {
    let mut aligned = fixture();
    aligned.scene[0].name = "I".into();
    aligned.scene[1].name = "IIIIIIIIII".into();
    let mut layout = Harness::default();
    let rows = layout.frame(&aligned, vec![]);
    let x = |name| rows.iter().find(|(t, _)| t == name).unwrap().1.x;
    assert!(
        x("IIIIIIIIII") > x("I") + 5.,
        "names should align left, not center"
    );
    let mut s = fixture();
    s.scene.swap(1, 2);
    let mut h = Harness::default();
    let labels = h.frame(&s, vec![]);
    let names: Vec<_> = labels.iter().map(|(l, _)| l.as_str()).collect();
    for key in [
        "Meshes (1)",
        "Point clouds (2)",
        "Edit mesh",
        "Edit fusion",
        "MSH",
        "PTS",
    ] {
        assert!(!names.contains(&key), "{names:?}");
    }
    let order: Vec<_> = names
        .into_iter()
        .filter(|l| matches!(*l, "Scan A" | "Mesh C" | "Cloud B"))
        .collect();
    assert_eq!(order, ["Scan A", "Mesh C", "Cloud B"]);
    h.menu(&s, "Edit filters");
    assert!(h.tree.editor.is_some());
}
