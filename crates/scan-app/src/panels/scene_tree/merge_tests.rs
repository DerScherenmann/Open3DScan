use super::*;

fn merged() -> AppStateSnapshot {
    let mut s = cut_tests::cut_fixture();
    s.cuts.clear();
    s.scene[2].kind = SceneNodeKind::PointCloud;
    s.scene[2].triangle_count = 0;
    s.scene[2].name = "Result".into();
    for id in [2, 3] {
        s.cloud_sources.push(CloudSourceInfo {
            node: SceneNodeId(id),
            revision: id,
            ..s.cloud_sources[0]
        });
    }
    s.merges.push(MergeRecipe {
        target: SceneNodeId(3),
        revision: 3,
        sources: vec![SceneNodeId(2), SceneNodeId(1)],
        voxel_mm: 0.32,
        stale: true,
        edited: false,
    });
    s
}

#[test]
fn merge_tree_rebuilds_saved_target_in_recipe_order() {
    let mut s = merged();
    let mut h = Harness::default();
    h.click(&s, "Merge");
    assert!(h.tree.cut_open());
    s.active_node = Some(SceneNodeId(1));
    let labels = h.frame(&s, vec![]);
    for text in ["1. Cloud B", "2. Scan A", "Outdated"] {
        assert!(labels.iter().any(|(l, _)| l.contains(text)), "{labels:?}");
    }
    h.click(&s, "Update cloud");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::RebuildMerge {project_epoch:17,recipe,sources, voxel_mm:0.32, variant:false})] if recipe==&s.merges[0] && sources==&[(SceneNodeId(2),2),(SceneNodeId(1),42)])
    );
    assert!(!h.tree.cut_open());
}
#[test]
fn merge_tree_edited_target_allows_only_explicit_variant() {
    let mut s = merged();
    s.merges[0].edited = true;
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.click(&s, "Zusammenführung");
    h.click(&s, "Wolke aktualisieren");
    assert!(h.commands.is_empty());
    h.click(&s, "Abbrechen");
    assert!(!h.tree.cut_open());
    assert!(h.commands.is_empty());
    h.click(&s, "Zusammenführung");
    h.click(&s, "Als Variante");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::RebuildMerge{variant:true,recipe,..})] if recipe==&s.merges[0])
    );
}

#[test]
fn merge_tree_rechecks_sources_and_guards_until_dispatch() {
    let mut s = merged();
    let mut h = Harness::default();
    h.tree.set_cut_context(false, false);
    assert!(!h.frame(&s, vec![]).iter().any(|(l, _)| l == "Merge"));
    h.tree.set_cut_context(true, true);
    h.click(&s, "Merge");
    assert!(!h.tree.cut_open());
    h.tree.set_cut_context(true, false);
    h.click(&s, "Merge");
    for i in [0, 2] {
        s.scene[i].locked = true;
        h.click(&s, "Save variant");
        s.scene[i].locked = false;
    }
    s.recording_raw = true;
    h.click(&s, "Update cloud");
    s.recording_raw = false;
    s.active_job = Some(JobProgress {
        label: "busy".into(),
        fraction: None,
    });
    h.click(&s, "Update cloud");
    s.active_job = None;
    h.tree.set_cut_context(true, true);
    h.click(&s, "Update cloud");
    h.tree.set_cut_context(true, false);
    s.merges[0].revision += 1;
    h.click(&s, "Update cloud");
    s.merges[0].revision -= 1;
    s.cloud_sources[0].revision += 1;
    h.click(&s, "Update cloud");
    s.cloud_sources.remove(0);
    h.click(&s, "Save variant");
    s.project_epoch += 1;
    h.frame(&s, vec![]);
    assert!(!h.tree.cut_open());
    assert!(h.commands.is_empty());
}

#[test]
fn merge_tree_warns_only_for_enabled_registration_on_input() {
    let mut s = merged();
    let mut h = Harness::default();
    h.click(&s, "Merge");
    s.cuts = cut_tests::cut_fixture().cuts;
    s.cuts[0].steps[0].registration = Some(std::sync::Arc::new(RegistrationFit {
        needs_review: true,
        reference: SceneNodeId(2),
        method: AlignMethod::MarkerBased,
        rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        translation_mm: [0.; 3],
    }));
    for enabled in [true, false] {
        s.cuts[0].steps[0].enabled = enabled;
        assert_eq!(
            h.frame(&s, vec![])
                .iter()
                .any(|(l, _)| l == "Review registration"),
            enabled
        );
    }
    h.click(&s, "Cancel");
    assert!(!h.tree.cut_open());
    assert!(h.commands.is_empty());
}
#[test]
fn merge_tree_rejects_changed_target_cloud_revision() {
    let mut s = merged();
    let mut h = Harness::default();
    h.click(&s, "Merge");
    s.cloud_sources[2].revision += 1;
    h.click(&s, "Update cloud");
    assert!(h.commands.is_empty());
}

#[test]
fn merge_tree_voxel_drag_is_bounded_and_preserves_original_recipe() {
    for (delta, expected) in [(-300., 0.05), (300., scan_api::resolution::MAX_VOXEL_MM)] {
        let s = merged();
        let mut h = Harness::default();
        h.click(&s, "Merge");
        h.frame(&s, vec![]);
        let labels = h.frame(&s, vec![]);
        let pos = labels
            .iter()
            .find(|(t, _)| t.contains("0.32"))
            .unwrap_or_else(|| panic!("{labels:?}"))
            .1;
        let end = pos + egui::vec2(delta, 0.);
        let button = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        h.frame(&s, vec![egui::Event::PointerMoved(pos), button(pos, true)]);
        h.frame(&s, vec![egui::Event::PointerMoved(end)]);
        h.frame(&s, vec![button(end, false)]);
        h.click(&s, "Save variant");
        assert!(
            matches!(h.commands.as_slice(),[UiCommand::Edit(EditCmd::RebuildMerge{voxel_mm,recipe,variant:true,..})] if *voxel_mm==expected && recipe==&s.merges[0]),
            "{:?}",
            h.commands
        );
    }
}
