use super::*;

pub(crate) fn cut_fixture() -> AppStateSnapshot {
    let mut s = fixture();
    s.parametric.clear();
    s.cloud_sources.push(CloudSourceInfo {
        node: SceneNodeId(1),
        revision: 42,
        kind: CloudSourceKind::Original,
        retained_fields: 1,
        oriented_import: false,
        has_selection: false,
    });
    let step = FloorCut {
        registration: None,
        orientation: None,
        filter: None,
        original_ids: None,
        plane_normal: [0., 0., 1.],
        plane_d: -7.5,
        distance_mm: 0.1,
        remove_below: false,
        enabled: true,
    };
    s.cuts.push(CutHistory {
        target: SceneNodeId(1),
        revision: 42,
        steps: vec![
            step.clone(),
            FloorCut {
                distance_mm: 2.5,
                ..step
            },
        ],
    });
    s
}

#[test]
fn cad_context_suppresses_exact_step_only_after_apply() {
    let s = cut_fixture();
    let mut h = Harness::default();
    h.frame(&s, vec![]);
    let p = h
        .frame(&s, vec![])
        .into_iter()
        .find(|x| x.0 == "2. Floor · 2.5 mm")
        .unwrap()
        .1;
    h.pointer(&s, p, egui::PointerButton::Secondary);
    h.click(&s, "Suppress…");
    assert!(h.commands.is_empty());
    h.click(&s, "Apply");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut { index:1,step,.. })] if !step.enabled)
    );
}

#[test]
fn cad_trim_runs_preserve_indices_across_alignment() {
    let mut s = cut_fixture();
    let mut align = s.cuts[0].steps[0].clone();
    align.orientation = Some(CoordAlignAction::CenterOrigin);
    s.cuts[0].steps.insert(1, align);
    let mut h = Harness::default();
    let labels = h.frame(&s, vec![]);
    let groups: Vec<_> = labels
        .iter()
        .enumerate()
        .filter(|(_, l)| l.0 == "Trim (1)")
        .map(|(i, _)| i)
        .collect();
    assert_eq!(groups.len(), 2, "{labels:?}");
    let pivot = labels
        .iter()
        .position(|(t, _)| t == "2. Center at origin")
        .unwrap();
    assert!(groups[0] < pivot && pivot < groups[1]);
    h.click(&s, "3. Floor · 2.5 mm");
    h.click(&s, "Enabled");
    h.click(&s, "Apply");
    assert!(matches!(
        h.commands.as_slice(),
        [UiCommand::Edit(EditCmd::ReviseCut { index: 2, .. })]
    ));
}

#[test]
fn registration_history_dialog_preserves_fit() {
    let mut s = cut_fixture();
    let step = &mut s.cuts[0].steps[0];
    step.orientation = Some(CoordAlignAction::Transform {
        rot_deg: [0.; 3],
        translate_mm: [0.; 3],
    });
    step.registration = Some(std::sync::Arc::new(scan_api::RegistrationFit {
        needs_review: false,
        reference: SceneNodeId(8),
        method: scan_api::AlignMethod::AutoFeature,
        rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        translation_mm: [3., 0., 0.],
    }));
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.click(&s, "1. Registrierung → #8");
    let labels = h.frame(&s, vec![]);
    assert!(labels.iter().any(|(l, _)| l.contains("Auto ICP")));
    h.click(&s, "Aktiv");
    h.click(&s, "Anwenden");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut {step,..})]
        if !step.enabled && step.registration == s.cuts[0].steps[0].registration)
    );
}

#[test]
fn registration_dependency_shows_review_in_tree_and_dialog() {
    let mut s = cut_fixture();
    let step = &mut s.cuts[0].steps[0];
    step.orientation = Some(CoordAlignAction::Transform {
        rot_deg: [0.; 3],
        translate_mm: [0.; 3],
    });
    step.registration = Some(std::sync::Arc::new(scan_api::RegistrationFit {
        needs_review: true,
        reference: SceneNodeId(8),
        method: scan_api::AlignMethod::MarkerBased,
        rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        translation_mm: [0.; 3],
    }));
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    h.click(&s, "1. Registrierung → #8 · Prüfen");
    assert!(
        h.frame(&s, vec![])
            .iter()
            .any(|(l, _)| l.contains("Eingabe geändert"))
    );
    assert!(h.commands.is_empty());
    h.click(&s, "Lage geprüft");
    h.click(&s, "Anwenden");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut {step,..})]
        if !step.registration.as_ref().unwrap().needs_review)
    );
}

#[test]
fn cut_tree_mixed_history_keeps_order_and_orientation_identity() {
    use CoordAlignAction::*;
    for (action, en, de) in [
        (PlaceOnXyPlane, "Place on X-Y plane", "Auf X-Y-Ebene setzen"),
        (CenterOnZAxis, "Center on Z axis", "Auf Z-Achse zentrieren"),
        (PlaceOnXzPlane, "Place on X-Z plane", "Auf X-Z-Ebene setzen"),
        (CenterOnYAxis, "Center on Y axis", "Auf Y-Achse zentrieren"),
        (CenterOrigin, "Center at origin", "Im Ursprung zentrieren"),
    ] {
        let mut s = cut_fixture();
        s.cuts[0].steps[0].orientation = Some(action);
        for (german, heading, row, floor, enabled, apply) in [
            (
                false,
                "Edits (2)",
                en,
                "2. Floor · 2.5 mm",
                "Enabled",
                "Apply",
            ),
            (
                true,
                "Bearbeitung (2)",
                de,
                "2. Boden · 2.5 mm",
                "Aktiv",
                "Anwenden",
            ),
        ] {
            let mut h = Harness {
                de: german,
                ..Default::default()
            };
            let labels = h.frame(&s, vec![]);
            let pos = |text: &str| {
                labels
                    .iter()
                    .position(|(l, _)| l == text)
                    .unwrap_or_else(|| panic!("missing {text}: {labels:?}"))
            };
            let row = format!("1. {row}");
            assert!(pos(heading) < pos(&row) && pos(&row) < pos(floor));
            h.click(&s, &row);
            assert!(
                !h.frame(&s, vec![])
                    .iter()
                    .any(|(l, _)| matches!(l.as_str(), "Distance to plane" | "Abstand zur Ebene"))
            );
            h.click(&s, enabled);
            assert!(h.commands.is_empty());
            h.click(&s, apply);
            assert!(
                matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut{index:0,history,step,..})] if history == &s.cuts[0] && !step.enabled && step.orientation == Some(action))
            );
        }
    }
}

#[test]
fn cut_tree_orientation_flags_preserve_saved_plane_points() {
    use CoordAlignAction::*;
    let points = [[1., 2., 3.], [10., 2., 3.], [1., 2., 30.]];
    for (row, flag, action, revised) in [
        (
            "2. Auto-align (PCA, X-Y)",
            "Place on X-Y plane",
            AutoPcaXy {
                place_on_xy: true,
                center_xy: false,
            },
            AutoPcaXy {
                place_on_xy: false,
                center_xy: true,
            },
        ),
        (
            "2. Plane to X-Y",
            "Flip up/down",
            PlaneToXy {
                points,
                flip_up: false,
                center_xy: true,
            },
            PlaneToXy {
                points,
                flip_up: true,
                center_xy: false,
            },
        ),
        (
            "2. Auto-align (PCA)",
            "Place on X-Z plane",
            AutoPca {
                place_on_xz: true,
                center_xz: false,
            },
            AutoPca {
                place_on_xz: false,
                center_xz: true,
            },
        ),
        (
            "2. Plane to X-Z",
            "Flip up/down",
            PlaneToXz {
                points,
                flip_up: false,
                center_xz: true,
            },
            PlaneToXz {
                points,
                flip_up: true,
                center_xz: false,
            },
        ),
    ] {
        let mut s = cut_fixture();
        s.cuts[0].steps[1].orientation = Some(action);
        let mut h = Harness::default();
        h.click(&s, row);
        let labels = h.frame(&s, vec![]);
        if matches!(action, PlaneToXz { .. } | PlaneToXy { .. }) {
            for point in ["P1: (1, 2, 3) mm", "P2: (10, 2, 3) mm", "P3: (1, 2, 30) mm"] {
                assert!(labels.iter().any(|(l, _)| l == point));
            }
        }
        h.click(&s, flag);
        h.click(
            &s,
            if matches!(action, PlaneToXy { .. } | AutoPcaXy { .. }) {
                "Center on Z axis"
            } else {
                "Center on Y axis"
            },
        );
        assert!(h.commands.is_empty());
        h.click(&s, "Apply");
        assert!(
            matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut{index:1,history,step,..})] if history == &s.cuts[0] && step.orientation == Some(revised))
        );
    }
}

#[test]
fn cut_tree_transform_edits_axes_only_on_apply() {
    use CoordAlignAction::Transform;
    let mut s = cut_fixture();
    s.cuts[0].steps[0].orientation = Some(Transform {
        rot_deg: [10., 20., 30.],
        translate_mm: [4., 5., 6.],
    });
    let mut h = Harness::default();
    h.click(&s, "1. Transform");
    let labels = h.frame(&s, vec![]);
    assert!(
        labels
            .iter()
            .any(|(l, _)| l.contains("pivot") && l.contains("input coordinates"))
    );
    for (suffix, input) in [("° X", "190"), (" mm Z", "-260")] {
        let (label, _) = labels.iter().find(|(l, _)| l.ends_with(suffix)).unwrap();
        h.click(&s, label);
        h.frame(&s, vec![egui::Event::Text(input.into())]);
        h.click(&s, "Rotation");
    }
    assert!(h.commands.is_empty());
    h.click(&s, "Apply");
    let [
        UiCommand::Edit(EditCmd::ReviseCut {
            history,
            step,
            index: 0,
            ..
        }),
    ] = h.commands.as_slice()
    else {
        panic!("{:?}", h.commands)
    };
    assert_eq!(history, &s.cuts[0]);
    assert_eq!(
        step.orientation,
        Some(Transform {
            rot_deg: [180., 20., 30.],
            translate_mm: [4., 5., -250.]
        })
    );
}

#[test]
fn cut_tree_mask_shows_count_and_only_toggles_membership() {
    let mut s = cut_fixture();
    s.cuts[0].steps[1].original_ids = Some(vec![1, 4, 7].into());
    let mut h = Harness::default();
    h.click(&s, "2. Mask · 3");
    let labels = h.frame(&s, vec![]);
    assert!(labels.iter().any(|(l, _)| l == "Edit exclusion mask · 2"));
    assert!(!labels.iter().any(|(l, _)| l == "Distance to plane"));
    h.click(&s, "Enabled");
    h.click(&s, "Apply");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut{index:1,step,..})] if !step.enabled && step.original_ids==s.cuts[0].steps[1].original_ids)
    );
}

#[test]
fn cut_tree_reopens_all_filter_types_without_plane_controls() {
    use scan_api::CloudFilterKind::*;
    for (kind, v, label) in [
        (Quality, 0.5, "Quality · 50%"),
        (Islands, 0.25, "Islands · 25%"),
        (Outliers, 2., "Outliers · 2 σ"),
    ] {
        let mut s = cut_fixture();
        s.cuts[0].steps[1].filter = Some((kind, v));
        let mut h = Harness::default();
        h.click(&s, &format!("2. {label}"));
        let labels = h.frame(&s, vec![]);
        assert!(!labels.iter().any(|(l, _)| l == "Distance to plane"));
        h.click(&s, "Enabled");
        h.click(&s, "Apply");
        assert!(
            matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut{index:1,step,..})] if !step.enabled && step.filter==Some((kind,v)))
        );
    }
}

#[test]
fn cut_tree_local_filter_identifies_fixed_scope() {
    let mut s = cut_fixture();
    let step = &mut s.cuts[0].steps[1];
    step.filter = Some((scan_api::CloudFilterKind::Quality, 0.5));
    step.original_ids = Some(vec![2, 5, 7].into());
    let mut h = Harness::default();
    h.click(&s, "2. Local quality · 50%");
    assert!(
        h.frame(&s, vec![])
            .iter()
            .any(|(l, _)| l == "Original selection: 3")
    );
    h.click(&s, "Enabled");
    h.click(&s, "Apply");
    assert!(
        matches!(h.commands.as_slice(), [UiCommand::Edit(EditCmd::ReviseCut{index:1,step,..})] if !step.enabled && step.original_ids==s.cuts[0].steps[1].original_ids)
    );
}

#[test]
fn cut_tree_edits_only_one_step_on_explicit_apply() {
    let mut s = cut_fixture();
    let mut h = Harness::default();
    let labels = h.frame(&s, vec![]);
    let pos = |text| labels.iter().position(|(l, _)| l == text).unwrap();
    assert!(pos("Trim (2)") < pos("1. Floor · 0.1 mm"));
    assert!(pos("1. Floor · 0.1 mm") < pos("2. Floor · 2.5 mm"));
    h.click(&s, "2. Floor · 2.5 mm");
    s.active_node = Some(SceneNodeId(2));
    h.click(&s, "Remove points below the plane");
    h.click(&s, "Enabled");
    assert!(h.commands.is_empty());
    h.click(&s, "Apply");
    let [
        UiCommand::Edit(EditCmd::ReviseCut {
            epoch: 17,
            history,
            index: 1,
            step,
        }),
    ] = h.commands.as_slice()
    else {
        panic!("{:?}", h.commands)
    };
    assert_eq!(history, &s.cuts[0]);
    assert_eq!(
        *step,
        FloorCut {
            enabled: false,
            remove_below: true,
            ..history.steps[1].clone()
        }
    );
}

#[test]
fn cut_tree_cancels_without_changes_and_displays_saved_plane() {
    let mut s = cut_fixture();
    s.cuts[0].steps[0].enabled = false;
    let mut h = Harness {
        de: true,
        ..Default::default()
    };
    assert!(
        h.frame(&s, vec![])
            .iter()
            .any(|(l, _)| l == "Beschneiden (2)")
    );
    h.click(&s, "1. Boden · 0.1 mm · Aus");
    h.click(&s, "Aktiv");
    assert!(h.frame(&s, vec![]).iter().any(|(l, _)| l.contains("-7.5")));
    h.click(&s, "Abbrechen");
    assert!(h.commands.is_empty());
    assert!(!h.frame(&s, vec![]).iter().any(|(l, _)| l == "Anwenden"));
}

#[test]
fn cut_tree_guards_open_and_apply() {
    let mut s = cut_fixture();
    let mut h = Harness::default();
    let row = "1. Floor · 0.1 mm";
    s.scene[0].locked = true;
    h.click(&s, row);
    assert!(!h.frame(&s, vec![]).iter().any(|(l, _)| l == "Apply"));
    s.scene[0].locked = false;
    h.click(&s, row);
    h.click(&s, "Enabled");
    s.recording_raw = true;
    h.click(&s, "Apply");
    s.recording_raw = false;
    s.active_job = Some(JobProgress {
        label: "busy".into(),
        fraction: None,
    });
    h.click(&s, "Apply");
    s.active_job = None;
    s.cloud_sources[0].revision += 1;
    h.click(&s, "Apply");
    s.cloud_sources[0].revision -= 1;
    s.cuts[0].steps[1].enabled = false;
    h.click(&s, "Apply");
    s.project_epoch += 1;
    assert!(!h.frame(&s, vec![]).iter().any(|(l, _)| l == "Apply"));
    assert!(h.commands.is_empty());
}

#[test]
fn cut_tree_blocks_paint_editor() {
    let s = cut_fixture();
    let mut h = Harness::default();
    let mut paint = fixture();
    paint.active_node = Some(SceneNodeId(3));
    paint.scene[2].transform = scan_compute::camera::identity_mat4();
    crate::paint::begin(&h.eg, &paint);
    assert!(crate::paint::open(&h.eg));
    h.click(&s, "1. Floor · 0.1 mm");
    assert!(!h.frame(&s, vec![]).iter().any(|(l, _)| l == "Apply"));
}
