use super::*;
use scan_api::{MeshCmd, MeshGoals, ProjectCmd};
use scan_slam::TsdfVolume;
use std::sync::Mutex;

#[test]
fn aggressive_goal_order_must_not_cap_exterior_plane_with_giant_fans() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = plane(&mut store, &mut state);
    let mut original = Vec::new();
    store.volumes[&id]
        .lock()
        .unwrap()
        .write_snapshot(&mut original)
        .unwrap();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MeshCmd::GoalMesh {
            source: id,
            goals: MeshGoals {
                contour_closing: 1.0,
                simplification: 0.0,
                surface_smoothness: 0.0,
                roundness: 0.0,
                ..MeshGoals::BALANCED
            },
            topology: None,
            method: None,
        },
    )
    .unwrap();
    let m = &store.meshes[&state.active_node.unwrap()];
    let max_edge = m
        .indices
        .iter()
        .flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
        .map(|(a, b)| {
            let a = m.positions[a as usize];
            let b = m.positions[b as usize];
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        })
        .fold(0.0f32, f32::max);
    assert!(
        max_edge < 6.0,
        "exterior capped with huge triangles: max edge={max_edge}"
    );
    let report = state.mesh_report.as_ref().unwrap();
    assert_eq!(report.requested_goals.contour_closing, 1.0);
    assert!(
        report.effective_recipe.unwrap().hole_fill_max_perimeter_mm
            < report.requested_recipe.unwrap().hole_fill_max_perimeter_mm
    );
    assert!(
        report
            .safety_attempts
            .iter()
            .any(|a| !a.accepted && a.stage == "fill (inferred)")
    );
    let mut after = Vec::new();
    store.volumes[&id]
        .lock()
        .unwrap()
        .write_snapshot(&mut after)
        .unwrap();
    assert_eq!(original, after);
}

#[test]
#[ignore = "large retained archive regression; needs several GiB of RAM"]
fn large_sparse_goal_mesh_archive_roundtrip() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let source = plane(&mut store, &mut state);
    // Sparse measurements allocate complete 8³ chunks. The old snapshot exceeded
    // 512 MiB even with a small, well-supported mesh and a short source name.
    let samples: Vec<_> = (0..30_000)
        .map(|i| {
            [
                (i % 200 * 8 + 100) as f32,
                (i / 200 * 8 + 100) as f32,
                100.,
                0.8,
            ]
        })
        .collect();
    store.volumes[&source]
        .lock()
        .unwrap()
        .integrate_samples(&samples);
    let count = store.volumes[&source].lock().unwrap().voxel_count();
    state.active_node = Some(source);
    goal(&mut store, &mut state, source).unwrap();
    let result = state.active_node.unwrap();
    let detail = store.iterations[&result][0].detail.as_ref().unwrap();
    eprintln!(
        "archive bytes={} vertices={}",
        detail.frozen_sources.len(),
        store.meshes[&result].positions.len()
    );
    assert!(detail.frozen_sources.len() < 512 * 1024 * 1024);
    let decoded = super::sources::decode_sources(&detail.frozen_sources).unwrap();
    assert_eq!(decoded[0].volume.lock().unwrap().voxel_count(), count);
    drop(decoded);
    store.delete_node(source, &mut state, &mut Vec::new());
    let path = std::env::temp_dir().join(format!("large-goal-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert!(
        store.iterations[&result][0]
            .detail
            .as_ref()
            .unwrap()
            .validate()
            .is_ok()
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn lifecycle_creation_is_one_atomic_undo_and_frozen_redo() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let source = plane(&mut store, &mut state);
    state.active_node = Some(source);
    let shading = state.shading_mode;
    goal(&mut store, &mut state, source).unwrap();
    let result = state.active_node.unwrap();
    let mesh = store.meshes[&result].clone();
    let archive = store.iterations[&result][0].clone();
    let report = super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode();
    let summaries = state.archived_variants.clone();
    let mut events = Vec::new();
    assert!(
        store.undo(&mut state, &mut events),
        "creation must be undoable"
    );
    assert!(!state.can_undo, "exactly one creation entry");
    assert!(!store.meshes.contains_key(&result));
    assert!(state.archived_variants.is_empty());
    assert!(state.mesh_report.is_none());
    assert_eq!(state.active_node, Some(source));
    assert_eq!(state.shading_mode, shading);
    assert!(store.redo(&mut state, &mut events));
    assert!(Arc::ptr_eq(&mesh, &store.meshes[&result]));
    assert!(Arc::ptr_eq(
        &archive.detail.as_ref().unwrap().frozen_sources,
        &store.iterations[&result][0]
            .detail
            .as_ref()
            .unwrap()
            .frozen_sources
    ));
    assert_eq!(
        report,
        super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode()
    );
    assert_eq!(state.archived_variants, summaries);
    assert_eq!(state.active_node, Some(result));
    assert!(store.undo(&mut state, &mut events));
    goal(&mut store, &mut state, source).unwrap();
    let branch = state.active_node.unwrap();
    assert!(branch.0 > result.0);
    assert!(store.iterations[&branch][0].id > archive.id);
    assert!(!state.can_redo);
}

#[test]
fn lifecycle_deletion_preserves_unrelated_report_and_restores_owned_metadata() {
    let (mut store, mut state, source, a) = archive_fixture();
    goal(&mut store, &mut state, source).unwrap();
    let b = state.active_node.unwrap();
    let report = super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode();
    state.active_node = Some(source);
    let mut events = Vec::new();
    store.delete_node(a, &mut state, &mut events);
    assert_eq!(
        super::mesh::archive_codec::report(
            state
                .mesh_report
                .as_ref()
                .expect("B report survives A deletion")
        )
        .encode(),
        report
    );
    assert_eq!(state.archived_variants.len(), 1);
    store.delete_node(b, &mut state, &mut events);
    assert!(
        state.mesh_report.is_none(),
        "owner B deleted while source active"
    );
    assert!(state.archived_variants.is_empty());
    assert!(store.undo(&mut state, &mut events));
    assert_eq!(
        super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode(),
        report
    );
    assert_eq!(state.archived_variants.len(), 1);
    assert_eq!(state.active_node, Some(source));
    assert!(store.redo(&mut state, &mut events));
    assert!(state.mesh_report.is_none());
    assert!(state.archived_variants.is_empty());
}

#[test]
fn lifecycle_editable_analysis_does_not_replace_other_archived_report() {
    let (mut store, mut state, source, archived) = archive_fixture();
    let editable = store.alloc_id();
    store
        .meshes
        .insert(editable, store.meshes[&archived].clone());
    let mut node = state
        .scene
        .iter()
        .find(|n| n.id == archived)
        .unwrap()
        .clone();
    node.id = editable;
    state.scene.push(node);
    let report = super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MeshCmd::AnalyzeDeviation {
            mesh: editable,
            reference: source,
        },
    )
    .unwrap();
    assert_eq!(store.meshes[&editable].revision, 2);
    assert!(store.meshes[&editable].deviation_mm.is_some());
    assert_eq!(
        super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode(),
        report
    );
}

#[test]
fn lifecycle_goal_exhaustion_is_atomic_in_retained_and_legacy_paths() {
    for retained in [true, false] {
        for exhaust_node in [true, false] {
            let mut store = SceneStore::new();
            let mut state = AppStateSnapshot::default();
            let source = plane(&mut store, &mut state);
            if !retained {
                store.volumes.clear();
            }
            if exhaust_node {
                store.next_id = u64::MAX;
            } else {
                store.iteration_seq = u64::MAX;
            }
            let before = format!("{:?}", state);
            let counters = (store.next_id, store.iteration_seq);
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                goal(&mut store, &mut state, source)
            }));
            assert!(outcome.is_ok(), "exhaustion must not panic");
            assert!(outcome.unwrap().is_err());
            assert_eq!(format!("{:?}", state), before);
            assert_eq!((store.next_id, store.iteration_seq), counters);
            assert!(store.meshes.is_empty());
            assert!(store.iterations.is_empty());
        }
    }
}

#[test]
fn lifecycle_open_rejects_impossible_next_node_before_swap() {
    let (mut store, mut state, _, _) = archive_fixture();
    let before = format!("{:?}", state);
    let counters = (store.next_id, store.iteration_seq);
    let node = scan_io::project::ProjectNode {
        id: u64::MAX,
        name: "exhausted".into(),
        kind: scan_io::project::ProjectNodeKind::PointCloud,
        visible: true,
        locked: false,
        transform: identity_mat4(),
        positions: Vec::new(),
        normals: Vec::new(),
        colors: Vec::new(),
        indices: Vec::new(),
        quads: Vec::new(),
        uvs: Vec::new(),
        point_spacing_mm: 1.0,
        markers: Vec::new(),
        deviation_mm: None,
        cross_section: Vec::new(),
        reconstruction: Vec::new(),
        quality: None,
        iterations: Vec::new(),
    };
    let project = scan_io::project::RaptorProject {
        active_node_id: None,
        nodes: vec![node],
    };
    let path =
        std::env::temp_dir().join(format!("lifecycle-max-{}.raptor-proj", std::process::id()));
    project.save(std::fs::File::create(&path).unwrap()).unwrap();
    let mut events = Vec::new();
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path.clone()),
        )
    }));
    let _ = std::fs::remove_file(path);
    assert!(outcome.is_ok(), "Open must not panic");
    assert!(outcome.unwrap().is_err());
    assert_eq!(format!("{:?}", state), before);
    assert_eq!((store.next_id, store.iteration_seq), counters);
    assert!(events.is_empty());
}

#[test]
fn lifecycle_source_delete_save_open_rebuilds_actual_reports_and_new_clears() {
    let (mut store, mut state, source, result) = archive_fixture();
    let summaries = state.archived_variants.clone();
    let report = super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode();
    store.delete_node(source, &mut state, &mut Vec::new());
    assert!(state.mesh_report.is_some());
    let path =
        std::env::temp_dir().join(format!("lifecycle-load-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::NewProject,
    )
    .unwrap();
    assert!(
        state.archived_variants.is_empty(),
        "New must clear summaries"
    );
    assert!(state.mesh_report.is_none());
    assert!(state.mesh_report_node.is_none());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    let _ = std::fs::remove_file(path);
    assert_eq!(state.archived_variants, summaries);
    assert_eq!(state.mesh_report_node, Some(result));
    assert_eq!(
        super::mesh::archive_codec::report(
            state.mesh_report.as_ref().expect("restore actual report")
        )
        .encode(),
        report
    );
    assert_eq!(
        store.iterations[&result][0].calibration_ref,
        "unknown (not bound to retained TSDF)"
    );
}

#[test]
fn lifecycle_selected_detail_contains_exact_small_settings_and_unknown_provenance() {
    let (mut store, mut state, _, result) = archive_fixture();
    let record = store.iterations[&result][0].clone();
    let detail = record.detail.as_ref().unwrap();
    let parameters = scan_io::variant_codec::Parameters::decode(&detail.parameters).unwrap();
    let selected = state
        .selected_archive_detail
        .as_ref()
        .expect("creation publishes selected detail");
    assert_eq!(selected.input_sha256, detail.input_sha256);
    assert_eq!(selected.parameter_sha256, detail.parameter_sha256);
    assert_eq!(selected.result_sha256, detail.result_sha256);
    assert_eq!(selected.created_monotonic_us, record.created_us);
    assert_eq!(selected.source_revision, detail.source_revision);
    assert_eq!(selected.calibration_ref, record.calibration_ref);
    assert_eq!(selected.source_raw, None);
    assert_eq!(selected.algorithm_version, detail.algorithm_version);
    assert_eq!(
        selected.settings.safety_budget_mm,
        parameters.safety_budget_mm
    );
    assert_eq!(
        selected.settings.goals,
        state.mesh_report.as_ref().unwrap().requested_goals
    );
    assert_eq!(
        Some(selected.settings.requested),
        state.mesh_report.as_ref().unwrap().requested_recipe
    );
    assert_eq!(
        Some(selected.settings.effective),
        state.mesh_report.as_ref().unwrap().effective_recipe
    );
    let check_repair = |api: &scan_api::ArchivedRepairParams,
                        dto: &scan_io::variant_codec::Repair| {
        macro_rules! fields { ($($f:ident),*) => { $(assert_eq!(api.$f, dto.$f, stringify!($f));)* }; }
        fields!(
            smooth_iterations_flat,
            smooth_iterations_round,
            smooth_lambda,
            round_strength,
            artifact_extra_iterations,
            edge_angle_deg,
            flat_tolerance_deg,
            cluster_tolerance_deg,
            artifact_residual,
            artifact_view_diversity,
            spike_sigma,
            spike_abs_mm,
            spike_max_pull_mm,
            sharpen_iterations,
            sharpen_max_snap_mm,
            sharpen_snap_range_mm
        );
    };
    check_repair(
        &selected.settings.requested_repair,
        &parameters.requested_repair,
    );
    assert_eq!(
        selected.settings.applied_repair.is_some(),
        parameters.applied_repair.is_some()
    );
    if let (Some(api), Some(dto)) = (
        &selected.settings.applied_repair,
        &parameters.applied_repair,
    ) {
        check_repair(api, dto);
    }
    for (api, dto) in selected
        .settings
        .repair_attempts
        .iter()
        .zip(&parameters.repair_attempts)
    {
        check_repair(api, dto);
    }
    assert_eq!(
        selected.settings.requested_repair.artifact_extra_iterations,
        parameters.requested_repair.artifact_extra_iterations
    );
    assert_eq!(
        selected.settings.repair_attempts.len(),
        parameters.repair_attempts.len()
    );
    assert_eq!(
        selected.settings.deviation_policy,
        scan_api::ArchivedDeviationPolicy::ApproximateMissingCornerFillCropIgnored
    );
    let exact = selected.clone();
    assert!(store.undo(&mut state, &mut Vec::new()));
    assert!(state.selected_archive_detail.is_none());
    assert!(store.redo(&mut state, &mut Vec::new()));
    assert_eq!(state.selected_archive_detail.as_ref(), Some(&exact));
    let selection = state.selected_archived_variant.unwrap();
    store
        .select_archived_variant(&mut state, selection)
        .unwrap();
    assert_eq!(state.selected_archive_detail.as_ref(), Some(&exact));
}

#[test]
fn lifecycle_archived_transform_rejected_by_shared_persistence_check() {
    let (mut store, mut state, _, result) = archive_fixture();
    let path = std::env::temp_dir().join(format!(
        "lifecycle-transform-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let original = std::fs::read(&path).unwrap();
    state
        .scene
        .iter_mut()
        .find(|n| n.id == result)
        .unwrap()
        .transform[3][0] = 5.0;
    assert!(
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            ProjectCmd::SaveProject(path.clone())
        )
        .is_err()
    );
    assert_eq!(std::fs::read(&path).unwrap(), original);
    let mut project = scan_io::project::RaptorProject::load(original.as_slice()).unwrap();
    project
        .nodes
        .iter_mut()
        .find(|n| n.id == result.0)
        .unwrap()
        .transform[3][0] = 5.0;
    project.save(std::fs::File::create(&path).unwrap()).unwrap();
    let before = format!("{:?}", state);
    let mut events = Vec::new();
    assert!(
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path.clone())
        )
        .is_err()
    );
    assert_eq!(format!("{:?}", state), before);
    assert!(events.is_empty());
    let _ = std::fs::remove_file(path);
}

#[test]
fn lifecycle_branch_source_edits_and_surviving_results_keep_original_bytes() {
    let (mut store, mut state, source, a) = archive_fixture();
    let original = super::sources::encode_sources(&store.sources_for(source)).unwrap();
    let a_mesh = store.meshes[&a].clone();
    let a_archive = store.iterations[&a][0].clone();
    let mut volume_before = Vec::new();
    store.volumes[&source]
        .lock()
        .unwrap()
        .write_snapshot(&mut volume_before)
        .unwrap();
    let mut events = Vec::new();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::AlignToCoordSystem {
            target: source,
            action: scan_api::CoordAlignAction::Transform {
                rot_deg: [0.0; 3],
                translate_mm: [20.0, 0.0, 0.0],
            },
        },
    )
    .unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::RemoveFloorPlane {
            target: source,
            plane_normal: [1.0, 0.0, 0.0],
            plane_d: -20.0,
            distance_mm: 0.1,
            remove_below: true,
        },
    )
    .unwrap();
    goal(&mut store, &mut state, source).unwrap();
    let b = state.active_node.unwrap();
    assert!(Arc::ptr_eq(&a_mesh, &store.meshes[&a]));
    assert_eq!(
        store.iterations[&a][0].detail.as_ref().unwrap(),
        a_archive.detail.as_ref().unwrap()
    );
    assert_ne!(
        store.iterations[&b][0]
            .detail
            .as_ref()
            .unwrap()
            .input_sha256,
        a_archive.detail.as_ref().unwrap().input_sha256
    );
    assert_eq!(
        &*a_archive.detail.as_ref().unwrap().frozen_sources,
        original.as_slice()
    );
    let mut volume_after = Vec::new();
    store.volumes[&source]
        .lock()
        .unwrap()
        .write_snapshot(&mut volume_after)
        .unwrap();
    assert_eq!(volume_before, volume_after);
    store.delete_node(source, &mut state, &mut events);
    assert_eq!(state.mesh_report_node, Some(b));
    let path = std::env::temp_dir().join(format!(
        "lifecycle-branches-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert_eq!(state.archived_variants.len(), 2);
    for result in [a, b] {
        let iteration_id = store.iterations[&result][0].id;
        let expected = store.iterations[&result][0]
            .detail
            .as_ref()
            .unwrap()
            .report
            .clone();
        let selection = scan_api::ArchivedVariantSelection {
            project_epoch: state.project_epoch,
            result_node: result,
            iteration_id,
        };
        store
            .select_archived_variant(&mut state, selection)
            .unwrap();
        assert_eq!(
            super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap()).encode(),
            expected
        );
        assert_eq!(
            state.selected_archive_detail.as_ref().unwrap().result_node,
            result
        );
    }
    let before = format!("{:?}", state);
    let invalid = scan_api::ArchivedVariantSelection {
        project_epoch: state.project_epoch,
        result_node: a,
        iteration_id: store.iterations[&b][0].id,
    };
    assert!(store.select_archived_variant(&mut state, invalid).is_err());
    assert_eq!(format!("{:?}", state), before);
    let _ = std::fs::remove_file(path);
}

#[test]
fn lifecycle_loaded_unsorted_iteration_history_uses_all_record_high_water() {
    let (mut store, mut state, source, result) = archive_fixture();
    let mut legacy = store.iterations[&result][0].clone();
    legacy.detail = None;
    legacy.id = 900;
    let mut lower = legacy.clone();
    lower.id = 10;
    store.iterations.insert(source, vec![legacy, lower]);
    let path = std::env::temp_dir().join(format!(
        "lifecycle-unsorted-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    goal(&mut fresh, &mut opened, source).unwrap();
    assert_eq!(fresh.iterations[&opened.active_node.unwrap()][0].id, 901);
    let _ = std::fs::remove_file(path);
}

#[test]
fn lifecycle_archived_mesh_routes_reject_before_mutation_editable_routes_work() {
    let (mut store, mut state, source, archived) = archive_fixture();
    let editable = store.alloc_id();
    store
        .meshes
        .insert(editable, store.meshes[&archived].clone());
    let mut node = state
        .scene
        .iter()
        .find(|n| n.id == archived)
        .unwrap()
        .clone();
    node.id = editable;
    state.scene.push(node);
    for index in 0..4 {
        let command = |target| match index {
            0 => MeshCmd::FillHoles {
                target,
                params: scan_api::HoleFillParams::default(),
            },
            1 => MeshCmd::SmoothMesh {
                target,
                iterations: 1,
                lambda: 0.1,
            },
            2 => MeshCmd::DecimateMesh {
                target,
                params: scan_api::DecimateParams::default(),
            },
            _ => MeshCmd::AnalyzeDeviation {
                mesh: target,
                reference: source,
            },
        };
        let before = format!("{:?}", state);
        let mesh = store.meshes[&archived].clone();
        let mut events = Vec::new();
        assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, command(archived)).is_err());
        assert_eq!(format!("{:?}", state), before);
        assert!(Arc::ptr_eq(&mesh, &store.meshes[&archived]));
        assert!(events.is_empty());
        handle_mesh_cmd(&mut store, &mut state, &mut events, command(editable)).unwrap();
    }
    let command = |target| EditCmd::AlignToCoordSystem {
        target,
        action: scan_api::CoordAlignAction::CenterOrigin,
    };
    let before = format!("{:?}", state);
    let mut events = Vec::new();
    assert!(handle_edit_cmd(&mut store, &mut state, &mut events, command(archived)).is_err());
    assert_eq!(format!("{:?}", state), before);
    assert!(events.is_empty());
    handle_edit_cmd(&mut store, &mut state, &mut events, command(editable)).unwrap();
}

#[test]
fn lifecycle_open_revision_exhaustion_leaves_counters_and_state_intact() {
    let (mut store, mut state, _, result) = archive_fixture();
    let path = std::env::temp_dir().join(format!(
        "lifecycle-revision-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    Arc::make_mut(store.meshes.get_mut(&result).unwrap()).revision = u64::MAX;
    let before = format!("{:?}", state);
    let counters = (store.next_id, store.iteration_seq);
    let mut events = Vec::new();
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::OpenProject(path.clone()),
        )
    }));
    let _ = std::fs::remove_file(path);
    assert!(
        outcome.is_ok(),
        "revision exhaustion is a load error, not a panic"
    );
    assert!(outcome.unwrap().is_err());
    assert_eq!(format!("{:?}", state), before);
    assert_eq!((store.next_id, store.iteration_seq), counters);
    assert!(events.is_empty());
}

#[test]
fn lifecycle_reselection_preserves_literal_stored_optional_provenance() {
    let (mut store, mut state, _, result) = archive_fixture();
    let path = std::env::temp_dir().join(format!(
        "lifecycle-provenance-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    // Synthetic explicit metadata fixture; not inferred from device or dependencies.
    let mut project =
        scan_io::project::RaptorProject::load(std::fs::File::open(&path).unwrap()).unwrap();
    let record = &mut project
        .nodes
        .iter_mut()
        .find(|n| n.id == result.0)
        .unwrap()
        .iterations[0];
    record.source_raw = Some("relative-known-binding.raptor-raw".into());
    record.calibration_ref = "literal synthetic calibration binding".into();
    record.detail.as_mut().unwrap().source_revision = Some(42);
    project.save(std::fs::File::create(&path).unwrap()).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    let expected = state.selected_archive_detail.clone().unwrap();
    assert_eq!(
        expected.source_raw.as_deref(),
        Some("relative-known-binding.raptor-raw")
    );
    assert_eq!(expected.source_revision, Some(42));
    assert_eq!(
        expected.calibration_ref,
        "literal synthetic calibration binding"
    );
    let selection = state.selected_archived_variant.unwrap();
    store
        .select_archived_variant(&mut state, selection)
        .unwrap();
    assert_eq!(state.selected_archive_detail.as_ref(), Some(&expected));
    let relocated_dir = std::env::temp_dir().join(format!(
        "lifecycle-provenance-saveas-{}",
        std::process::id()
    ));
    let first = relocated_dir.join("first.raptor-proj");
    let second = relocated_dir.join("second.raptor-proj");
    for destination in [&first, &second] {
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            ProjectCmd::SaveProject(destination.clone()),
        )
        .unwrap();
        let saved =
            scan_io::project::RaptorProject::load(std::fs::File::open(destination).unwrap())
                .unwrap();
        let saved_record = &saved
            .nodes
            .iter()
            .find(|n| n.id == result.0)
            .unwrap()
            .iterations[0];
        assert_eq!(
            saved_record.source_raw.as_deref(),
            path.parent()
                .unwrap()
                .join("relative-known-binding.raptor-raw")
                .to_str(),
            "repeated SaveAs must resolve the literal binding against the loaded project, not the last SaveAs directory"
        );
    }
    let _ = std::fs::remove_dir_all(relocated_dir);
    let _ = std::fs::remove_file(path);
}

pub(crate) fn archive_fixture() -> (SceneStore, AppStateSnapshot, SceneNodeId, SceneNodeId) {
    archive_fixture_with_offset(0.0)
}

pub(crate) fn archive_fixture_with_offset(
    offset: f64,
) -> (SceneStore, AppStateSnapshot, SceneNodeId, SceneNodeId) {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let source = plane(&mut store, &mut state);
    if offset != 0.0 {
        apply_pose_to_node(
            &mut store,
            &mut state,
            &mut Vec::new(),
            source,
            &Pose3 {
                t: [offset, 0.0, 0.0],
                ..Default::default()
            },
        )
        .unwrap();
    }
    goal(&mut store, &mut state, source).unwrap();
    let result = state.active_node.unwrap();
    assert!(store.iterations[&result][0].detail.is_some());
    (store, state, source, result)
}

#[test]
fn archive_integrity_unrepresentable_goal_is_rejected_before_publication() {
    use scan_api::{ScannerBackend, SceneCmd, UiCommand};
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let source = plane(&mut store, &mut state);
    let path =
        std::env::temp_dir().join(format!("archive-name-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    // Exercise the real RenameNode handler without discovering or opening hardware.
    let mut backend = crate::live::LiveScannerBackend::offline();
    backend
        .send(UiCommand::Project(ProjectCmd::OpenProject(path.clone())))
        .unwrap();
    backend
        .send(UiCommand::Scene(SceneCmd::RenameNode(
            source,
            "n".repeat(4097),
        )))
        .unwrap();
    backend
        .send(UiCommand::Project(ProjectCmd::SaveProject(path.clone())))
        .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert_eq!(
        state.scene[0].name.len(),
        4097,
        "unarchived rename/save remains unrestricted"
    );
    let before = format!("{state:?}");
    let counters = (
        store.next_id,
        store.iteration_seq,
        store.undo_stack.len(),
        store.redo_stack.len(),
    );
    let iterations = store.iterations.clone();
    let mut events = Vec::new();
    let cmd = MeshCmd::GoalMesh {
        source,
        goals: MeshGoals {
            edge_sharpness: 0.0,
            surface_smoothness: 0.0,
            roundness: 0.0,
            contour_closing: 0.0,
            simplification: 0.0,
            ..MeshGoals::BALANCED
        },
        topology: None,
        method: None,
    };
    let error = handle_mesh_cmd(&mut store, &mut state, &mut events, cmd.clone())
        .expect_err("unrepresentable archive must never be published");
    assert!(
        error.contains("archive") || error.contains("Archive"),
        "{error}"
    );
    assert_eq!(format!("{state:?}"), before);
    assert_eq!(
        (
            store.next_id,
            store.iteration_seq,
            store.undo_stack.len(),
            store.redo_stack.len()
        ),
        counters
    );
    assert_eq!(store.iterations, iterations);
    assert!(store.meshes.is_empty());
    assert!(events.is_empty());
    backend
        .send(UiCommand::Scene(SceneCmd::RenameNode(
            source,
            "normal retained source".into(),
        )))
        .unwrap();
    backend
        .send(UiCommand::Project(ProjectCmd::SaveProject(path.clone())))
        .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    let result = state.active_node.unwrap();
    assert!(store.iterations[&result][0].detail.is_some());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert!(store.iterations[&result][0].detail.is_some());
    std::fs::remove_file(path).unwrap();
}

#[test]
fn archive_integrity_duplicate_node_ids_never_shadow_loaded_data() {
    let (mut store, mut state, _, result) = archive_fixture();
    let path = std::env::temp_dir().join(format!(
        "archive-duplicate-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let persisted =
        scan_io::project::RaptorProject::load(std::fs::File::open(&path).unwrap()).unwrap();
    let archived = persisted
        .nodes
        .iter()
        .find(|n| n.id == result.0)
        .unwrap()
        .clone();
    for historical in [true, false] {
        for kind in [
            scan_io::project::ProjectNodeKind::PointCloud,
            scan_io::project::ProjectNodeKind::Mesh,
            scan_io::project::ProjectNodeKind::CadReference,
            scan_io::project::ProjectNodeKind::FittedPrimitive,
            scan_io::project::ProjectNodeKind::CrossSection,
        ] {
            let mut first = archived.clone();
            if !historical {
                first.iterations.clear();
            }
            let mut shadow = first.clone();
            shadow.id += 100;
            shadow.kind = kind;
            shadow.iterations.clear();
            shadow.positions[0][0] += 42.0;
            let mut project = scan_io::project::RaptorProject {
                active_node_id: Some(first.id),
                nodes: vec![first],
            };
            let mut prefix = Vec::new();
            project.save(&mut prefix).unwrap();
            project.nodes.push(shadow);
            let mut bytes = Vec::new();
            project.save(&mut bytes).unwrap();
            // Corrupt only the second serialized ID, preserving the real producer's archive.
            bytes[prefix.len()..prefix.len() + 8].copy_from_slice(&result.0.to_le_bytes());
            std::fs::write(&path, bytes).unwrap();
            let before = format!("{state:?}");
            let mesh = store.meshes[&result].clone();
            let counters = (
                store.next_id,
                store.iteration_seq,
                store.undo_stack.len(),
                store.redo_stack.len(),
            );
            let iterations = store.iterations.clone();
            let mut events = Vec::new();
            let error = handle_project_cmd(
                &mut store,
                &mut state,
                &mut events,
                ProjectCmd::OpenProject(path.clone()),
            )
            .expect_err("duplicate IDs must not overwrite previously validated data");
            assert!(error.contains("duplicate node id"), "{error}");
            assert_eq!(format!("{state:?}"), before);
            assert!(Arc::ptr_eq(&mesh, &store.meshes[&result]));
            assert_eq!(store.iterations, iterations);
            assert_eq!(
                (
                    store.next_id,
                    store.iteration_seq,
                    store.undo_stack.len(),
                    store.redo_stack.len()
                ),
                counters
            );
            assert!(events.is_empty());
        }
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn archive_integrity_metrology_deviation_rejects_historical_mutation() {
    let (mut store, mut state, source, result) = archive_fixture();
    let before = store.meshes[&result].clone();
    let state_before = format!("{state:?}");
    let mut events = Vec::new();
    let error = handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::MetrologyCmd::ComputeDeviationMap {
            scan: result,
            reference: source,
        },
    )
    .expect_err("historical deviation must not be overwritten");
    assert!(error.contains("Archived variant"));
    assert!(Arc::ptr_eq(&before, &store.meshes[&result]));
    assert_eq!(format!("{state:?}"), state_before);
    assert!(events.is_empty());
    let path = std::env::temp_dir().join(format!(
        "archive-metrology-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    // Ordinary editable meshes still support the existing metrology algorithm.
    let editable = store.alloc_id();
    store.meshes.insert(editable, before.clone());
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::MetrologyCmd::ComputeDeviationMap {
            scan: editable,
            reference: source,
        },
    )
    .unwrap();
    assert_eq!(store.meshes[&editable].revision, before.revision + 1);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn archive_integrity_metrology_datum_rejects_historical_transform() {
    let (mut store, mut state, source, result) = archive_fixture();
    let before = format!("{state:?}");
    let mut events = Vec::new();
    let error = handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::MetrologyCmd::DatumAlign321 { target: result },
    )
    .unwrap_err();
    assert!(error.contains("Archived variant"));
    assert_eq!(format!("{state:?}"), before);
    assert!(events.is_empty());
    let error = handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::MetrologyCmd::DatumAlign321 { target: source },
    )
    .expect_err("an editable source still requires measured datums");
    assert!(error.contains("measured datum"));
    assert_eq!(format!("{state:?}"), before);
    assert!(events.is_empty());
}

#[test]
fn archive_integrity_failed_save_and_export_preserve_existing_destinations() {
    let (mut store, mut state, _, result) = archive_fixture();
    // Defense in depth: simulate a missed mutation route, not a forged archive.
    Arc::make_mut(store.meshes.get_mut(&result).unwrap()).positions[0][0] += 0.125;
    for portable in [false, true] {
        let path = std::env::temp_dir().join(format!(
            "archive-invalid-{portable}-{}.raptor-proj",
            std::process::id()
        ));
        std::fs::write(&path, b"existing destination must survive").unwrap();
        let before = format!("{state:?}");
        let mut events = Vec::new();
        let cmd = if portable {
            ProjectCmd::ExportPortable {
                out: path.clone(),
                extras: vec![],
            }
        } else {
            ProjectCmd::SaveProject(path.clone())
        };
        let error = handle_project_cmd(&mut store, &mut state, &mut events, cmd)
            .expect_err("inconsistent historical result must never be published");
        assert!(error.contains("digest mismatch"), "{error}");
        assert_eq!(
            std::fs::read(&path).unwrap(),
            b"existing destination must survive"
        );
        assert_eq!(format!("{state:?}"), before);
        assert!(events.is_empty());
        std::fs::remove_file(path).unwrap();
    }
}

fn plane(store: &mut SceneStore, state: &mut AppStateSnapshot) -> SceneNodeId {
    plane_with_ripple(store, state, 0.0)
}

fn plane_with_ripple(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    amplitude: f64,
) -> SceneNodeId {
    let pts: Vec<[f64; 3]> = (-12..=12)
        .flat_map(|x| {
            let z = 0.25 + if x % 3 == 0 { amplitude } else { -amplitude };
            (-12..=12).map(move |y| [x as f64, y as f64, z])
        })
        .collect();
    let mut vol = TsdfVolume::new(1.0);
    for _ in 0..5 {
        vol.integrate_points_world(&pts, &vec![[0.0, 0.0, 1.0]; pts.len()], None, None, 2.5)
            .unwrap();
    }
    let mesh = vol.extract_mesh(1.0);
    assert!(!mesh.indices.is_empty());
    let id = store.alloc_id();
    let positions = mesh.vertices;
    state.scene.push(SceneNode {
        id,
        name: "plane".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: positions.len(),
        triangle_count: 0,
        bounds_mm: compute_bounds(&positions),
        transform: identity_mat4(),
    });
    store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions,
            normals: mesh.normals,
            quality: Some(mesh.quality),
            ..Default::default()
        }),
    );
    store.volumes.insert(id, Arc::new(Mutex::new(vol)));
    id
}

fn goal(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    id: SceneNodeId,
) -> Result<(), String> {
    handle_mesh_cmd(
        store,
        state,
        &mut Vec::new(),
        MeshCmd::GoalMesh {
            source: id,
            goals: MeshGoals {
                edge_sharpness: 0.0,
                surface_smoothness: 0.0,
                roundness: 0.0,
                contour_closing: 0.0,
                simplification: 0.0,
                ..MeshGoals::BALANCED
            },
            topology: None,
            method: None,
        },
    )
}

#[test]
fn selection_region_coincident_points_keep_only_selected_observations() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let id = plane(&mut store, &mut state);
    let mut bindings = store.sources_for(id);
    let cloud = Arc::make_mut(store.clouds.get_mut(&id).unwrap());
    cloud.positions[0] = cloud.positions[1];
    bindings[0].owners[0] = cloud.positions[0];
    let expected = bindings[0].support[1..4].to_vec();
    store.merged_sources.insert(id, Arc::new(bindings));
    state.active_node = Some(id);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::SelectPoints {
            target: id,
            indices: vec![1, 2, 3],
            additive: false,
            deselect: false,
        },
    )
    .unwrap();
    let rev = store.clouds[&id].revision;
    store
        .extract_selection(&mut state, &mut events, id, 0, rev)
        .unwrap();
    assert_eq!(
        store.merged_sources[&state.active_node.unwrap()][0].support,
        expected
    );
    store.undo(&mut state, &mut events);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::DeleteSelectedPoints,
    )
    .unwrap();
    assert_eq!(
        store.merged_sources[&id][0].owners,
        store.clouds[&id].positions
    );
    assert!(!store.merged_sources[&id][0].support.contains(&expected[0]));
}

#[test]
fn selection_region_features_measurement_and_mesh_after_reopen() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let id = plane(&mut store, &mut state);
    state.active_node = Some(id);
    store.retain_original(&mut state, id, true);
    let initial = store.clouds[&id].clone();
    let indices: Vec<_> = initial
        .positions
        .iter()
        .enumerate()
        .filter_map(|(i, p)| (p[0] > 0.).then_some(i as u32))
        .collect();
    let count = indices.len();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::SelectPoints {
            target: id,
            indices,
            additive: false,
            deselect: false,
        },
    )
    .unwrap();
    let revision = store.clouds[&id].revision;
    store
        .extract_selection(&mut state, &mut events, id, 0, revision)
        .unwrap();
    let roi = state.active_node.unwrap();
    store
        .clone_original(&mut state, &mut events, roi, 0)
        .unwrap();
    let source = state.active_node.unwrap();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::DetectFeatures {
            source,
            project_epoch: 0,
        },
    )
    .unwrap();
    let path = std::env::temp_dir().join(format!("roi-feature-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(state.feature_maps[0].labels.len(), count);
    assert_eq!(state.feature_maps[0].source, source);
    assert!(Arc::ptr_eq(&store.clouds[&roi], &store.clouds[&source]));
    assert_eq!(store.merged_sources[&source][0].support.len(), count);
    handle_metrology_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::MetrologyCmd::FitPrimitive {
            target: source,
            kind: scan_api::PrimitiveKind::Plane,
        },
    )
    .unwrap();
    let recipe = scan_api::FeatureRecipe::new(&state.feature_maps[0]);
    let project_epoch = state.project_epoch;
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::FeatureMesh {
            recipe,
            project_epoch,
        },
    )
    .unwrap();
    assert!(state.mesh_report.as_ref().unwrap().used_retained_volume);
    let target = state.active_node.unwrap();
    let archived = store.meshes[&target].clone();
    assert!(archived.positions.iter().all(|p| p[0] > -2.));
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::RepairCopy {
            target,
            project_epoch,
        },
    )
    .unwrap();
    let editable = state.active_node.unwrap();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::SmoothMesh {
            target: editable,
            iterations: 1,
            lambda: 0.3,
        },
    )
    .unwrap();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::AnalyzeDeviation {
            mesh: editable,
            reference: source,
        },
    )
    .unwrap();
    assert!(
        store.meshes[&editable]
            .deviation_mm
            .as_ref()
            .unwrap()
            .iter()
            .any(|d| d.is_finite())
    );
    assert!(Arc::ptr_eq(&archived, &store.meshes[&target]));
    assert_eq!(store.clouds[&id].positions, initial.positions);
}

#[test]
fn selection_regions_merge_retains_both_sides_of_one_scan() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let id = plane(&mut store, &mut state);
    store.retain_original(&mut state, id, true);
    let mut parts = Vec::new();
    for sign in [-1., 1.] {
        state.active_node = Some(id);
        state.scene[0].visible = true;
        let indices = store.clouds[&id]
            .positions
            .iter()
            .enumerate()
            .filter_map(|(i, p)| (p[0] * sign > 5.).then_some(i as u32))
            .collect();
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::SelectPoints {
                target: id,
                indices,
                additive: false,
                deselect: false,
            },
        )
        .unwrap();
        let revision = store.clouds[&id].revision;
        store
            .extract_selection(&mut state, &mut events, id, 0, revision)
            .unwrap();
        parts.push(state.active_node.unwrap());
    }
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: parts,
            voxel_mm: 0.5,
        },
    )
    .unwrap();
    let joined = state.active_node.unwrap();
    assert_eq!(store.merged_sources[&joined].len(), 1);
    goal(&mut store, &mut state, joined).unwrap();
    let mesh = &store.meshes[&state.active_node.unwrap()];
    assert!(mesh.positions.iter().any(|p| p[0] < -7.));
    assert!(mesh.positions.iter().any(|p| p[0] > 7.));
    assert!(!mesh.positions.iter().any(|p| p[0].abs() < 2.));
}

#[test]
fn automatic_features_retained_source_and_undo() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let source = plane(&mut store, &mut state);
    let initial = sources::freeze_sources(&store.sources_for(source)).unwrap();
    let mut events = Vec::new();
    let project_epoch = state.project_epoch;
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::DetectFeatures {
            source,
            project_epoch,
        },
    )
    .unwrap();
    assert_eq!(state.feature_maps[0].regions.len(), 1);
    let recipe = scan_api::FeatureRecipe::new(&state.feature_maps[0]);
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::WithHoleLimit {
            max_perimeter_mm: 6.,
            command: Box::new(MeshCmd::FeatureMesh {
                recipe,
                project_epoch,
            }),
        },
    )
    .unwrap();
    assert_eq!(
        state
            .mesh_report
            .as_ref()
            .unwrap()
            .requested_recipe
            .unwrap()
            .hole_fill_max_perimeter_mm,
        6.
    );
    assert_eq!(
        state
            .mesh_report
            .as_ref()
            .unwrap()
            .effective_recipe
            .unwrap()
            .hole_fill_max_perimeter_mm,
        6.
    );
    assert!(state.mesh_report.as_ref().unwrap().used_retained_volume);
    assert_eq!(
        initial,
        sources::freeze_sources(&store.sources_for(source)).unwrap()
    );
    assert!(store.undo(&mut state, &mut events));
    assert!(state.feature_meshes.is_empty());
    assert!(store.redo(&mut state, &mut events));
    assert_eq!(state.feature_meshes[0].recipe, recipe);
    let path = std::env::temp_dir().join(format!(
        "retained-feature-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(state.feature_meshes[0].recipe, recipe);
    assert_eq!(
        state.archived_variants[0].result_node,
        state.feature_meshes[0].result
    );
}

#[test]
fn retained_goal_mesh_follows_repeated_rigid_alignment_and_cut() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = plane(&mut store, &mut state);
    let before = store.volumes[&id].lock().unwrap().extract_mesh(1.0);
    let a = Pose3 {
        r: [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        t: [100.0, 30.0, 50.0],
    };
    let b = Pose3 {
        t: [5.0, -7.0, 11.0],
        ..Pose3::identity()
    };
    for pose in [a, b] {
        apply_pose_to_node(&mut store, &mut state, &mut Vec::new(), id, &pose).unwrap();
    }
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::RemoveFloorPlane {
            target: id,
            plane_normal: [1.0, 0.0, 0.0],
            plane_d: -105.0,
            distance_mm: 0.1,
            remove_below: true,
        },
    )
    .unwrap();
    goal(&mut store, &mut state, id)
        .expect("aligned retained volume must still mesh after cutting");
    let out = &store.meshes[&state.active_node.unwrap()];
    assert!(state.mesh_report.as_ref().unwrap().used_retained_volume);
    assert!(
        out.positions
            .iter()
            .all(|p| p[0] > 103.0 && (p[1] - 22.75).abs() < 0.1 && (p[2] - 61.0).abs() < 14.0)
    );
    assert!(
        out.deviation_mm
            .as_ref()
            .unwrap()
            .iter()
            .all(|d| d.abs() < 0.1)
    );
    let after = store.volumes[&id].lock().unwrap().extract_mesh(1.0);
    assert_eq!(before.vertices, after.vertices);
    assert_eq!(before.stats, after.stats);
}

#[test]
fn multiscan_alignment_is_atomic_when_last_scan_has_no_markers() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    let c = plane(&mut store, &mut state);
    let markers = |dx: f32| {
        [
            [0., 0., 0.],
            [35., 4., 2.],
            [12., 48., -5.],
            [62., 55., 18.],
        ]
        .into_iter()
        .map(|[x, y, z]| scan_api::DetectedMarker {
            position_mm: [x + dx, y, z],
            image_uv: [0.; 2],
            normal: [0., 0., 1.],
            curvature: [0.; 3],
            distance_mm: 300.,
            diameter_mm: 6.,
            visible: true,
        })
        .collect::<Vec<_>>()
    };
    Arc::make_mut(store.clouds.get_mut(&a).unwrap()).markers = markers(0.);
    Arc::make_mut(store.clouds.get_mut(&b).unwrap()).markers = markers(40.);
    state.scene.iter_mut().find(|n| n.id == b).unwrap().visible = false;
    let before = store.clouds[&b].clone();
    let align = || EditCmd::AlignScans {
        sources: vec![a, b, c],
        method: scan_api::AlignMethod::MarkerBased,
    };
    let error = handle_edit_cmd(&mut store, &mut state, &mut events, align()).unwrap_err();
    assert!(error.contains(">= 3 markers"), "{error}");
    assert!(
        Arc::ptr_eq(&before, &store.clouds[&b]),
        "partial alignment changed B"
    );
    assert!(!state.scene.iter().find(|n| n.id == b).unwrap().visible);
    assert!(store.volume_poses.is_empty() && events.is_empty() && !state.can_undo);

    Arc::make_mut(store.clouds.get_mut(&c).unwrap()).markers = markers(80.);
    for duplicate in [a, b] {
        let repeated = EditCmd::AlignScans {
            sources: vec![a, b, duplicate],
            method: scan_api::AlignMethod::MarkerBased,
        };
        assert!(handle_edit_cmd(&mut store, &mut state, &mut events, repeated).is_err());
        assert!(Arc::ptr_eq(&before, &store.clouds[&b]));
        assert!(store.volume_poses.is_empty() && events.is_empty() && !state.can_undo);
    }
    handle_edit_cmd(&mut store, &mut state, &mut events, align()).unwrap();
    assert_ne!(before.positions, store.clouds[&b].positions);
    assert!(store.volume_poses.contains_key(&c));
    assert!(store.undo(&mut state, &mut events));
    assert!(Arc::ptr_eq(&before, &store.clouds[&b]));
    assert!(store.volume_poses.is_empty() && !state.can_undo);
}

#[test]
fn merge_preserves_relative_evidence_without_weighting_color() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    for (id, q, z, color) in [(a, 0.9, 0.1, 0), (b, 0.1, 0.4, 200)] {
        let cloud = Arc::make_mut(store.clouds.get_mut(&id).unwrap());
        for p in &mut cloud.positions {
            p[2] = z;
        }
        cloud.quality.as_mut().unwrap().fill(q);
        cloud.colors_rgba = vec![[color, color, color, 255]; cloud.positions.len()];
    }
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 1.,
        },
    )
    .unwrap();
    let cloud = &store.clouds[&state.active_node.unwrap()];
    assert!(cloud.positions.iter().all(|p| (p[2] - 0.13).abs() < 1e-5));
    assert!(
        cloud
            .quality
            .as_ref()
            .unwrap()
            .iter()
            .all(|&q| q <= 0.9 && q > 0.)
    );
    assert!(cloud.colors_rgba.iter().all(|c| c[0] == 100));
}

#[test]
fn merging_keeps_retained_quality_and_premerge_cuts() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    for id in [a, b] {
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            EditCmd::RemoveFloorPlane {
                target: id,
                plane_normal: [1.0, 0.0, 0.0],
                plane_d: 0.0,
                distance_mm: 0.1,
                remove_below: true,
            },
        )
        .unwrap();
    }
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 4.0,
        },
    )
    .unwrap();
    let merged = state.active_node.unwrap();
    goal(&mut store, &mut state, merged).unwrap();
    assert!(
        state.mesh_report.as_ref().unwrap().used_retained_volume,
        "merging must not discard scan-time quality/history"
    );
    assert_eq!(state.mesh_report.as_ref().unwrap().voxel_mm, 1.0);
    assert!(
        store.meshes[&state.active_node.unwrap()]
            .positions
            .iter()
            .all(|p| p[0] > -2.0)
    );
}

#[test]
fn project_roundtrip_preserves_original_tsdf_sources_in_fresh_store() {
    use scan_api::ProjectCmd;
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut Vec::new(),
        b,
        &Pose3 {
            t: [20.0, 0.0, 0.0],
            ..Pose3::identity()
        },
    )
    .unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 3.0,
        },
    )
    .unwrap();
    let merged = state.active_node.unwrap();
    let before = store.sources_for(merged);
    let path = std::env::temp_dir().join(format!(
        "tsdf-source-roundtrip-{}.raptor-proj",
        std::process::id()
    ));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    let after = fresh.sources_for(merged);
    assert_eq!(
        after.len(),
        before.len(),
        "project must retain source provenance, not just extracted points"
    );
    for (a, b) in before.iter().zip(&after) {
        assert_eq!(a.pose, b.pose);
        assert_eq!(a.support, b.support);
        assert_eq!(a.owners, b.owners);
        assert_eq!(a.origin, b.origin);
        let a = a.volume.lock().unwrap().extract_mesh(1.0);
        let b = b.volume.lock().unwrap().extract_mesh(1.0);
        assert_eq!(a.vertices, b.vertices);
        assert_eq!(a.stats, b.stats);
    }
    assert_eq!(store.clouds[&a].quality, fresh.clouds[&a].quality);
    goal(&mut fresh, &mut opened, merged).unwrap();
    assert!(opened.mesh_report.as_ref().unwrap().used_retained_volume);
}

#[test]
fn undo_redo_restore_source_pose_merge_and_support() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::AlignToCoordSystem {
            target: a,
            action: scan_api::CoordAlignAction::CenterOnYAxis,
        },
    )
    .unwrap();
    assert!(store.undo(&mut state, &mut events));
    assert_eq!(
        store.sources_for(a)[0].pose,
        Pose3::identity(),
        "undo must restore fusion-to-scene pose"
    );
    assert!(store.redo(&mut state, &mut events));
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.0,
        },
    )
    .unwrap();
    let merged = state.active_node.unwrap();
    let before = store.sources_for(merged)[0].support.len();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::RemoveFloorPlane {
            target: merged,
            plane_normal: [1.0, 0.0, 0.0],
            plane_d: 0.0,
            distance_mm: 0.1,
            remove_below: true,
        },
    )
    .unwrap();
    let after = store.sources_for(merged)[0].support.len();
    assert!(after < before);
    assert!(store.undo(&mut state, &mut events));
    assert_eq!(store.sources_for(merged)[0].support.len(), before);
    assert!(store.redo(&mut state, &mut events));
    assert_eq!(store.sources_for(merged)[0].support.len(), after);
    store.undo(&mut state, &mut events);
    store.undo(&mut state, &mut events);
    assert!(store.sources_for(merged).is_empty());
    store.redo(&mut state, &mut events);
    assert_eq!(store.sources_for(merged).len(), 2);
}

#[test]
fn new_and_open_clear_all_old_fusion_state() {
    use scan_api::ProjectCmd;
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut Vec::new(),
        a,
        &Pose3 {
            t: [10.0, 0.0, 0.0],
            ..Pose3::identity()
        },
    )
    .unwrap();
    let path = std::env::temp_dir().join(format!(
        "empty-tsdf-project-{}.raptor-proj",
        std::process::id()
    ));
    let mut bytes = Vec::new();
    scan_io::project::RaptorProject::default()
        .save(&mut bytes)
        .unwrap();
    std::fs::write(&path, bytes).unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(
        store.volumes.is_empty(),
        "open must not leave stale volumes keyed by reused node IDs"
    );
    assert!(store.volume_poses.is_empty());
    assert!(store.merged_sources.is_empty());
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.0,
        },
    )
    .unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::NewProject,
    )
    .unwrap();
    assert!(store.volumes.is_empty());
    assert!(store.volume_poses.is_empty());
    assert!(store.merged_sources.is_empty());
    assert!(!state.can_undo && !state.can_redo);
}

#[test]
fn mixed_imported_merge_reports_missing_scan_history() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    store.volumes.remove(&b);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.0,
        },
    )
    .unwrap();
    let id = state.active_node.unwrap();
    goal(&mut store, &mut state, id).unwrap();
    assert!(
        !state.mesh_report.as_ref().unwrap().used_retained_volume,
        "a mixed merge must not claim full scan-time history"
    );
    let sources = store.sources_for(id);
    assert!(Arc::ptr_eq(&sources[0].volume, &store.volumes[&a]));
    assert!(!sources[1].original);
}

#[test]
fn overlapping_sources_extract_one_surface_without_orphan_vertices() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut Vec::new(),
        b,
        &Pose3 {
            t: [0.0, 0.0, 0.15],
            ..Default::default()
        },
    )
    .unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.0,
        },
    )
    .unwrap();
    let sources = store.sources_for(state.active_node.unwrap());
    let (mesh, _) = sources::extract_sources(
        &sources,
        &MeshGoals::BALANCED,
        scan_slam::MeshTopology::Triangles,
        None,
    );
    let z: Vec<_> = mesh
        .vertices
        .iter()
        .filter(|p| p[0].abs() < 8.0 && p[1].abs() < 8.0)
        .map(|p| p[2])
        .collect();
    assert!(!z.is_empty());
    assert!(
        z.iter().all(|v| (*v - 0.325).abs() < 0.02),
        "overlapping scan grids must form one confidence-weighted surface, not two sheets: {:?}",
        compute_bounds(&mesh.vertices)
    );
    let used: std::collections::HashSet<_> = mesh
        .indices
        .iter()
        .flatten()
        .copied()
        .chain(mesh.quads.iter().flatten().copied())
        .collect();
    assert_eq!(
        used.len(),
        mesh.vertices.len(),
        "no unreferenced duplicate source vertices"
    );
    assert_eq!(mesh.vertices.len(), mesh.stats.len());
    assert!(
        mesh.stats.iter().all(|s| s.obs_frames <= 5.0),
        "resampling must not fabricate extra observation frames"
    );
}

#[test]
fn transformed_overlapping_fields_keep_original_bytes_and_quad_seams() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    let originals: Vec<_> = [a, b]
        .iter()
        .map(|id| {
            let mut bytes = Vec::new();
            store.volumes[id]
                .lock()
                .unwrap()
                .write_snapshot(&mut bytes)
                .unwrap();
            bytes
        })
        .collect();
    let theta = 0.37_f64;
    let pose = Pose3 {
        r: [
            [theta.cos(), -theta.sin(), 0.0],
            [theta.sin(), theta.cos(), 0.0],
            [0.0, 0.0, 1.0],
        ],
        t: [2.3, -1.8, 0.15],
    };
    apply_pose_to_node(&mut store, &mut state, &mut Vec::new(), b, &pose).unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.5,
        },
    )
    .unwrap();
    let sources = store.sources_for(state.active_node.unwrap());
    let (mesh, _) = sources::extract_sources(
        &sources,
        &MeshGoals::BALANCED,
        scan_slam::MeshTopology::Quads,
        Some(scan_api::ReconstructionMethod::SurfaceNets),
    );
    let interior: Vec<_> = mesh
        .vertices
        .iter()
        .filter(|p| p[0].abs() < 5.0 && p[1].abs() < 5.0)
        .collect();
    assert!(interior.len() > 20);
    assert!(interior.iter().all(|p| (p[2] - 0.325).abs() < 0.02));
    let used: std::collections::HashSet<_> = mesh.quads.iter().flatten().copied().collect();
    assert_eq!(used.len(), mesh.vertices.len());
    let mut edges = std::collections::HashMap::new();
    for q in &mesh.quads {
        for k in 0..4 {
            let mut e = [q[k], q[(k + 1) % 4]];
            e.sort_unstable();
            *edges.entry(e).or_insert(0) += 1;
        }
    }
    for (edge, count) in edges {
        let p = mesh.vertices[edge[0] as usize];
        let q = mesh.vertices[edge[1] as usize];
        if [p, q].iter().all(|p| p[0].abs() < 5.0 && p[1].abs() < 5.0) {
            assert_eq!(count, 2, "no internal overlapping seam or hole");
        }
    }
    for (id, before) in [a, b].iter().zip(originals) {
        let mut bytes = Vec::new();
        store.volumes[id]
            .lock()
            .unwrap()
            .write_snapshot(&mut bytes)
            .unwrap();
        assert_eq!(bytes, before);
    }
}

#[test]
fn nested_merge_roundtrip_cut_and_delete_keep_sources_independent() {
    use scan_api::ProjectCmd;
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    let c = plane(&mut store, &mut state);
    for (id, x) in [(a, -30.0), (b, 30.0), (c, 60.0)] {
        apply_pose_to_node(
            &mut store,
            &mut state,
            &mut events,
            id,
            &Pose3 {
                t: [x, 0.0, 0.0],
                ..Default::default()
            },
        )
        .unwrap();
    }
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 3.0,
        },
    )
    .unwrap();
    let first = state.active_node.unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![first, c],
            voxel_mm: 4.0,
        },
    )
    .unwrap();
    let merged = state.active_node.unwrap();
    for id in [a, b, c, first] {
        store.delete_node(id, &mut state, &mut events);
    }
    assert_eq!(store.sources_for(merged).len(), 3);
    let path = std::env::temp_dir().join(format!("nested-tsdf-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    handle_edit_cmd(
        &mut fresh,
        &mut opened,
        &mut events,
        EditCmd::RemoveFloorPlane {
            target: merged,
            plane_normal: [1.0, 0.0, 0.0],
            plane_d: 0.0,
            distance_mm: 0.1,
            remove_below: true,
        },
    )
    .unwrap();
    assert_eq!(
        fresh
            .sources_for(merged)
            .iter()
            .filter(|s| s.support.is_empty())
            .count(),
        1
    );
    goal(&mut fresh, &mut opened, merged).unwrap();
    assert!(
        fresh.meshes[&opened.active_node.unwrap()]
            .positions
            .iter()
            .all(|p| p[0] > 10.0),
        "fully deleted source must not reappear"
    );
    let created_result = opened.active_node.unwrap();
    assert!(fresh.undo(&mut opened, &mut events));
    assert!(
        !fresh.meshes.contains_key(&created_result),
        "first Undo removes GoalMesh atomically"
    );
    assert_eq!(
        fresh
            .sources_for(merged)
            .iter()
            .filter(|s| s.support.is_empty())
            .count(),
        1,
        "creation Undo must not undo the preceding crop"
    );
    assert!(fresh.undo(&mut opened, &mut events));
    assert!(
        fresh
            .sources_for(merged)
            .iter()
            .all(|s| !s.support.is_empty())
    );
    fresh.delete_node(merged, &mut opened, &mut events);
    assert!(fresh.sources_for(merged).is_empty());
    fresh.undo(&mut opened, &mut events);
    assert_eq!(fresh.sources_for(merged).len(), 3);
    fresh.redo(&mut opened, &mut events);
    assert!(fresh.sources_for(merged).is_empty());
}

#[test]
fn deviation_uses_inverse_reference_pose_and_preserves_nonzero_distance() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let id = plane(&mut store, &mut state);
    let expected = store.volumes[&id]
        .lock()
        .unwrap()
        .sample_world_signed_mm([0.0, 0.0, 0.75])
        .unwrap();
    assert!(
        expected.abs() > 0.3,
        "fixture must measure a nonzero original-field distance"
    );
    let pose = Pose3 {
        r: [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        t: [100.0, 30.0, 50.0],
    };
    apply_pose_to_node(&mut store, &mut state, &mut events, id, &pose).unwrap();
    let mesh = store.alloc_id();
    let query = pose.transform_point([0.0, 0.0, 0.75]).map(|v| v as f32);
    store.meshes.insert(
        mesh,
        Arc::new(MeshBuffer {
            positions: vec![query, [10000.0; 3]],
            normals: vec![[0.0, -1.0, 0.0]; 2],
            ..Default::default()
        }),
    );
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::AnalyzeDeviation {
            mesh,
            reference: id,
        },
    )
    .unwrap();
    let d = store.meshes[&mesh].deviation_mm.as_ref().unwrap();
    assert!(
        (d[0] - expected).abs() < 1e-4,
        "known original-field offset must not become zero: {d:?}"
    );
    assert!(
        d[1].is_nan(),
        "unobserved reference is unknown, not zero deviation"
    );
}

fn assert_pose_conflict(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    origin: SceneNodeId,
    inputs: [SceneNodeId; 2],
) {
    let mut events = Vec::new();
    let scene = |s: &AppStateSnapshot| {
        s.scene
            .iter()
            .map(|n| (n.id, n.visible))
            .collect::<Vec<_>>()
    };
    let before = scene(state);
    let active = state.active_node;
    let counts = |s: &SceneStore| {
        (
            s.next_id,
            s.clouds.len(),
            s.merged_sources.len(),
            s.originals.len(),
            s.undo_stack.len(),
            s.redo_stack.len(),
        )
    };
    let previous = counts(store);
    for command in [
        EditCmd::MergeScans {
            sources: inputs.to_vec(),
            voxel_mm: 1.0,
        },
        EditCmd::MergeCloudInputs {
            project_epoch: state.project_epoch,
            sources: inputs
                .iter()
                .map(|&id| (id, store.clouds[&id].revision))
                .collect(),
            voxel_mm: 1.0,
        },
    ] {
        let err = handle_edit_cmd(store, state, &mut events, command).unwrap_err();
        assert!(
            err.contains(&format!("Messung #{}", origin.0))
                && inputs.iter().all(|id| err.contains(&format!("#{}", id.0)))
                && err.contains("unterschiedliche Posen")
                && err.contains("nur eine Variante"),
            "{err}"
        );
    }
    assert!(events.is_empty());
    assert_eq!(counts(store), previous);
    assert_eq!(state.active_node, active);
    assert_eq!(scene(state), before);
}

#[test]
fn merge_rejects_conflicting_poses_of_direct_clone_atomically() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    store.retain_original(&mut state, a, true);
    store.clone_original(&mut state, &mut events, a, 0).unwrap();
    let branch = state.active_node.unwrap();
    assert!(!state.scene[0].visible);
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut events,
        branch,
        &Pose3 {
            t: [2.0, 0.0, 0.0],
            ..Default::default()
        },
    )
    .unwrap();
    assert_pose_conflict(&mut store, &mut state, a, [branch, a]);
}

#[test]
fn merge_rejects_conflicting_poses_in_nested_sources_after_reload() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    let c = plane(&mut store, &mut state);
    let mut branches = Vec::new();
    for other in [b, c] {
        handle_edit_cmd(
            &mut store,
            &mut state,
            &mut events,
            EditCmd::MergeScans {
                sources: vec![a, other, a],
                voxel_mm: 1.0,
            },
        )
        .unwrap();
        let branch = state.active_node.unwrap();
        assert_eq!(store.sources_for(branch).len(), 2);
        branches.push(branch);
    }
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut events,
        branches[1],
        &Pose3 {
            r: [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]],
            ..Default::default()
        },
    )
    .unwrap();
    store.delete_node(a, &mut state, &mut events);
    let path = std::env::temp_dir().join(format!("merge-pose-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert_pose_conflict(&mut fresh, &mut opened, a, [branches[0], branches[1]]);
}

#[test]
fn merge_rejects_conflicting_poses_of_smoothed_descendant() {
    use scan_api::FusionAction;
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let source = plane_with_ripple(&mut store, &mut state, 0.07);
    state.active_node = Some(source);
    let smooth = |action| MeshCmd::SmoothFusion {
        source,
        project_epoch: 0,
        recipe: Default::default(),
        action,
    };
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        smooth(FusionAction::Preview),
    )
    .unwrap();
    let rev = state.smoothing_preview.as_ref().unwrap().cloud.revision;
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        smooth(FusionAction::Apply(rev)),
    )
    .unwrap();
    let copy = state.active_node.unwrap();
    apply_pose_to_node(
        &mut store,
        &mut state,
        &mut events,
        copy,
        &Pose3 {
            t: [0., 0., 1.],
            ..Default::default()
        },
    )
    .unwrap();
    assert_pose_conflict(&mut store, &mut state, source, [source, copy]);
}

#[test]
fn nested_merge_does_not_count_original_observations_twice() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 2.0,
        },
    )
    .unwrap();
    let first = state.active_node.unwrap();
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![first, a],
            voxel_mm: 3.0,
        },
    )
    .unwrap();
    let sources = store.sources_for(state.active_node.unwrap());
    assert_eq!(
        sources.len(),
        2,
        "one fusion history must not be weighted twice through nested merge aliases"
    );
}

#[test]
fn t7_t13_multiple_goal_iterations_persist_without_loss() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = plane(&mut store, &mut state);
    let mut original = Vec::new();
    store.volumes[&id]
        .lock()
        .unwrap()
        .write_snapshot(&mut original)
        .unwrap();

    // Two goal-directed reconstructions from the SAME source with different goals.
    for goals in [
        MeshGoals {
            edge_sharpness: 0.9,
            surface_smoothness: 0.2,
            ..MeshGoals::BALANCED
        },
        MeshGoals {
            edge_sharpness: 0.2,
            surface_smoothness: 0.9,
            roundness: 0.8,
            ..MeshGoals::BALANCED
        },
    ] {
        handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut Vec::new(),
            MeshCmd::GoalMesh {
                source: id,
                goals,
                topology: None,
                method: None,
            },
        )
        .unwrap();
    }
    let mut iters: Vec<_> = store.iterations.values().flatten().cloned().collect();
    iters.sort_by_key(|i| i.id);
    assert_eq!(iters.len(), 2);
    assert!(iters.iter().all(|i| {
        i.detail
            .as_ref()
            .is_some_and(|d| d.result_node_id != id.0 && d.source_node_id == id.0)
    }));
    assert_ne!(iters[0].id, iters[1].id, "iteration ids must be unique");
    assert_ne!(iters[0].goals[0], iters[1].goals[0]);
    assert!(iters[1].created_us >= iters[0].created_us);

    // Save + reload: both iterations survive verbatim.
    let dir = std::env::temp_dir().join(format!("raptor-t7-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("t7.raptor-proj");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut Vec::new(),
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    let mut restored: Vec<_> = fresh.iterations.values().flatten().cloned().collect();
    restored.sort_by_key(|i| i.id);
    assert_eq!(restored.len(), 2, "previous iterations must be preserved");
    for (a, b) in iters.iter().zip(&restored) {
        assert_eq!(a, b, "iteration records must roundtrip verbatim");
    }
    assert!(fresh.iteration_seq >= restored.last().unwrap().id);

    // The original scan volume is still bit-identical after two reconstructions.
    let mut after = Vec::new();
    store.volumes[&id]
        .lock()
        .unwrap()
        .write_snapshot(&mut after)
        .unwrap();
    assert_eq!(original, after);
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn t11_portable_export_bundles_project_raw_and_derived() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = plane(&mut store, &mut state);
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        MeshCmd::GoalMesh {
            source: id,
            goals: MeshGoals::BALANCED,
            topology: None,
            method: None,
        },
    )
    .unwrap();

    // Synthetic side files: a sealed raw recording and a derived-data file.
    let dir = std::env::temp_dir().join(format!("raptor-t11-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let raw_path = dir.join("scan_01.raptor-raw");
    {
        let recorder = TsdfVolume::new(1.0);
        let _ = recorder; // volume is not the file; build raw below
        let mut buf = Vec::new();
        {
            use std::io::Write;
            let mut w = scan_io::raw_recording::RawWriter::create(&mut buf).unwrap();
            w.write_record(&scan_io::raw_recording::RawRecord {
                kind: scan_io::raw_recording::StreamKind::Imu,
                width: 0,
                height: 0,
                fourcc: 0,
                sequence: 1,
                timestamp_us: 9,
                payload: vec![1, 2, 3],
            })
            .unwrap();
            w.write_end_record(10).unwrap();
        }
        std::fs::write(&raw_path, &buf).unwrap();
    }
    let derv_path = dir.join("scan_01.raptor-derv");
    {
        let raw_ref = scan_io::derived::RawReference {
            name: "scan_01.raptor-raw".into(),
            size_bytes: std::fs::metadata(&raw_path).unwrap().len(),
            crc32: scan_io::derived::crc32(&std::fs::read(&raw_path).unwrap()),
        };
        let mut cursor = std::io::Cursor::new(Vec::new());
        {
            let mut w = scan_io::derived::DerivedWriter::create(&mut cursor, &raw_ref).unwrap();
            w.write_record(&scan_io::derived::DerivedRecord::Frame(
                scan_io::derived::FrameDerived {
                    frame_seq: 1,
                    timestamp_us: 5,
                    pose: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                    tracking_quality: 0.9,
                    points: vec![[1.0, 2.0, 3.0]],
                    sigmas_mm: vec![0.02],
                    normals: vec![[0.0, 0.0, 1.0]],
                },
            ))
            .unwrap();
            w.finish().unwrap();
        }
        std::fs::write(&derv_path, cursor.into_inner()).unwrap();
    }

    // A surviving result owns its archive even without the original source node.
    store.delete_node(id, &mut state, &mut Vec::new());
    assert!(state.mesh_report.is_some());
    let out = dir.join("portable.raptor-archive");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut Vec::new(),
        ProjectCmd::ExportPortable {
            out: out.clone(),
            extras: vec![raw_path.clone(), derv_path.clone()],
        },
    )
    .unwrap();

    // Relocate the actual ARCHIVE and exercise production import, not only an extracted entry.
    let relocated = dir.join("relocated");
    std::fs::create_dir_all(&relocated).unwrap();
    let archive_path = relocated.join("moved.raptor-archive");
    std::fs::copy(&out, &archive_path).unwrap();
    let mut portable_store = SceneStore::new();
    let mut portable_state = AppStateSnapshot::default();
    handle_project_cmd(
        &mut portable_store,
        &mut portable_state,
        &mut Vec::new(),
        ProjectCmd::OpenProject(archive_path),
    )
    .unwrap();
    assert_eq!(portable_state.archived_variants, state.archived_variants);
    assert_eq!(
        portable_state.selected_archive_detail,
        state.selected_archive_detail
    );
    assert_eq!(portable_state.mesh_report_node, state.mesh_report_node);
    assert_eq!(
        super::mesh::archive_codec::report(portable_state.mesh_report.as_ref().unwrap()),
        super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap())
    );
    assert_eq!(portable_store.capture_dependencies.len(), 2);
    for dependency in &portable_store.capture_dependencies {
        let expected = match dependency.kind {
            scan_io::archive::ArchiveEntryKind::RawRecording => std::fs::read(&raw_path).unwrap(),
            scan_io::archive::ArchiveEntryKind::Derived => std::fs::read(&derv_path).unwrap(),
            _ => panic!("unexpected dependency"),
        };
        let resolved = std::path::Path::new(&dependency.path);
        assert!(resolved.starts_with(&relocated));
        assert_eq!(std::fs::read(resolved).unwrap(), expected);
    }
    let entries = scan_io::archive::import_archive(&out).unwrap();
    assert_eq!(entries.len(), 3);
    assert_eq!(entries[0].kind, scan_io::archive::ArchiveEntryKind::Project);
    assert_eq!(
        entries[1].kind,
        scan_io::archive::ArchiveEntryKind::RawRecording
    );
    assert_eq!(entries[2].kind, scan_io::archive::ArchiveEntryKind::Derived);
    assert_eq!(entries[1].data, std::fs::read(&raw_path).unwrap());
    assert_eq!(entries[2].data, std::fs::read(&derv_path).unwrap());
    // The project entry is a loadable project containing the iteration history.
    let proj_path = dir.join("extracted.raptor-proj");
    std::fs::write(&proj_path, &entries[0].data).unwrap();
    let mut fresh = SceneStore::new();
    let mut opened = AppStateSnapshot::default();
    handle_project_cmd(
        &mut fresh,
        &mut opened,
        &mut Vec::new(),
        ProjectCmd::OpenProject(proj_path.clone()),
    )
    .unwrap();
    let restored = fresh
        .iterations
        .values()
        .flatten()
        .find(|iteration| {
            iteration
                .detail
                .as_ref()
                .is_some_and(|detail| detail.source_node_id == id.0)
        })
        .expect("GoalMesh result-owned iteration restored");
    let detail = restored
        .detail
        .as_ref()
        .expect("retained GoalMesh archive detail");
    assert_eq!(detail.source_node_id, id.0);
    let actual = super::mesh::archive_codec::report(state.mesh_report.as_ref().unwrap());
    let decoded = scan_io::variant_codec::Report::decode(&detail.report).unwrap();
    assert_eq!(
        decoded, actual,
        "Save/Open must retain the actual executed API report"
    );
    let roundtrip_api = super::mesh::archive_codec::report_api(&decoded).unwrap();
    assert_eq!(super::mesh::archive_codec::report(&roundtrip_api), actual);
    let params = scan_io::variant_codec::Parameters::decode(&detail.parameters).unwrap();
    assert_eq!(Some(params.requested.clone()), actual.requested_recipe);
    assert_eq!(Some(params.effective.clone()), actual.effective_recipe);
    assert!(params.requested_repair.artifact_extra_iterations > 0);
    assert!(!params.repair_attempts.is_empty());
    assert_eq!(
        params.deviation_policy.0, 0,
        "legacy approximate TSDF sampler, not strict observation"
    );
    assert!(params.safety_budget_mm > 0.0);
    assert!(
        fresh
            .meshes
            .contains_key(&SceneNodeId(detail.result_node_id))
    );
    // A genuinely different finite mesh with the original result identity must
    // be rejected before *any* existing scene/store/event state is replaced.
    let mut corrupted = scan_io::project::RaptorProject::load(entries[0].data.as_slice()).unwrap();
    let result_node = corrupted
        .nodes
        .iter_mut()
        .find(|n| n.id == detail.result_node_id)
        .unwrap();
    result_node.positions[0][0] += 0.125;
    let result_id = SceneNodeId(result_node.id);
    let mut bytes = Vec::new();
    corrupted.save(&mut bytes).unwrap();
    std::fs::write(&proj_path, bytes).unwrap();
    let scene_before = format!("{:?}", opened.scene);
    let mesh_before = fresh.meshes[&SceneNodeId(detail.result_node_id)].clone();
    let seq_before = fresh.iteration_seq;
    let mut events = Vec::new();
    assert!(
        handle_project_cmd(
            &mut fresh,
            &mut opened,
            &mut events,
            ProjectCmd::OpenProject(proj_path.clone())
        )
        .is_err(),
        "result-mesh digest mismatch accepted"
    );
    assert_eq!(format!("{:?}", opened.scene), scene_before);
    assert!(Arc::ptr_eq(&mesh_before, &fresh.meshes[&result_id]));
    assert_eq!(fresh.iteration_seq, seq_before);
    assert!(events.is_empty());
    let mut report_corrupt = entries[0].data.clone();
    let report_start = report_corrupt
        .windows(b"RAPTVARRPT2".len())
        .position(|w| w == b"RAPTVARRPT2")
        .unwrap();
    report_corrupt[report_start + b"RAPTVARRPT2".len()] ^= 1;
    std::fs::write(&proj_path, report_corrupt).unwrap();
    assert!(
        handle_project_cmd(
            &mut fresh,
            &mut opened,
            &mut events,
            ProjectCmd::OpenProject(proj_path.clone())
        )
        .is_err(),
        "corrupt report accepted"
    );
    assert_eq!(format!("{:?}", opened.scene), scene_before);
    assert!(Arc::ptr_eq(&mesh_before, &fresh.meshes[&result_id]));
    assert_eq!(fresh.iteration_seq, seq_before);
    assert!(events.is_empty());
    std::fs::remove_dir_all(&dir).unwrap();
}
