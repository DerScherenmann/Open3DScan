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

#[test]
fn revise_orientation_replays_plane_and_volume_after_open() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = vec![];
    let id = plane(&mut store, &mut state);
    store.retain_original(&mut state, id, true);
    let original = store.clouds[&id].clone();
    let action = scan_api::CoordAlignAction::Transform {
        rot_deg: [0., 0., 90.],
        translate_mm: [3., 0., 0.],
    };
    for cmd in [
        EditCmd::AlignToCoordSystem { target: id, action },
        EditCmd::RemoveFloorPlane {
            target: id,
            plane_normal: [1., 0., 0.],
            plane_d: 0.,
            distance_mm: 0.1,
            remove_below: true,
        },
    ] {
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    }
    assert_eq!(state.cuts.len(), 1);
    assert_eq!(state.cuts[0].steps.len(), 2);
    let path = std::env::temp_dir().join(format!("orientation-{}.raptor-proj", std::process::id()));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    state.cuts.clear();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    let _ = std::fs::remove_file(path);
    let history = state.cuts[0].clone();
    let mut step = history.steps[0].clone();
    step.enabled = false;
    let cmd = EditCmd::ReviseCut {
        epoch: state.project_epoch,
        history,
        index: 0,
        step,
    };
    handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    let expected: Vec<_> = original
        .positions
        .iter()
        .copied()
        .filter(|p| p[0] > 0.1)
        .collect();
    assert_eq!(store.clouds[&id].positions, expected);
    let fields = store.shared_sources(id);
    assert_eq!(fields.len(), 1);
    assert_eq!(fields[0].owners, expected);
    assert_eq!(fields[0].support, expected);
    let p = fields[0].pose.transform_point([1., 2., 3.]);
    assert!(
        p.into_iter()
            .zip([1., 2., 3.])
            .all(|(a, b)| (a - b).abs() < 1e-5)
    );
    for (index, enabled) in [(1, false), (0, true)] {
        let history = state.cuts[0].clone();
        let mut step = history.steps[index].clone();
        step.enabled = enabled;
        let cmd = EditCmd::ReviseCut {
            epoch: state.project_epoch,
            history,
            index,
            step,
        };
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    }
    let restored = store.shared_sources(id);
    assert_eq!(restored[0].support, original.positions);
    assert_eq!(restored[0].owners, store.clouds[&id].positions);
    assert_ne!(restored[0].owners, original.positions);
    for (&point, &owner) in restored[0].support.iter().zip(&restored[0].owners) {
        assert_eq!(
            restored[0]
                .pose
                .transform_point(point.map(f64::from))
                .map(|v| v as f32),
            owner
        );
    }
}

#[test]
fn auto_registration_rejects_tiny_overlap_even_with_zero_plane_error() {
    for reverse in [false, true] {
        let mut store = SceneStore::new();
        let mut state = AppStateSnapshot::default();
        let mut events = vec![];
        let a = plane(&mut store, &mut state);
        let b = plane(&mut store, &mut state);
        let c = plane(&mut store, &mut state);
        let cloud = Arc::make_mut(store.clouds.get_mut(&c).unwrap());
        let count = cloud.positions.len();
        for p in &mut cloud.positions[count / 20..] {
            p[0] += 150.;
        }
        let before = [a, b, c].map(|id| store.clouds[&id].clone());
        let sources = if reverse { vec![c, b] } else { vec![a, b, c] };
        let cmd = EditCmd::AlignScans {
            sources,
            method: scan_api::AlignMethod::AutoFeature,
        };
        let err = handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap_err();
        assert!(err.contains("Pair Align") && err.contains('%'), "{err}");
        for (id, old) in [a, b, c].into_iter().zip(before) {
            assert!(Arc::ptr_eq(&old, &store.clouds[&id]));
        }
        assert!(events.is_empty() && !state.can_undo);
    }
}

#[test]
fn auto_registration_reports_both_directions_for_matching_clouds() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let a = plane_with_ripple(&mut store, &mut state, 0.3);
    let b = plane_with_ripple(&mut store, &mut state, 0.3);
    store.retain_original(&mut state, b, true);
    let cmd = EditCmd::AlignScans {
        sources: vec![a, b],
        method: scan_api::AlignMethod::GlobalBundleRefine,
    };
    handle_edit_cmd(&mut store, &mut state, &mut vec![], cmd).unwrap();
    assert!(state.logs.iter().any(|entry| entry.message.contains("100.0% / 100.0%")));
    assert_eq!(state.cuts.len(), 1);
    let fit = state.cuts[0].steps[0].registration.as_ref().unwrap();
    assert_eq!(fit.reference, a);
    assert_eq!(fit.method, scan_api::AlignMethod::GlobalBundleRefine);
    assert!(store.undo(&mut state, &mut vec![]));
    assert!(state.cuts.is_empty());
    assert!(store.redo(&mut state, &mut vec![]));
    assert_eq!(state.cuts[0].target, b);
}

#[test]
fn registration_history_survives_reload_and_preserves_cut() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = vec![];
    let reference = plane(&mut store, &mut state);
    let moving = plane(&mut store, &mut state);
    store.retain_original(&mut state, moving, true);
    let cut = EditCmd::RemoveFloorPlane {
        target: moving, plane_normal: [1., 0., 0.], plane_d: 0.,
        distance_mm: 0.1, remove_below: true,
    };
    handle_edit_cmd(&mut store, &mut state, &mut events, cut).unwrap();
    let trimmed = store.clouds[&moving].positions.clone();
    let cmd = EditCmd::AlignPairByPoints {
        reference, moving, refine_icp: false,
        pairs: vec![([5.,0.,0.],[0.,0.,0.]), ([6.,0.,0.],[1.,0.,0.]), ([5.,2.,0.],[0.,2.,0.])],
    };
    handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    assert_eq!(state.cuts[0].steps.len(), 2);
    let aligned = store.clouds[&moving].positions.clone();
    assert_ne!(trimmed, aligned);
    let path = std::env::temp_dir().join(format!("registration-{}.raptor-proj", std::process::id()));
    handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::SaveProject(path.clone())).unwrap();
    handle_project_cmd(&mut store, &mut state, &mut events, ProjectCmd::OpenProject(path.clone())).unwrap();
    let _ = std::fs::remove_file(path);
    for enabled in [false, true] {
        let history = state.cuts[0].clone();
        let mut step = history.steps[1].clone();
        step.enabled = enabled;
        step.orientation = Some(scan_api::CoordAlignAction::Transform {
            rot_deg: [0.;3], translate_mm: [0.,2.,0.],
        });
        let cmd = EditCmd::ReviseCut {epoch: state.project_epoch, history, index: 1, step};
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
        let points = &store.clouds[&moving].positions;
        if enabled {
            assert!(points.iter().zip(&aligned).all(|(p,q)| (p[1]-q[1]-2.).abs()<1e-5 && p[0]==q[0]));
        } else {
            assert_eq!(points, &trimmed);
        }
    }
}

#[test]
fn registration_dependency_marks_chain_not_siblings_and_survives_reload() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = vec![];
    let [a,b,c,d] = std::array::from_fn(|_| {
        let id = plane(&mut store, &mut state);
        store.retain_original(&mut state, id, true);
        id
    });
    for (reference, moving) in [(a,b),(b,c),(a,d)] {
        let cmd = EditCmd::AlignScans {sources:vec![reference,moving], method:scan_api::AlignMethod::AutoFeature};
        handle_edit_cmd(&mut store, &mut state, &mut events, cmd).unwrap();
    }
    let flags = |s:&AppStateSnapshot| [b,c,d].map(|id| s.cuts.iter().find(|h|h.target==id).unwrap().steps[0].registration.as_ref().unwrap().needs_review);
    assert_eq!(flags(&state), [false;3]);
    let shift = |target| EditCmd::AlignToCoordSystem {target,action:scan_api::CoordAlignAction::Transform{rot_deg:[0.;3],translate_mm:[1.,0.,0.]}};
    handle_edit_cmd(&mut store, &mut state, &mut events, shift(b)).unwrap();
    assert_eq!(flags(&state), [false,true,false]);
    assert!(store.undo(&mut state,&mut events));
    assert_eq!(flags(&state), [false;3]);
    handle_edit_cmd(&mut store, &mut state, &mut events, shift(a)).unwrap();
    assert_eq!(flags(&state), [true;3]);
    let path=std::env::temp_dir().join(format!("dependency-{}.raptor-proj",std::process::id()));
    handle_project_cmd(&mut store,&mut state,&mut events,ProjectCmd::SaveProject(path.clone())).unwrap();
    handle_project_cmd(&mut store,&mut state,&mut events,ProjectCmd::OpenProject(path.clone())).unwrap();
    let _=std::fs::remove_file(path);
    assert_eq!(flags(&state), [true;3]);
    let history = state.cuts.iter().find(|h| h.target==b).unwrap().clone();
    let mut step = history.steps[0].clone();
    Arc::make_mut(step.registration.as_mut().unwrap()).needs_review=false;
    let original=store.clouds[&b].clone();
    let cmd=EditCmd::ReviseCut{epoch:state.project_epoch,history,index:0,step};
    handle_edit_cmd(&mut store,&mut state,&mut events,cmd).unwrap();
    assert_eq!(flags(&state), [false,true,true]);
    assert!(Arc::ptr_eq(&original,&store.clouds[&b]));
    assert!(store.undo(&mut state,&mut events));
    assert_eq!(flags(&state), [true;3]);
}

#[test]
fn merge_history_rebuild_after_open_preserves_identity_and_undo() {
    let mut store=SceneStore::new();
    let mut state=AppStateSnapshot::default();
    let mut events=vec![];
    let a=plane(&mut store,&mut state);
    let b=plane(&mut store,&mut state);
    let merge=EditCmd::MergeScans {sources:vec![a,b],voxel_mm:0.5};
    handle_edit_cmd(&mut store,&mut state,&mut events,merge).unwrap();
    let target=state.active_node.unwrap();
    assert_eq!(state.merges.len(),1);
    let shift=EditCmd::AlignToCoordSystem{target:b,action:scan_api::CoordAlignAction::Transform{rot_deg:[0.;3],translate_mm:[10.,0.,0.]}};
    handle_edit_cmd(&mut store,&mut state,&mut events,shift).unwrap();
    assert!(state.merges[0].stale);
    let path=std::env::temp_dir().join(format!("merge-history-{}.raptor-proj",std::process::id()));
    handle_project_cmd(&mut store,&mut state,&mut events,ProjectCmd::SaveProject(path.clone())).unwrap();
    state.merges.clear();
    handle_project_cmd(&mut store,&mut state,&mut events,ProjectCmd::OpenProject(path.clone())).unwrap();
    let _=std::fs::remove_file(path);
    let old=store.clouds[&target].clone();
    let cmd=|s:&AppStateSnapshot,store:&SceneStore,variant| EditCmd::RebuildMerge{
        project_epoch:s.project_epoch,recipe:s.merges.iter().find(|r|r.target==target).unwrap().clone(),
        sources:vec![(a,store.clouds[&a].revision),(b,store.clouds[&b].revision)],voxel_mm:1.,variant,
    };
    let update=cmd(&state,&store,false);
    assert!(state.merges[0].stale);
    handle_edit_cmd(&mut store,&mut state,&mut events,update.clone()).unwrap();
    assert_eq!(state.scene.len(),3);
    assert_eq!(state.active_node,Some(target));
    assert!(!state.merges[0].stale && !state.merges[0].edited);
    assert_ne!(old.positions,store.clouds[&target].positions);
    assert_eq!(store.shared_sources(target).len(),2);
    assert!(handle_edit_cmd(&mut store,&mut state,&mut events,update).is_err());
    assert!(store.undo(&mut state,&mut events));
    assert!(state.merges[0].stale);
    assert_eq!(store.clouds[&target].positions,old.positions);
    let copy=cmd(&state,&store,true);
    handle_edit_cmd(&mut store,&mut state,&mut events,copy).unwrap();
    assert_eq!(state.merges.len(),2);
    assert_ne!(state.active_node,Some(target));
    assert_eq!(store.clouds[&target].positions,old.positions);
}

#[test]
fn merge_history_protects_manual_marker_roles_and_invalidates_children() {
    let mut store=SceneStore::new();
    let mut state=AppStateSnapshot::default();
    let mut events=vec![];
    let [a,b,c]=std::array::from_fn(|_|plane(&mut store,&mut state));
    let merge=|x,y|EditCmd::MergeScans{sources:vec![x,y],voxel_mm:0.5};
    handle_edit_cmd(&mut store,&mut state,&mut events,merge(a,b)).unwrap();
    let parent=state.active_node.unwrap();
    handle_edit_cmd(&mut store,&mut state,&mut events,merge(parent,c)).unwrap();
    let before=store.capture_snapshot(&state,"Marker role change");
    store.record_marker_roles(parent,scan_api::MarkerMode::Local,&[],&[]).unwrap();
    store.push_undo(before,&mut state);
    assert!(state.merges[0].edited);
    assert!(state.merges[1].stale);
    let cmd=EditCmd::RebuildMerge{project_epoch:state.project_epoch,recipe:state.merges[0].clone(),
        sources:vec![(a,store.clouds[&a].revision),(b,store.clouds[&b].revision)],voxel_mm:1.,variant:false};
    assert!(handle_edit_cmd(&mut store,&mut state,&mut events,cmd).is_err());
    assert!(store.undo(&mut state,&mut events));
    store.delete_node(a,&mut state,&mut events);
    assert!(state.merges.iter().all(|r| r.stale));
    assert!(store.clouds.contains_key(&parent));
}

fn refreshed_merge(painted: bool) -> (SceneStore, AppStateSnapshot, SceneNodeId, SceneNodeId) {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = vec![];
    let a = plane(&mut store, &mut state);
    let b = plane(&mut store, &mut state);
    handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        EditCmd::MergeScans {
            sources: vec![a, b],
            voxel_mm: 0.5,
        },
    )
    .unwrap();
    let source = state.active_node.unwrap();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::PartMesh {
            source,
            goals: MeshGoals::BALANCED,
            method: scan_api::ReconstructionMethod::SurfaceNets,
            topology: scan_api::MeshOutputTopology::Triangles,
            max_perimeter_mm: 0.,
            solid: false,
            main_only: false,
        },
    )
    .unwrap();
    let mesh = state.active_node.unwrap();
    if painted {
        state.parametric[0]
            .paint
            .regions
            .push(scan_api::PaintRegion {
                name: "Logo".into(),
                protect: true,
                strokes: vec![scan_api::PaintStroke {
                    radius_mm: 1.,
                    samples: vec![([0.; 3], [0., 0., 1.])],
                    erase: false,
                }],
                detail_mm: None,
            });
    }
    let update = EditCmd::RebuildMerge {
        recipe: state.merges[0].clone(),
        project_epoch: state.project_epoch,
        sources: vec![
            (a, store.clouds[&a].revision),
            (b, store.clouds[&b].revision),
        ],
        voxel_mm: 1.5,
        variant: false,
    };
    handle_edit_cmd(&mut store, &mut state, &mut events, update).unwrap();
    (store, state, source, mesh)
}

#[test]
fn pending_merge_requires_preview_and_refreshes_existing_mesh() {
    use scan_api::RebuildAction::*;
    let (mut store, mut state, source, mesh) = refreshed_merge(false);
    let mut events = vec![];
    assert_eq!(
        state.parametric[0].pending_merge,
        Some(store.clouds[&source].revision)
    );
    let path = std::env::temp_dir().join(format!("pending-{}.raptor-proj", std::process::id()));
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
    let _ = std::fs::remove_file(path);
    let original = store.meshes[&mesh].clone();
    let r = state.parametric[0].clone();
    assert_eq!(r.pending_merge, Some(store.clouds[&source].revision));
    let project_epoch = state.project_epoch;
    let cmd = |action| MeshCmd::Rebuild {
        project_epoch,
        expected: Box::new(r.clone()),
        draft: Box::new(r.clone()),
        action,
    };
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Apply)).is_err());
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Preview)).unwrap();
    assert!(Arc::ptr_eq(&original, &store.meshes[&mesh]));
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Apply)).unwrap();
    assert_eq!(state.parametric[0].pending_merge, None);
    assert_eq!(state.active_node, Some(mesh));
    assert!(store.meshes[&mesh].revision > original.revision);
    assert!(store.undo(&mut state, &mut events));
    assert_eq!(state.parametric[0], r);
}

#[test]
fn pending_merge_preserves_painted_original() {
    use scan_api::RebuildAction::*;
    let (mut store, mut state, _, mesh) = refreshed_merge(true);
    let mut events = vec![];
    let original = store.meshes[&mesh].clone();
    let r = state.parametric[0].clone();
    let project_epoch = state.project_epoch;
    let cmd = |action, keep: bool| {
        let mut draft = r.clone();
        if !keep {
            draft.paint = Default::default();
        }
        MeshCmd::Rebuild {
            project_epoch,
            expected: Box::new(r.clone()),
            draft: Box::new(draft),
            action,
        }
    };
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Preview, true)).is_err());
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Preview, false)).unwrap();
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Apply, false)).is_err());
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(Variant, false)).unwrap();
    assert!(Arc::ptr_eq(&original, &store.meshes[&mesh]));
    assert!(state.parametric.contains(&r));
    assert!(
        state
            .parametric
            .iter()
            .any(|m| m.target != mesh && m.pending_merge.is_none() && m.paint.regions.is_empty())
    );
}

#[test]
#[ignore = "requires an offline copy of a project containing a parametric part mesh"]
fn replay_saved_part_timing() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_TIMING_PROJECT").unwrap().into();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    let r = state
        .parametric
        .iter()
        .rev()
        .find(|r| !r.direct && r.enabled)
        .unwrap()
        .clone();
    let original = store.meshes[&r.target].clone();
    eprintln!(
        "reference {} vertices {} triangles {:?}",
        original.positions.len(),
        original.indices.len(),
        r.goals
    );
    for src in store.sources_for(r.source) {
        let pitch = src.volume.lock().unwrap().voxel_size_mm;
        let phase = |p: &[f32; 3], k: usize| {
            let x = p[k] / pitch;
            (x - x.round()).abs() < 0.001
        };
        for (name, points) in [("grid", &src.support), ("aligned", &src.owners)] {
            let counts = [0, 1, 2].map(|k| points.iter().filter(|p| phase(p, k)).count());
            let pairs = points.iter().filter(|p| (0..3).filter(|&k| phase(p, k)).count() >= 2).count();
            eprintln!("{name} pitch={pitch} n={} near integer XYZ={counts:?} at least two={pairs}", points.len());
        }
    }
    store.bound_input = Some(r.source);
    let now = std::time::Instant::now();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        MeshCmd::PartMesh {
            source: r.source,
            goals: r.goals,
            method: r.method,
            topology: r.topology,
            max_perimeter_mm: r.max_perimeter_mm,
            solid: r.solid,
            main_only: r.main_only,
        },
    )
    .unwrap();
    let m = &store.meshes[&state.active_node.unwrap()];
    eprintln!(
        "replay {:?}: {} vertices {} triangles, exact positions={} indices={}",
        now.elapsed(),
        m.positions.len(),
        m.indices.len(),
        m.positions == original.positions,
        m.indices == original.indices
    );
    assert_eq!(m.positions.len(), original.positions.len());
    assert_eq!(m.indices.len(), original.indices.len());
    assert_eq!(m.quad_indices, original.quad_indices);
}

// Diagnostic only. Inverse angular neighbourhood density in 1 mm source cells.
// Keep the total input weight per cell; sigma^-2 is the TSDF contribution.
fn wave_sigmas(samples: &[([f64; 3], [f64; 3])], angle: f64, mix: f64) -> Vec<f32> {
    let mut cells = std::collections::HashMap::<[i32; 3], Vec<usize>>::new();
    for (i, (p, _)) in samples.iter().enumerate() {
        cells
            .entry(p.map(|x| x.floor() as i32))
            .or_default()
            .push(i);
    }
    let mut result = vec![1.; samples.len()];
    let threshold = angle.to_radians().cos();
    let mut changed = 0;
    for indices in cells.values() {
        let mut weights = Vec::with_capacity(indices.len());
        for &i in indices {
            let count = indices
                .iter()
                .filter(|&&j| scan_slam::math::dot(samples[i].1, samples[j].1) >= threshold)
                .count();
            weights.push(1. / count.max(1) as f64);
        }
        let scale = weights.len() as f64 / weights.iter().sum::<f64>();
        for (&i, w) in indices.iter().zip(weights) {
            let weight = 1. + mix * (w * scale - 1.);
            changed += usize::from((weight - 1.).abs() > 0.01);
            result[i] = (1. / weight.sqrt()) as f32;
        }
    }
    eprintln!(
        "angle={angle} mix={mix} changed>1% {changed}/{}",
        samples.len()
    );
    result
}

#[test]
#[ignore = "requires private wave_surfels fixture directory"]
fn audit_feature_tsdf() {
    use std::io::Write;
    let root = std::path::PathBuf::from(std::env::var_os("SCAN_FEATURE_DIR").unwrap());
    let (pitch, shift, key) = match std::env::var("SCAN_FEATURE_GRID").as_deref() {
        Ok("250") => (0.25, 0., "mesh250"),
        Ok("250half") => (0.25, 0.125, "mesh250half"),
        Ok("500half") => (0.5, 0.25, "mesh500half"),
        Err(std::env::VarError::NotPresent) => (0.5, 0., "mesh"),
        _ => panic!("unknown diagnostic grid"),
    };
    let out = root.join(key);
    std::fs::create_dir(&out).unwrap();
    for entry in std::fs::read_dir(&root).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().and_then(|s| s.to_str()) != Some("xyzf") {
            continue;
        }
        let buf = std::fs::read(&path).unwrap();
        assert!(!buf.is_empty() && buf.len() % 16 == 0);
        let rows: Vec<[f32; 4]> = buf
            .chunks_exact(16)
            .map(|row| {
                std::array::from_fn(|i| {
                    f32::from_le_bytes(row[4 * i..4 * i + 4].try_into().unwrap())
                })
            })
            .collect();
        let mut v = TsdfVolume::new(pitch);
        for frame in rows.chunk_by(|a, b| a[3] == b[3]) {
            let pts: Vec<[f64; 3]> = frame
                .iter()
                .map(|r| {
                    std::array::from_fn(|i| {
                        assert!(r[i].abs() < 5.);
                        f64::from(r[i]) + shift
                    })
                })
                .collect();
            let normals = vec![[0., 1., 0.]; pts.len()];
            v.integrate_frame_reported(
                &pts,
                &normals,
                None,
                Some(&normals),
                None,
                2.,
                &scan_slam::FusionWeighting::UNIFORM,
                None,
            )
            .unwrap();
        }
        let mut m = v.extract_mesh_opts(&scan_slam::ExtractOptions {
            min_weight: 1.,
            min_obs_frames: 1,
            min_component_faces: 0,
            topology: scan_slam::MeshTopology::Triangles,
            ..Default::default()
        });
        super::sources::weld_coincident(&mut m);
        let file = out.join(path.file_stem().unwrap());
        let mut vertices = std::io::BufWriter::new(std::fs::File::create_new(&file).unwrap());
        for x in m.vertices.iter().flatten() {
            vertices.write_all(&x.to_le_bytes()).unwrap();
        }
        vertices.flush().unwrap();
        let mut faces =
            std::io::BufWriter::new(std::fs::File::create_new(file.with_extension("tri")).unwrap());
        for x in m.indices.iter().flatten() {
            faces.write_all(&x.to_le_bytes()).unwrap();
        }
        faces.flush().unwrap();
    }
}

#[test]
fn wave_repeat_stress_preserves_control_and_separates_phases() {
    for i in 0..100 {
        assert_eq!(wave_copies("ray", i), 1);
        assert_eq!(wave_copies("early", i), if i % 50 < 5 { 10 } else { 1 });
        assert_eq!(wave_copies("late", i), if (25..30).contains(&(i % 50)) { 10 } else { 1 });
    }
}

fn wave_copies(mode: &str, i: usize) -> usize {
    match mode {
        "early" if i % 50 < 5 => 10,
        "late" if (25..30).contains(&(i % 50)) => 10,
        _ => 1,
    }
}

fn wave_held_out(frame: usize, fold: Option<usize>) -> bool {
    fold == Some(frame / 10 % 5)
}

#[test]
fn wave_holdout_blocks() {
    for i in 0..282 {
        let excluded: Vec<_> = (0..5).filter(|k| wave_held_out(i, Some(*k))).collect();
        assert_eq!(excluded, [i / 10 % 5]);
        assert!(!wave_held_out(i, None));
    }
}

#[test]
fn wave_views_share_local_weight() {
    let p = [0.1; 3];
    let a = [0., 1., 0.];
    let b = [1., 0., 0.];
    let mut samples = vec![(p, a); 9];
    samples.extend([(p, b), ([-0.01; 3], a)]);
    let sigmas = wave_sigmas(&samples, 10., 1.);
    let w: Vec<_> = sigmas.iter().map(|x| 1. / (x * x)).collect();
    assert!((w[..9].iter().sum::<f32>() - w[9]).abs() < 1e-5);
    assert!((w[..10].iter().sum::<f32>() - 10.).abs() < 1e-5);
    assert_eq!(w[10], 1.);
}

#[test]
#[ignore = "requires an offline copy of a project containing a fixed-grid scan"]
fn audit_wave_replay() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_AUDIT_PROJECT").unwrap().into();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    // Private diagnostics: refuse to reuse an existing output directory.
    let dir = std::path::PathBuf::from(std::env::var_os("SCAN_WAVE_DIR").unwrap());
    let mut builder = std::fs::DirBuilder::new();
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        builder.mode(0o700);
    }
    builder.create(&dir).unwrap();
    let req = state.parametric.iter().find_map(|r| r.fusion).unwrap();
    let src = store.sources_for(req.source);
    let t = store.timelines[&req.source].lock().unwrap();
    let path = t.path(req.cursor).unwrap();
    assert_eq!(req.voxel, 0.5);
    if std::env::var_os("SCAN_WAVE_IDENTITIES").is_some() {
        use std::collections::BTreeSet;
        let mut timestamps = BTreeSet::new();
        let mut frames = BTreeSet::new();
        let mut empty = 0;
        let mut repeated_points = 0;
        for (_, frame) in &path {
            timestamps.insert(frame.timestamp);
            let mut xyz: Vec<_> = frame.points.iter().map(|p| p.map(f64::to_bits)).collect();
            if xyz.is_empty() {
                empty += 1;
                continue;
            }
            xyz.sort_unstable();
            repeated_points += xyz.windows(2).filter(|pair| pair[0] == pair[1]).count();
            frames.insert(xyz);
        }
        eprintln!(
            "frames={} timestamps={} distinct_xyz={} empty={empty} same_frame_repeats={repeated_points}",
            path.len(), timestamps.len(), frames.len()
        );
        return;
    }
    let save = |name: &str, points: &[[f32; 3]]| {
        let data: Vec<u8> = points
            .iter()
            .flatten()
            .flat_map(|x| x.to_le_bytes())
            .collect();
        std::fs::write(dir.join(name), data).unwrap();
    };
    save("live", &src[0].support);
    let sizes: Vec<u8> = path
        .iter()
        .flat_map(|(_, f)| (f.points.len() as u32).to_le_bytes())
        .collect();
    std::fs::write(dir.join("frames"), sizes).unwrap();
    let recipe = state
        .parametric
        .iter()
        .find(|r| r.fusion == Some(req))
        .unwrap();
    let mesh = &store.meshes[&recipe.target];
    assert!(mesh.quad_indices.as_ref().is_none_or(|q| q.is_empty()));
    let inv = src[0].pose.inverse();
    let points: Vec<_> = mesh
        .positions
        .iter()
        .map(|p| inv.transform_point(p.map(f64::from)).map(|x| x as f32))
        .collect();
    save("saved", &points);
    let indices: Vec<u8> = mesh
        .indices
        .iter()
        .flatten()
        .flat_map(|x| x.to_le_bytes())
        .collect();
    std::fs::write(dir.join("saved.tri"), indices).unwrap();
    let mut local = scan_slam::replay_normals::ReplayNormals::new(1 << 29);
    let mut raw = Vec::new();
    for &(id, f) in &path {
        for (&p, &r) in f.points.iter().zip(&f.rays) {
            local.push(p, r, id).unwrap();
            raw.push(p.map(|x| x as f32));
        }
    }
    local.build(&mut || false).unwrap();
    save("raw", &raw);
    if std::env::var_os("SCAN_WAVE_RAYS").is_some() {
        let rays: Vec<_> = path
            .iter()
            .flat_map(|(_, f)| f.rays.iter().map(|r| r.map(|x| x as f32)))
            .collect();
        assert_eq!(rays.len(), raw.len());
        save("rays", &rays);
        return;
    }
    let pose_dir = std::env::var_os("SCAN_WAVE_POSES").map(std::path::PathBuf::from);
    let views = std::env::var_os("SCAN_WAVE_VIEWS").is_some();
    assert!(!views || pose_dir.is_none());
    let holdout = std::env::var_os("SCAN_WAVE_HOLDOUT").is_some();
    let progress = std::env::var_os("SCAN_WAVE_PROGRESS").is_some();
    let repeat = std::env::var_os("SCAN_WAVE_REPEAT").is_some();
    // Duplicate observations advance the frame clock; do not confound them with age pruning.
    let skip_prune = repeat || (progress && std::env::var_os("SCAN_WAVE_NO_PRUNE").is_some());
    if progress {
        assert!(!holdout && !views && pose_dir.is_none());
        let prunes: Vec<_> = path.iter().enumerate()
            .filter_map(|(i, (_, f))| f.prune.then_some(i + 1)).collect();
        eprintln!("prune frames {prunes:?}");
    }
    let modes = if holdout {
        assert!(!views && pose_dir.is_none());
        ["fold0", "fold1", "fold2", "fold3", "fold4"]
    } else if views {
        ["ray", "view5", "view10", "view20", "half10"]
    } else if pose_dir.is_some() {
        ["ray", "offset0", "offset1", "tilt0", "tilt1"]
    } else {
        ["ray", "balance", "robust", "normal", "both"]
    };
    let mut runs: Vec<_> = modes.iter().map(|&m| (m, path.len())).collect();
    if progress {
        runs = (30..path.len()).step_by(30).chain([path.len()])
            .map(|end| ("ray", end)).collect();
    }
    if repeat {
        assert!(!progress && !views && !holdout && pose_dir.is_none());
        runs = ["ray", "early", "late"].map(|mode| (mode, path.len())).to_vec();
    }
    for (mode, end) in runs {
        let poses = pose_dir.as_ref().filter(|_| mode != "ray").map(|d| {
            let buf = std::fs::read(d.join(format!("{mode}.pose"))).unwrap();
            assert_eq!(buf.len(), path.len() * 96);
            let values: Vec<_> = buf
                .chunks_exact(8)
                .map(|p| f64::from_le_bytes(p.try_into().unwrap()))
                .collect();
            assert!(values.iter().all(|v| v.is_finite() && v.abs() < 2.));
            values
        });
        let sigmas = if views && mode != "ray" {
            let samples: Vec<_> = path
                .iter()
                .flat_map(|(_, f)| f.points.iter().copied().zip(f.rays.iter().copied()))
                .collect();
            let angle = match mode {
                "view5" => 5.,
                "view20" => 20.,
                _ => 10.,
            };
            Some(wave_sigmas(
                &samples,
                angle,
                if mode == "half10" { 0.5 } else { 1. },
            ))
        } else {
            None
        };
        let fold = mode.strip_prefix("fold").map(|k| k.parse().unwrap());
        for shift in [0., 0.25] {
            if (holdout || progress) && shift != 0. {
                continue;
            }
            let mut cursor = 0;
            let mut v = TsdfVolume::new(req.voxel);
            v.set_metric_noise(t.noise == scan_api::NoiseFilter::Adaptive);
            let mut weight = scan_slam::FusionWeighting::UNIFORM;
            if mode == "robust" {
                weight.mode = scan_slam::WeightingMode::Huber { delta_mm: 0.25 };
            }
            for (i, &(_, f)) in path.iter().take(end).enumerate() {
                if wave_held_out(i, fold) {
                    continue;
                }
                if f.prune && !skip_prune {
                    let removed = v.prune_noise_voxels(t.thresholds().0, 180);
                    if progress && end == path.len() {
                        eprintln!("prune at {}: {removed} voxels removed", i + 1);
                    }
                }
                let transform = |p: [f64; 3], point: bool| {
                    let Some(ref data) = poses else {
                        return p;
                    };
                    std::array::from_fn(|k| {
                        let row = &data[12 * i + 4 * k..];
                        row[0] * p[0]
                            + row[1] * p[1]
                            + row[2] * p[2]
                            + if point { row[3] } else { 0. }
                    })
                };
                let rays: Vec<_> = f.rays.iter().map(|&r| transform(r, false)).collect();
                let pts: Vec<_> = f
                    .points
                    .iter()
                    .map(|&p| {
                        let [x, y, z] = transform(p, true);
                        [x, y + shift, z]
                    })
                    .collect();
                let normals: Vec<_> = f
                    .points
                    .iter()
                    .zip(&rays)
                    .map(|(&p, &r)| {
                        if matches!(mode, "normal" | "both") {
                            local.estimate(p, r)
                        } else {
                            r
                        }
                    })
                    .collect();
                let mut report = scan_slam::tsdf::SplatReport::default();
                for _ in 0..wave_copies(mode, i) {
                    v.integrate_frame_reported(
                        &pts,
                        &normals,
                        None,
                        Some(&rays),
                        sigmas.as_ref().map(|s| &s[cursor..cursor + pts.len()]),
                        2.,
                        &weight,
                        matches!(mode, "balance" | "both").then_some(&mut report),
                    )
                    .unwrap();
                }
                cursor += pts.len();
            }
            if progress && matches!(end, 210 | 240) && std::env::var_os("SCAN_WAVE_FIELDS").is_some()
            {
                let mut bytes = Vec::new();
                v.write_snapshot(&mut bytes).unwrap();
                std::fs::write(dir.join(format!("field_{end}")), bytes).unwrap();
            }
            // Isolate the confidence gate from the number of measured frames.
            let positive = views && std::env::var_os("SCAN_WAVE_POSITIVE").is_some();
            let mut m = v.extract_mesh_opts(&scan_slam::ExtractOptions {
                min_weight: if positive { f32::MIN_POSITIVE } else { 1.0 },
                min_obs_frames: 1,
                min_component_faces: 0,
                topology: scan_slam::MeshTopology::Triangles,
                ..Default::default()
            });
            super::sources::weld_coincident(&mut m);
            for p in &mut m.vertices {
                p[1] -= shift as f32;
            }
            let key = if progress {
                format!("prefix_{end}")
            } else {
                format!("{mode}_{shift}")
            };
            save(&key, &m.vertices);
            let data: Vec<u8> = m
                .indices
                .iter()
                .flatten()
                .flat_map(|x| x.to_le_bytes())
                .collect();
            std::fs::write(dir.join(format!("{key}.tri")), data).unwrap();
            eprintln!("{key} {} {}", m.vertices.len(), m.indices.len());
        }
    }
}

#[test]
#[ignore = "requires an offline copy of a project containing a fixed-grid scan"]
fn audit_grid_phase() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_AUDIT_PROJECT").unwrap().into();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    for log in store.timelines.values() {
        let t = log.lock().unwrap();
        let path = t.path(t.cursor).unwrap();
        let mut total = 0usize;
        let mut with_pose = 0usize;
        let mut samples = 0usize;
        let steps = [1., 0.5, 0.25, 0.1, 0.05, 0.01];
        let mut hits = [[0usize; 6]; 2];
        let mut phases = [[[0usize; 20]; 6]; 2];
        let mut limits = [f64::INFINITY, f64::NEG_INFINITY];
        // Infer only the optical center from converging sight lines, not camera Z.
        use scan_slam::math::{cross, dot, norm, sub};
        let mut max_error = 0f64;
        let mut recovered = 0;
        let mut before = 0;
        for (_, f) in &path {
            total += f.points.len();
            let center = if let Some(d) = &f.laser {
                with_pose += 1;
                [d.pose[9], d.pose[10], d.pose[11]]
            } else {
                let mut a = [[0f64; 3]; 3];
                let mut b = [0f64; 3];
                for (&q, &r) in f.points.iter().zip(&f.rays) {
                    for i in 0..3 {
                        for j in 0..3 {
                            let w = if i == j { 1. } else { 0. } - r[i] * r[j];
                            a[i][j] += w;
                            b[i] += w * q[j];
                        }
                    }
                }
                let det = dot(a[0], cross(a[1], a[2]));
                if det.abs() < 1e-10 {
                    continue;
                }
                let c = [0, 1, 2].map(|i| dot(b, cross(a[(i + 1) % 3], a[(i + 2) % 3])) / det);
                let err = f
                    .points
                    .iter()
                    .zip(&f.rays)
                    .map(|(&q, &r)| norm(cross(sub(c, q), r)))
                    .fold(0f64, f64::max);
                if !err.is_finite() || err > 0.001 {
                    continue;
                }
                max_error = max_error.max(err);
                recovered += 1;
                c
            };
            for q in &f.points {
                let range = norm(sub(*q, center));
                let grid =
                    q.map(|x| (x - (x / t.voxel as f64).round() * t.voxel as f64).abs() <= 0.001);
                before += (grid[0] && grid[2] && !grid[1]) as usize;
                limits = [limits[0].min(range), limits[1].max(range)];
                samples += 1;
                let depth = f
                    .laser
                    .as_ref()
                    .map(|d| dot(sub(*q, center), [d.pose[6], d.pose[7], d.pose[8]]));
                for (axis, v) in [depth, Some(range)].into_iter().enumerate() {
                    let Some(v) = v else {
                        continue;
                    };
                    for (i, h) in steps.iter().enumerate() {
                        hits[axis][i] += ((v - (v / h).round() * h).abs() <= 0.001) as usize;
                        phases[axis][i][((v / h).rem_euclid(1.) * 20.) as usize % 20] += 1;
                    }
                }
            }
        }
        eprintln!(
            "poses={with_pose}/{} samples={samples}/{total} recovered={recovered} max_error={max_error} pre_grid={before} range={limits:?} steps={steps:?} hits_z_range={hits:?} peak_bins={:?}",
            path.len(),
            phases.map(|hist| hist.map(|bins| bins.into_iter().max().unwrap()))
        );
    }
    for node in &state.scene {
        for src in store.sources_for(node.id) {
            let pitch = src.volume.lock().unwrap().voxel_size_mm;
            let mut bins = std::collections::HashMap::<[i32; 3], Vec<[f32; 3]>>::new();
            let mut near = [0usize; 5];
            let mut close_y = [0usize; 5];
            let mut same_xz = 0usize;
            for &p in &src.support {
                let cell = p.map(|x| (x / 0.25).floor() as i32);
                for x in -1..=1 {
                    for y in -1..=1 {
                        for z in -1..=1 {
                            let Some(prev) = bins.get(&[cell[0] + x, cell[1] + y, cell[2] + z])
                            else {
                                continue;
                            };
                            for q in prev {
                                let d = (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>().sqrt();
                                if d >= 0.25 {
                                    continue;
                                }
                                let dy = (p[1] - q[1]).abs();
                                same_xz += ((p[0] - q[0]).abs() < 0.001
                                    && (p[2] - q[2]).abs() < 0.001)
                                    as usize;
                                for (i, h) in [0., 0.001, 0.05, 0.1, 0.25].into_iter().enumerate() {
                                    if d <= h {
                                        near[i] += 1;
                                        close_y[i] += (dy > 0.8 * d) as usize;
                                    }
                                }
                            }
                        }
                    }
                }
                bins.entry(cell).or_default().push(p);
            }
            eprintln!(
                "{:?} pairs exact/0.001/0.05/0.1/<0.25={near:?} y_dominated={close_y:?} same_xz={same_xz}",
                node.id
            );
            for (frame, points) in [("local", &src.support), ("scene", &src.owners)] {
                let mut hits = [0usize; 3];
                let mut pairs = [0usize; 3];
                let mut counts = [0usize; 4];
                for p in points {
                    let on = p.map(|x| (x - (x / pitch).round() * pitch).abs() <= 0.001);
                    counts[on.iter().filter(|&&b| b).count()] += 1;
                    for k in 0..3 {
                        hits[k] += on[k] as usize;
                        pairs[k] += (on[(k + 1) % 3] && on[(k + 2) % 3] && !on[k]) as usize;
                    }
                }
                eprintln!(
                    "{:?} {frame} n={} pitch={pitch} on_grid_xyz={hits:?} only_off_axis_xyz={pairs:?} histogram={counts:?}",
                    node.id,
                    points.len()
                );
            }
        }
    }
}

#[test]
fn accuracy_does_not_cut_a_single_observation_plane() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = plane(&mut store, &mut state);
    let pts: Vec<_> = (-12..=12)
        .flat_map(|x| (-12..=12).map(move |y| [x as f64, y as f64, 0.25]))
        .collect();
    let mut v = TsdfVolume::new(1.0);
    v.integrate_points_world(&pts, &vec![[0., 0., 1.]; pts.len()], None, None, 2.5)
        .unwrap();
    let expected = v.extract_mesh(1.).indices.len();
    assert!(expected > 0);
    store.volumes.insert(id, Arc::new(Mutex::new(v)));
    let (m, _) = sources::extract_sources(
        &store.sources_for(id),
        &MeshGoals::METROLOGY,
        scan_slam::MeshTopology::Triangles,
        Some(scan_api::ReconstructionMethod::SurfaceNets),
    );
    assert_eq!(m.indices.len(), expected);
}

#[test]
#[ignore = "requires an offline copy of a project containing a parametric part mesh"]
fn audit_smoothed_coverage() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_AUDIT_PROJECT").unwrap().into();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    let recipe = state.parametric.iter().find(|r| store.sources_for(r.source).iter().any(|s| s.smoothing.is_some())).unwrap().clone();
    let id = recipe.source;
    let before = store.meshes[&recipe.target].clone();
    store.bound_input = Some(id);
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        MeshCmd::PartMesh {
            source: id,
            goals: recipe.goals,
            method: recipe.method,
            topology: recipe.topology,
            max_perimeter_mm: recipe.max_perimeter_mm,
            solid: recipe.solid,
            main_only: recipe.main_only,
        },
    )
    .unwrap();
    let direct = state.active_node.unwrap();
    let metrics = |m: &scan_api::MeshBuffer| {
        let mut edges = std::collections::HashMap::new();
        let mut area = 0.0_f64;
        for &[a,b,c] in &m.indices {
            for (i,j) in [(a,b),(b,c),(c,a)] {
                *edges.entry((i.min(j),i.max(j))).or_insert(0_u32) += 1;
            }
            let [p,q,r] = [a,b,c].map(|i| m.positions[i as usize].map(f64::from));
            let u = [0,1,2].map(|i| q[i]-p[i]);
            let v = [0,1,2].map(|i| r[i]-p[i]);
            area += 0.5 * [(0,1),(1,2),(2,0)].map(|(i,j)| (u[i]*v[j]-u[j]*v[i]).powi(2)).iter().sum::<f64>().sqrt();
        }
        let boundary = edges.values().filter(|&&n| n == 1).count();
        eprintln!("vertices={} faces={} area_mm2={area:.2} boundary={boundary}",m.positions.len(),m.indices.len());
        (area,boundary)
    };
    let old = metrics(&before);
    let new = metrics(&store.meshes[&direct]);
    assert!(new.0 > old.0 && new.1 < old.1);
}

#[test]
#[ignore = "requires an offline copy of a project containing a parametric part mesh"]
fn audit_saved_surface_loss() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_AUDIT_PROJECT").unwrap().into();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    for t in &state.timelines {
        eprintln!(
            "timeline {:?} {}/{} pitch {}",
            t.node, t.cursor, t.frames, t.voxel_mm
        );
    }
    let recipe = state
        .parametric
        .iter()
        .find(|r| r.fusion.is_some() && !r.direct)
        .unwrap()
        .clone();
    let mut req = recipe.fusion.unwrap();
    let id = req.source;
    req.epoch = state.project_epoch;
    req.revision = store.clouds[&id].revision;
    store.bound_input = Some(id);
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        MeshCmd::PartMesh {
            source: id,
            goals: recipe.goals,
            method: recipe.method,
            topology: recipe.topology,
            max_perimeter_mm: recipe.max_perimeter_mm,
            solid: recipe.solid,
            main_only: recipe.main_only,
        },
    )
    .unwrap();
    let direct = state.active_node.unwrap();
    for (voxel, band, local_normals) in [
        (0.5, 1., false),
        (0.5, 1.5, false),
        (0.5, 1., true),
        (0.25, 0.5, true),
        (0.25, 0.5, false),
        (0.25, 1., false),
        (0.25, 1., true),
    ] {
        store.bound_input = Some(id);
        let r = scan_api::FusionRequest {
            voxel,
            band,
            local_normals,
            ..req
        };
        super::fusion::preview(
            &mut store,
            &mut state,
            r,
            Arc::new(std::sync::atomic::AtomicBool::new(false)),
        )
        .unwrap();
        super::fusion::apply(&mut store, &mut state, &mut vec![], r, None).unwrap();
        eprintln!(
            "variant {:?} pitch={voxel} band_mm={band} local={local_normals}",
            state.active_node.unwrap()
        );
    }
    for n in &state.scene {
        eprintln!(
            "node {:?} {} v={} f={} visible={}",
            n.id, n.name, n.vertex_count, n.triangle_count, n.visible
        );
        for src in store.sources_for(n.id) {
            eprintln!(
                "source {:?} support {} smooth={} mm={}",
                src.origin,
                src.support.len(),
                src.smoothing.is_some(),
                src.volume.lock().unwrap().voxel_size_mm
            );
        }
        if let Some(h) = state.cuts.iter().find(|h| h.target == n.id) {
            for c in &h.steps {
                eprintln!(
                    "edit enabled={} mask={:?} filter={:?} orient={:?} floor={}",
                    c.enabled,
                    c.original_ids.as_ref().map(|x| x.len()),
                    c.filter.is_some(),
                    c.orientation,
                    c.distance_mm
                );
            }
        }
        if let Some(r) = state.parametric.iter().find(|r| r.target == n.id) {
            eprintln!(
                "recipe {:?} direct={} main={} {:?} {:?} fusion={:?}",
                r.source, r.direct, r.main_only, r.method, r.goals, r.fusion
            );
        }
        let mut candidates = Vec::new();
        if let Some(m) = store.meshes.get(&n.id) {
            let mut triangles = m.indices.clone();
            for &[a, b, c, d] in m.quad_indices.iter().flatten() {
                triangles.extend([[a, b, c], [a, c, d]]);
            }
            candidates.push((
                if n.id == direct {
                    "direct final"
                } else {
                    "saved"
                },
                m.positions.clone(),
                triangles,
            ));
        }
        if store.clouds.contains_key(&n.id) {
            let src = store.sources_for(n.id);
            if let Some(record) = super::fusion::recipe(&store, n.id) {
                let (m, _) =
                    super::fusion::extract(&src, record, scan_slam::MeshTopology::Triangles)
                        .unwrap();
                // Diagnostic only: this includes the floor and deliberately removed points.
                let s = &src[0];
                let mut full =
                    s.volume
                        .lock()
                        .unwrap()
                        .extract_mesh_opts(&scan_slam::ExtractOptions {
                            min_obs_frames: req.support,
                            min_component_faces: if req.filter { 12 } else { 0 },
                            topology: scan_slam::MeshTopology::Triangles,
                            ..Default::default()
                        });
                super::sources::weld_coincident(&mut full);
                for p in &mut full.vertices {
                    *p = s.pose.transform_point(p.map(f64::from)).map(|x| x as f32);
                }
                candidates.push(("unmasked", full.vertices, full.indices));
                candidates.push(("fusion pre-repair", m.vertices, m.indices));
            } else if n.id == id && !src.is_empty() {
                let (m, _) = super::sources::extract_sources(
                    &src,
                    &recipe.goals,
                    scan_slam::MeshTopology::Triangles,
                    Some(recipe.method),
                );
                candidates.push(("direct pre-repair", m.vertices, m.indices));
            }
        }
        for (label, positions, triangles) in candidates {
            let target = &store.meshes[&recipe.target];
            eprintln!(
                "{label} v={} tri={} matches saved positions={} indices={}",
                positions.len(),
                triangles.len(),
                positions == target.positions,
                triangles == target.indices
            );
            let mut edges = std::collections::HashMap::new();
            let mut area = 0.;
            for &[a, b, c] in &triangles {
                for (i, j) in [(a, b), (b, c), (c, a)] {
                    *edges.entry((i.min(j), i.max(j))).or_insert(0usize) += 1;
                }
                let [a, b, c] = [a, b, c].map(|i| positions[i as usize]);
                let cross = [0, 1, 2].map(|k| {
                    let i = (k + 1) % 3;
                    let j = (k + 2) % 3;
                    (b[i] - a[i]) * (c[j] - a[j]) - (b[j] - a[j]) * (c[i] - a[i])
                });
                area += 0.5 * cross.iter().map(|x| x * x).sum::<f32>().sqrt() as f64;
            }
            let boundary: f64 = edges
                .iter()
                .filter(|(_, count)| **count == 1)
                .map(|(&(a, b), _)| {
                    let [p, q] = [a, b].map(|i| positions[i as usize]);
                    (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>().sqrt() as f64
                })
                .sum();
            eprintln!(
                "boundary_mm={boundary:.2} area={area:.2} open={} nonmanifold={}",
                edges.values().filter(|&&e| e == 1).count(),
                edges.values().filter(|&&e| e > 2).count()
            );
            if triangles.is_empty() {
                continue;
            }
            let surface = scan_geom::safety::SurfaceReference::new(&scan_geom::RepairMesh {
                positions: positions.clone(),
                tri_faces: triangles,
                quad_faces: vec![],
                quality: vec![],
            });
            for node in state
                .scene
                .iter()
                .filter(|n| n.id == id || n.id == recipe.source)
            {
                if let Some(cloud) = store.clouds.get(&node.id) {
                    let mut d: Vec<_> = cloud
                        .positions
                        .iter()
                        .map(|&p| surface.distance(p))
                        .collect();
                    d.sort_unstable_by(f32::total_cmp);
                    eprintln!(
                        "cloud {:?} within 0.25/0.5/1/2mm {:?} of {}",
                        node.id,
                        [0.25, 0.5, 1., 2.].map(|x| d.partition_point(|v| *v <= x)),
                        d.len()
                    );
                }
            }
        }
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
    let source = state.active_node.unwrap();
    let before = store.clouds[&source].clone();
    let project_epoch = state.project_epoch;
    let bound = |tolerance_mm| scan_api::UiCommand::WithCloudSource {
        source,
        project_epoch,
        revision: before.revision,
        command: Box::new(scan_api::UiCommand::Mesh(MeshCmd::QualityMerge {
            source,
            tolerance_mm,
            seam: None,
        })),
    };
    let original = store.merged_sources[&source].clone();
    let mut repeated = original.as_ref().clone();
    repeated.push(repeated[0].clone());
    store.merged_sources.insert(source, Arc::new(repeated));
    assert!(store.run_cloud_input(&mut state, &mut vec![], bound(0.25)).is_err());
    assert_eq!(state.active_node, Some(source));
    store.merged_sources.insert(source, original);
    assert!(store.run_cloud_input(&mut state, &mut vec![], bound(f32::NAN)).is_err());
    store.run_cloud_input(&mut state, &mut vec![], bound(0.25)).unwrap();
    assert!(store.bound_input.is_none());
    let new = state.active_node.unwrap();
    let map = state.overlap_maps.last().unwrap();
    assert!(map.matches(new, &store.meshes[&new]));
    assert!(!map.matches(new, &store.meshes[&new].as_ref().clone()));
    assert!(map.classes.contains(&1));
    assert_eq!(state.shading_mode, scan_api::ShadingMode::ScanQuality);
    assert!(!store.meshes[&new].indices.is_empty());
    let previous = store.meshes[&new].clone();
    store.run_cloud_input(&mut state, &mut vec![], bound(0.30)).unwrap();
    let second = state.active_node.unwrap();
    assert_ne!(second, new);
    assert!(Arc::ptr_eq(&previous, &store.meshes[&new]));
    assert!(!state.scene.iter().find(|n| n.id == new).unwrap().visible);
    assert_eq!(state.overlap_maps.last().unwrap().tolerance_mm, 0.30);
    let path = std::env::temp_dir().join(format!("quality-copies-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(&mut store, &mut state, &mut vec![], ProjectCmd::SaveProject(path.clone())).unwrap();
    let mut loaded = SceneStore::new();
    let mut view = AppStateSnapshot::default();
    let result = handle_project_cmd(&mut loaded, &mut view, &mut vec![], ProjectCmd::OpenProject(path.clone()));
    result.unwrap();
    assert_eq!(view.overlap_maps.len(), 2);
    for (id, mm) in [(new, 0.25), (second, 0.30)] {
        let saved = view.overlap_maps.iter().find(|m| m.node == id).unwrap();
        assert_eq!(saved.tolerance_mm, mm);
        assert_eq!(saved.source, source);
        assert!(saved.replayable);
        assert_eq!(saved.source_revision, loaded.clouds[&source].revision);
        assert_eq!(saved.epoch, view.project_epoch);
        assert!(saved.matches(id, &loaded.meshes[&id]));
        let original = state.overlap_maps.iter().find(|m| m.node == id).unwrap();
        assert_eq!(saved.classes, original.classes);
        assert_eq!(saved.counts, original.counts);
    }
    let seam = Arc::new(scan_api::SeamRule {
        tolerance_mm: 0.05,
        strokes: vec![scan_api::PaintStroke {
            radius_mm: 4.5,
            erase: false,
            samples: vec![([0., 0., 0.325], [0., 0., 1.])],
        }],
    });
    let rerun = scan_api::UiCommand::WithCloudSource {
        project_epoch: view.project_epoch,
        source,
        revision: view.overlap_maps[0].source_revision,
        command: Box::new(scan_api::UiCommand::Mesh(MeshCmd::QualityMerge {
            source,
            tolerance_mm: 0.35,
            seam: Some(seam.clone()),
        })),
    };
    let mesh = &loaded.meshes[&second];
    let center = mesh.positions.iter().position(|p| p[0].abs() < 1. && p[1].abs() < 1.).unwrap();
    assert!(mesh.normals[center][2] > 0.9, "unexpected normal: {:?}",mesh.normals[center]);
    for erase in [true, false] {
        let mut invalid = rerun.clone();
        let scan_api::UiCommand::WithCloudSource { command, .. } = &mut invalid else { unreachable!() };
        let scan_api::UiCommand::Mesh(MeshCmd::QualityMerge { seam: Some(rule), .. }) = command.as_mut() else { unreachable!() };
        let strokes = &mut Arc::make_mut(rule).strokes;
        if erase {
            let mut last = strokes[0].clone();
            last.erase = true;
            strokes.push(last);
        } else {
            strokes[0].samples[0].1 = [0.,0.,-1.];
        }
        assert!(loaded.run_cloud_input(&mut view, &mut vec![], invalid).is_err());
        assert_eq!(view.overlap_maps.len(), 2);
    }
    loaded.run_cloud_input(&mut view, &mut vec![], rerun).unwrap();
    assert_eq!(view.overlap_maps.len(), 3);
    let local = view.overlap_maps.last().unwrap();
    assert!(local.counts[2] > 0);
    let pts = &loaded.meshes[&local.node].positions;
    assert!(!pts.iter().any(|p| p[0].abs() < 2. && p[1].abs() < 2.));
    assert!(pts.iter().any(|p| p[0] > 7. && p[1].abs() < 2.));
    handle_project_cmd(&mut loaded, &mut view, &mut vec![], ProjectCmd::SaveProject(path.clone())).unwrap();
    let result = handle_project_cmd(&mut loaded, &mut view, &mut vec![], ProjectCmd::OpenProject(path.clone()));
    std::fs::remove_file(&path).unwrap();
    result.unwrap();
    assert_eq!(view.overlap_maps.last().unwrap().seam.as_ref(), Some(&seam));
    loaded.delete_node(source, &mut view, &mut vec![]);
    assert!(!loaded.clouds.contains_key(&source));
    assert_eq!(view.overlap_maps.len(), 3);
    assert!(view.overlap_maps.iter().all(|m| !m.replayable));
    assert!(loaded.undo(&mut view, &mut vec![]));
    assert!(view.overlap_maps.iter().all(|m| m.replayable));
    assert!(store.undo(&mut state, &mut vec![]));
    assert!(!store.meshes.contains_key(&second));
    assert!(state.scene.iter().find(|n| n.id == new).unwrap().visible);
    assert_eq!(state.overlap_maps.len(), 1);
    assert!(state.overlap_maps[0].matches(new, &store.meshes[&new]));
    assert!(Arc::ptr_eq(&before, &store.clouds[&source]));
    assert!(store.undo(&mut state, &mut vec![]));
    assert!(!store.meshes.contains_key(&new));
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
    // The same 0.15 mm disagreement is acceptable at 0.25, ambiguous at 0.05.
    let quality = |limit| sources::extract_with_policy(
        &sources,
        &MeshGoals::BALANCED,
        scan_slam::MeshTopology::Triangles,
        Some(scan_api::ReconstructionMethod::SurfaceNets),
        Some(limit),
        None,
    );
    let (loose, _, accepted) = quality(0.25);
    let (strict, _, rejected) = quality(0.05);
    let central = |p: &&[f32; 3]| p[0].abs() < 5.0 && p[1].abs() < 5.0;
    assert!(accepted.agreed > 0 && rejected.unclear > 0);
    assert_eq!(loose.vertices.iter().filter(central).count(), interior.len());
    assert_eq!(strict.vertices.iter().filter(central).count(), 0);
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
