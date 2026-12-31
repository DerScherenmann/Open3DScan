use super::super::{handle_project_cmd, sources};
use super::*;
use scan_api::{FusionAction, FusionRecipe, PointCloudBuffer, ProjectCmd, ScanSessionState};
use std::sync::Mutex;

pub(in crate::ops) fn sample() -> (SceneStore, AppStateSnapshot) {
    let mut store = SceneStore::new();
    let id = store.alloc_id();
    let mut v = TsdfVolume::new(0.5);
    let mut pts = vec![];
    for i in -12..=12 {
        for j in -12..=12 {
            for k in -2..=1 {
                pts.push([
                    i as f32,
                    j as f32,
                    k as f32,
                    0.5 * (k as f32 + 0.5) + if i % 3 == 0 { 0.034 } else { -0.034 },
                ]);
            }
        }
    }
    for _ in 0..6 {
        v.integrate_samples(&pts);
    }
    let m = v.extract_mesh(1.0);
    let count = m.vertices.len();
    let mut s = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
    s.scene.push(SceneNode {
        id,
        kind: SceneNodeKind::PointCloud,
        name: "Plane".into(),
        visible: true,
        locked: false,
        vertex_count: count,
        triangle_count: 0,
        bounds_mm: compute_bounds(&m.vertices),
        transform: identity_mat4(),
    });
    store.volumes.insert(id, Arc::new(Mutex::new(v)));
    store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions: m.vertices,
            normals: m.normals,
            colors_rgba: vec![[128, 128, 128, 255]; count],
            selected: vec![false; count],
            revision: 12,
            point_spacing_mm: 0.5,
            ..Default::default()
        }),
    );
    (store, s)
}

#[test]
fn cancelled_meshing_preserves_retained_geometry_and_history() {
    let (mut store, mut state) = sample();
    let source = state.active_node.unwrap();
    let cloud = store.clouds[&source].clone();
    let volume = store.volumes[&source].clone();
    let ids = (store.next_id, store.iteration_seq);
    let mut events = Vec::new();
    let goals = scan_api::MeshGoals::METROLOGY;
    for cmd in [
        MeshCmd::GoalMesh {
            source,
            goals,
            topology: None,
            method: None,
        },
        MeshCmd::PartMesh {
            source,
            goals,
            topology: scan_api::MeshOutputTopology::Triangles,
            method: scan_api::ReconstructionMethod::SurfaceNets,
            max_perimeter_mm: 5.,
            solid: false,
            main_only: false,
        },
    ] {
        crate::worker::with_job_token(Some(Arc::new(AtomicBool::new(true))), || {
            let result = handle_mesh_cmd(&mut store, &mut state, &mut events, cmd);
            assert_eq!(result, crate::worker::job_checkpoint());
        });
        assert_eq!((store.next_id, store.iteration_seq), ids);
        assert_eq!(state.active_node, Some(source));
        assert_eq!(state.scene.len(), 1);
        assert!(Arc::ptr_eq(&store.clouds[&source], &cloud));
        assert!(Arc::ptr_eq(&store.volumes[&source], &volume));
        assert!(store.meshes.is_empty() && store.iterations.is_empty());
        assert!(state.parametric.is_empty() && events.is_empty());
    }
}

#[test]
fn cancelled_fill_does_not_report_no_openings() {
    crate::worker::with_job_token(Some(Arc::new(AtomicBool::new(true))), || {
        let result = holes::checked_fill(&mut vec![], &mut vec![], &[], 2., false);
        assert!(result.is_err());
    });
}

#[test]
fn cancelled_rebuild_preserves_last_good_mesh() {
    let (mut store, mut state) = sample();
    let source = state.active_node.unwrap();
    let mut events = Vec::new();
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::PartMesh {
            source,
            goals: scan_api::MeshGoals::METROLOGY,
            topology: scan_api::MeshOutputTopology::Triangles,
            method: scan_api::ReconstructionMethod::SurfaceNets,
            max_perimeter_mm: 5.,
            solid: false,
            main_only: false,
        },
    )
    .unwrap();
    let recipe = state.parametric[0].clone();
    let mesh = store.meshes[&recipe.target].clone();
    events.clear();
    crate::worker::with_job_token(Some(Arc::new(AtomicBool::new(true))), || {
        // A cancelled rebuild must stop before even validating a stale draft.
        let mut draft = recipe.clone();
        draft.version += 1;
        let result = super::super::parametric::rebuild(
            &mut store,
            &mut state,
            &mut events,
            recipe.clone(),
            draft,
            scan_api::RebuildAction::Apply,
        );
        assert_eq!(result, crate::worker::job_checkpoint());
    });
    assert!(Arc::ptr_eq(&mesh, &store.meshes[&recipe.target]));
    assert_eq!(state.parametric[0], recipe);
    assert!(events.is_empty());
}

#[test]
fn hidden_bound_source_smoothing_publishes_visible_reusable_copy() {
    use scan_api::{CloudSourceKind, UiCommand};
    let (mut store, mut state) = sample();
    let source = state.active_node.take().unwrap();
    state.scene[0].visible = false;
    state.device.session_state = ScanSessionState::Ready;
    let mut events = vec![];
    let bound = |action| UiCommand::WithCloudSource {
        source,
        project_epoch: 0,
        revision: 12,
        command: Box::new(UiCommand::Mesh(MeshCmd::SmoothFusion {
            source,
            project_epoch: 0,
            recipe: FusionRecipe::default(),
            action,
        })),
    };
    assert_eq!(
        store.cloud_inputs(&state)[0].kind,
        CloudSourceKind::Original
    );
    store
        .run_cloud_input(&mut state, &mut events, bound(FusionAction::Preview))
        .unwrap();
    assert!(state.active_node.is_none());
    let rev = state.smoothing_preview.as_ref().unwrap().cloud.revision;
    store
        .run_cloud_input(&mut state, &mut events, bound(FusionAction::Apply(rev)))
        .unwrap();
    assert!(!state.scene[0].visible && state.scene[1].visible);
    let copy = store.cloud_inputs(&state)[1];
    assert_eq!(copy.kind, CloudSourceKind::Smoothed);
    assert_eq!(state.active_node, Some(copy.node));
    for _ in 0..2 {
        store
            .run_cloud_input(
                &mut state,
                &mut events,
                UiCommand::WithCloudSource {
                    source: copy.node,
                    project_epoch: 0,
                    revision: copy.revision,
                    command: Box::new(UiCommand::Mesh(MeshCmd::GoalMesh {
                        source: copy.node,
                        goals: scan_api::MeshGoals::METROLOGY,
                        topology: None,
                        method: Some(scan_api::ReconstructionMethod::SurfaceNets),
                    })),
                },
            )
            .unwrap();
    }
    assert_eq!(store.meshes.len(), 2);
    assert_eq!(state.archived_variants.len(), 2);
}

#[test]
fn smoothing_preview_merged_copies_keep_independent_fields_and_pose() {
    let (mut store, mut state) = sample();
    let source = state.active_node.unwrap();
    let mut fields = store.sources_for(source);
    let mut other = fields[0].clone();
    other.origin = store.alloc_id();
    other.pose.r = [[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]];
    other.pose.t = [123., 0., -50.];
    fields.push(other);
    store.merged_sources.insert(source, Arc::new(fields));
    let mut events = vec![];
    let mut results = vec![];
    for flat in [0.2, 0.9] {
        state.active_node = Some(source);
        state.scene[0].visible = true;
        let cmd = |action| MeshCmd::SmoothFusion {
            source,
            project_epoch: 0,
            recipe: FusionRecipe {
                flat,
                round: flat,
                ..Default::default()
            },
            action,
        };
        handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut events,
            cmd(FusionAction::Preview),
        )
        .unwrap();
        let p = state.smoothing_preview.as_ref().unwrap();
        assert!(
            p.cloud
                .positions
                .iter()
                .zip(&store.clouds[&source].positions)
                .any(|(q, r)| {
                    let dx = q[0] - r[0];
                    let dz = q[2] - r[2];
                    dx.abs() > 0.00001 && (dx - dz).abs() < 0.000001
                })
        );
        let apply = cmd(FusionAction::Apply(p.cloud.revision));
        handle_mesh_cmd(&mut store, &mut state, &mut events, apply).unwrap();
        results.push(state.active_node.unwrap());
    }
    super::super::handle_edit_cmd(
        &mut store,
        &mut state,
        &mut events,
        scan_api::EditCmd::MergeScans {
            sources: results,
            voxel_mm: 0.5,
        },
    )
    .unwrap();
    let merged = store.sources_for(state.active_node.unwrap());
    let encoded = sources::freeze_sources(&merged).unwrap();
    let fields = sources::decode_sources(&encoded).unwrap();
    assert_eq!(fields.len(), 4);
    for (i, field) in fields.iter().enumerate() {
        let history = field.smoothing.unwrap();
        assert_eq!(history.source, source);
        assert_eq!(history.recipe.flat, if i < 2 { 0.2 } else { 0.9 });
        assert_eq!(
            history.parent_origin,
            store.sources_for(source)[i % 2].origin
        );
        assert_ne!(field.origin, history.parent_origin);
    }
}

#[test]
fn smoothing_preview_is_atomic_and_filters_a_real_volume_not_just_colors() {
    let (mut store, mut state) = sample();
    let source = state.active_node.unwrap();
    let recipe = FusionRecipe {
        flat: 0.71,
        round: 0.28,
        edge: 0.83,
        detail: 0.62,
        anchor: 0.57,
        limit_mm: 0.061,
    };
    let cmd = |action| MeshCmd::SmoothFusion {
        source,
        project_epoch: 0,
        recipe,
        action,
    };
    let base = sources::encode_sources(&store.sources_for(source)).unwrap();
    let mut events = vec![];
    state.device.session_state = ScanSessionState::Paused;
    assert!(
        handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut events,
            cmd(FusionAction::Preview)
        )
        .is_err()
    );
    state.device.session_state = ScanSessionState::Ready;
    state.recording_raw = true;
    assert!(
        handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut events,
            cmd(FusionAction::Preview)
        )
        .is_err()
    );
    assert!(state.smoothing_preview.is_none());
    state.recording_raw = false;
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        cmd(FusionAction::Preview),
    )
    .unwrap();
    assert_eq!(store.clouds.len(), 1);
    assert!(!state.can_undo);
    let p = state.smoothing_preview.clone().unwrap();
    assert!(p.changed_voxels > 0 && p.peak_mm > 0. && p.peak_mm <= recipe.limit_mm);
    assert_ne!(p.cloud.positions, store.clouds[&source].positions);
    assert_ne!(p.cloud.colors_rgba, store.clouds[&source].colors_rgba);
    let wrong = MeshCmd::SmoothFusion {
        source,
        project_epoch: 0,
        recipe: FusionRecipe { edge: 0., ..recipe },
        action: FusionAction::Apply(p.cloud.revision),
    };
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, wrong).is_err());
    let apply = cmd(FusionAction::Apply(p.cloud.revision));
    let v = store.volumes[&source].clone();
    let old = v.lock().unwrap().clone();
    v.lock().unwrap().integrate_samples(&[[1., 1., 0., 0.07]]);
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, apply.clone()).is_err());
    assert_eq!(store.clouds.len(), 1);
    *v.lock().unwrap() = old;
    handle_mesh_cmd(&mut store, &mut state, &mut events, apply).unwrap();
    let id = state.active_node.unwrap();
    assert_ne!(source, id);
    assert_eq!(p.cloud.positions, store.clouds[&id].positions);
    assert_eq!(
        store.clouds[&id].colors_rgba,
        store.clouds[&source].colors_rgba
    );
    assert!(state.smoothing_preview.is_none());
    assert_eq!(
        base,
        sources::encode_sources(&store.sources_for(source)).unwrap()
    );
    let copy = store.sources_for(id);
    assert!(!copy[0].original);
    let encoded = sources::encode_sources(&copy).unwrap();
    assert_eq!(
        encoded[20], 2,
        "derived field must carry versioned smoothing history"
    );
    let history = copy[0].smoothing.unwrap();
    assert_eq!(history.source, source);
    assert_eq!(history.parent_origin, source);
    assert_eq!(history.revision, 12);
    assert_eq!(history.recipe, recipe);
    assert_eq!(history.input_sha256, digest(&base));
    assert!(!store.is_smoothed(source));
    assert!(store.is_smoothed(id));
    let mut invalid = encoded.clone();
    invalid[77..81].copy_from_slice(&f32::NAN.to_le_bytes());
    assert!(sources::decode_sources(&invalid).is_err());
    assert_eq!(copy[0].support, store.sources_for(source)[0].support);
    assert_eq!(copy[0].owners, store.clouds[&id].positions);
    assert_ne!(
        copy[0].volume.lock().unwrap().extract_mesh(1.).vertices,
        v.lock().unwrap().extract_mesh(1.).vertices
    );
    let path = std::env::temp_dir().join(format!("fusion-test-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    assert!(store.undo(&mut state, &mut events));
    assert!(state.scene[0].visible && !store.clouds.contains_key(&id));
    assert!(!store.is_smoothed(id));
    assert!(store.redo(&mut state, &mut events));
    assert!(store.is_smoothed(id));
    assert_eq!(store.sources_for(id)[0].smoothing, Some(history));
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    assert_eq!(
        sources::encode_sources(&copy).unwrap(),
        sources::encode_sources(&store.sources_for(id)).unwrap()
    );
    handle_mesh_cmd(
        &mut store,
        &mut state,
        &mut events,
        MeshCmd::GoalMesh {
            source: id,
            goals: scan_api::MeshGoals::METROLOGY,
            method: Some(scan_api::ReconstructionMethod::SurfaceNets),
            topology: None,
        },
    )
    .unwrap();
    let mesh = state.active_node.unwrap();
    assert!(!store.meshes[&mesh].indices.is_empty());
    assert!(!state.mesh_report.as_ref().unwrap().used_retained_volume);
    let summary = state.archived_variants.clone();
    assert_eq!(
        summary.len(),
        1,
        "smoothed field needs a result-bound archive"
    );
    assert_eq!(summary[0].result_node, mesh);
    assert_eq!(summary[0].source_node, id);
    let detail = store.iterations[&mesh][0].detail.clone().unwrap();
    assert_eq!(detail.frozen_sources.as_ref(), encoded);
    assert_eq!(detail.source_revision, Some(store.clouds[&id].revision));
    assert_eq!(detail.algorithm_version, "goal-mesh-smoothed/1");
    let selected = state.selected_archive_detail.clone().unwrap();
    assert!(store.undo(&mut state, &mut events));
    assert!(state.archived_variants.is_empty() && !store.iterations.contains_key(&mesh));
    assert!(store.redo(&mut state, &mut events));
    assert_eq!(state.archived_variants, summary);
    assert_eq!(state.selected_archive_detail.as_ref(), Some(&selected));
    store.delete_node(id, &mut state, &mut events);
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
    std::fs::remove_file(&path).unwrap();
    assert_eq!(state.archived_variants, summary);
    assert_eq!(state.selected_archive_detail.as_ref(), Some(&selected));
    let restored = store.iterations[&mesh][0].detail.as_ref().unwrap();
    assert_eq!(restored.frozen_sources, detail.frozen_sources);
    assert_eq!(restored.result_sha256, detail.result_sha256);
    assert_eq!(restored.parameters, detail.parameters);
    assert_eq!(restored.report, detail.report);

    // Format-01 nonoriginal fields have no evidence of *why* they were derived.
    let mut legacy = copy.clone();
    legacy[0].smoothing = None;
    let bytes = sources::encode_sources(&legacy).unwrap();
    assert_eq!(bytes[20], 0);
    let unknown = sources::decode_sources(&bytes).unwrap();
    assert!(!unknown[0].original && unknown[0].smoothing.is_none());
    assert!(sources::ArchiveInput::classify(&unknown).is_none());
    // Even matching hashes cannot justify claiming rich provenance for this input.
    let archived = store.iterations.get_mut(&mesh).unwrap()[0]
        .detail
        .as_mut()
        .unwrap();
    archived.input_sha256 = digest(&bytes);
    archived.frozen_sources = bytes.into();
    state.project_path = None;
    let err = handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap_err();
    assert!(err.contains("provenance"), "{err}");
    assert!(!path.exists());
}

#[test]
#[ignore = "private project supplied via SCAN_FUSION_PROJECT"]
fn fusion_private_roundtrip() {
    let path = std::path::PathBuf::from(std::env::var_os("SCAN_FUSION_PROJECT").unwrap());
    let mut store = SceneStore::new();
    let mut s = AppStateSnapshot::default();
    let mut ev = vec![];
    handle_project_cmd(
        &mut store,
        &mut s,
        &mut ev,
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    let source = s
        .scene
        .iter()
        .filter(|n| n.kind == SceneNodeKind::PointCloud && n.vertex_count > 0)
        .max_by_key(|n| n.vertex_count)
        .unwrap()
        .id;
    let n = s.scene.iter_mut().find(|n| n.id == source).unwrap();
    n.locked = false;
    n.visible = true;
    s.active_node = Some(source);
    let epoch = s.project_epoch;
    let cmd = |action| MeshCmd::SmoothFusion {
        source,
        project_epoch: epoch,
        recipe: Default::default(),
        action,
    };
    println!(
        "{} points, {} retained sources",
        store.clouds[&source].positions.len(),
        store.sources_for(source).len()
    );
    handle_mesh_cmd(&mut store, &mut s, &mut ev, cmd(FusionAction::Preview)).unwrap();
    let p = s.smoothing_preview.clone().unwrap();
    println!(
        "changed voxels {} coverage {} peak {} rms {}",
        p.changed_voxels, p.supported, p.peak_mm, p.rms_mm
    );
    handle_mesh_cmd(
        &mut store,
        &mut s,
        &mut ev,
        cmd(FusionAction::Apply(p.cloud.revision)),
    )
    .unwrap();
    let id = s.active_node.unwrap();
    assert_eq!(p.cloud.positions, store.clouds[&id].positions);
    handle_mesh_cmd(
        &mut store,
        &mut s,
        &mut ev,
        MeshCmd::GoalMesh {
            source: id,
            goals: scan_api::MeshGoals::METROLOGY,
            method: Some(scan_api::ReconstructionMethod::SurfaceNets),
            topology: None,
        },
    )
    .unwrap();
    let mesh = s.active_node.unwrap();
    println!("triangles {}", store.meshes[&mesh].indices.len());
    let out = path.with_file_name("fusion-output.raptor-proj");
    assert!(!out.exists());
    handle_project_cmd(
        &mut store,
        &mut s,
        &mut ev,
        ProjectCmd::SaveProject(out.clone()),
    )
    .unwrap();
    handle_project_cmd(&mut store, &mut s, &mut ev, ProjectCmd::OpenProject(out)).unwrap();
    assert!(!store.sources_for(id).is_empty());
    assert_eq!(p.cloud.positions, store.clouds[&id].positions);
    assert!(!store.meshes[&mesh].indices.is_empty());
}
