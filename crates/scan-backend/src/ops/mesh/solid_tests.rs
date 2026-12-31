use super::*;
use scan_api::{ExportFormat, ProjectCmd};

fn part_settings(target: scan_api::SceneNodeId, project_epoch: u64) -> MeshCmd {
    MeshCmd::SolidCopy {
        target,
        project_epoch,
        base_mm: 2.,
        trim_mm: 1.946,
        grid_mm: 0.4,
        preserve: false,
        end_arc: true,
        pca: true,
        keep: 0.5,
        gap_mm: 9.,
    }
}

#[test]
fn solid_copy_rejects_raw_recording_before_mesh_access() {
    let mut store = SceneStore::new();
    let target = store.alloc_id();
    let mut state = AppStateSnapshot {
        recording_raw: true,
        ..Default::default()
    };
    let cmd = part_settings(target, state.project_epoch);
    let err = handle_mesh_cmd(&mut store, &mut state, &mut vec![], cmd).unwrap_err();
    assert!(err.contains("RAW"));
    assert!(!state.can_undo);
}

#[test]
#[ignore = "needs output from fusion_private_roundtrip and offline solid interpreter"]
fn solid_from_smoothed_project() {
    let dir = std::path::PathBuf::from(std::env::var_os("SCAN_SOLID_TEST_DIR").unwrap());
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = Vec::new();
    let open = ProjectCmd::OpenProject(dir.join("fusion-output.raptor-proj"));
    super::super::handle_project_cmd(&mut store, &mut state, &mut events, open).unwrap();
    let target = state
        .scene
        .iter()
        .rev()
        .find(|n| n.kind == SceneNodeKind::Mesh)
        .unwrap()
        .id;
    let node = state.scene.iter().find(|n| n.id == target).unwrap();
    println!(
        "{} triangles · bounds {:?}",
        node.triangle_count, node.bounds_mm
    );
    state.active_node = Some(target);
    let command = part_settings(target, state.project_epoch);
    handle_mesh_cmd(&mut store, &mut state, &mut events, command).unwrap();
    let result = state.active_node.unwrap();
    assert_ne!(target, result);
    let path = dir.join("Fusion-Koerper.stl");
    assert!(!path.exists());
    let export = ProjectCmd::ExportNode {
        target: result,
        format: ExportFormat::Stl,
        path,
    };
    super::super::handle_project_cmd(&mut store, &mut state, &mut events, export).unwrap();
    println!("{} triangles exported", store.meshes[&result].indices.len());
}

#[test]
#[ignore = "needs offline solid interpreter and a private mesh fixture"]
fn solid_copy_roundtrip() {
    let dir = std::path::PathBuf::from(std::env::var_os("SCAN_SOLID_TEST_DIR").unwrap());
    let raw = std::fs::read(dir.join("input14.bin")).unwrap();
    let (positions, indices) = scan_geom::solid_copy::decode(&raw).unwrap();
    let mut store = SceneStore::new();
    let target = store.alloc_id();
    let mut state = AppStateSnapshot {
        active_node: Some(target),
        ..Default::default()
    };
    state.scene.push(SceneNode {
        id: target,
        name: "ER".into(),
        kind: SceneNodeKind::Mesh,
        visible: true,
        locked: false,
        vertex_count: positions.len(),
        triangle_count: indices.len(),
        transform: identity_mat4(),
        bounds_mm: compute_bounds(&positions),
    });
    let source = Arc::new(MeshBuffer {
        normals: scan_geom::recompute_normals(&positions, &indices),
        colors_rgba: vec![[192, 192, 192, 255]; positions.len()],
        uvs: compute_planar_uvs(&positions),
        positions,
        indices,
        ..Default::default()
    });
    store.meshes.insert(target, source.clone());
    let mut events = vec![];
    let cmd = |project_epoch| part_settings(target, project_epoch);
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(1)).is_err());
    assert_eq!(store.meshes.len(), 1);
    handle_mesh_cmd(&mut store, &mut state, &mut events, cmd(0)).unwrap();
    let copy = state.active_node.unwrap();
    assert_ne!(target, copy);
    assert!(Arc::ptr_eq(&source, &store.meshes[&target]));
    assert!(!state.scene[0].visible && state.scene[1].visible);
    let project = dir.join("Koerper.raptor-proj");
    assert!(!project.exists());
    super::super::handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(project.clone()),
    )
    .unwrap();
    let result = store.meshes[&copy].clone();
    assert!(store.undo(&mut state, &mut events));
    assert!(!store.meshes.contains_key(&copy));
    assert!(state.scene[0].visible);
    let mut fresh = SceneStore::new();
    let mut snap = AppStateSnapshot::default();
    super::super::handle_project_cmd(
        &mut fresh,
        &mut snap,
        &mut events,
        ProjectCmd::OpenProject(project),
    )
    .unwrap();
    assert_eq!(fresh.meshes[&target].positions, source.positions);
    assert_eq!(fresh.meshes[&copy].indices, result.indices);
    assert_eq!(fresh.meshes[&copy].positions, result.positions);
    let path = dir.join("Export.stl");
    assert!(!path.exists());
    super::super::handle_project_cmd(
        &mut fresh,
        &mut snap,
        &mut events,
        ProjectCmd::ExportNode {
            target: copy,
            format: ExportFormat::Stl,
            path,
        },
    )
    .unwrap();
    println!(
        "{} vertices, {} triangles; undo, reload and export OK",
        result.positions.len(),
        result.indices.len()
    );
}
