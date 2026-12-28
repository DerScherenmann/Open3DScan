use super::*;
use scan_api::{ExportFormat, MeshCmd, MeshGoals, ProjectCmd, SceneNode};

fn build(source: SceneNodeId, solid: bool, sharp: f32) -> MeshCmd {
    MeshCmd::PartMesh {
        source,
        solid,
        main_only: false,
        max_perimeter_mm: 6.,
        goals: MeshGoals {
            edge_sharpness: sharp,
            simplification: 0.,
            ..MeshGoals::BALANCED
        },
        method: scan_api::ReconstructionMethod::SurfaceNets,
        topology: scan_api::MeshOutputTopology::Triangles,
    }
}
fn example(flat: bool) -> (SceneStore, AppStateSnapshot, SceneNodeId) {
    sample(flat, false)
}
fn sample(flat: bool, cube: bool) -> (SceneStore, AppStateSnapshot, SceneNodeId) {
    let mut store = SceneStore::new();
    let id = store.alloc_id();
    let mut a = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
    let mut pts = vec![];
    let mut normals = vec![];
    for i in -24..=24 {
        for j in -24..=24 {
            let x = i as f64 / 6.;
            let y = j as f64 / 6.;
            if flat {
                pts.push([x, y, 0.12]);
                normals.push([0., 0., 1.]);
                continue;
            }
            for k in 0..3 {
                for sign in [-1., 1.] {
                    if cube {
                        let mut q = [x, y, sign * 4.12];
                        let mut n = [0., 0., sign];
                        q.rotate_left(k);
                        n.rotate_left(k);
                        pts.push(q);
                        normals.push(n);
                        continue;
                    }
                    let mut q = [x, y, sign * 4.];
                    q.rotate_left(k);
                    let len = q.iter().map(|x| x * x).sum::<f64>().sqrt();
                    let n = q.map(|x| x / len);
                    pts.push(n.map(|x| x * 4.12));
                    normals.push(n);
                }
            }
        }
    }
    let mut v = scan_slam::TsdfVolume::new(0.5);
    v.integrate_points_world(&pts, &normals, None, None, 2.5)
        .unwrap();
    let positions = v.extract_mesh(1.).vertices;
    assert!(!positions.is_empty());
    a.scene.push(SceneNode {
        id,
        name: "Probe".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: positions.len(),
        triangle_count: 0,
        transform: identity_mat4(),
        bounds_mm: compute_bounds(&positions),
    });
    store.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions,
            ..Default::default()
        }),
    );
    store.volumes.insert(id, Arc::new(std::sync::Mutex::new(v)));
    (store, a, id)
}
#[test]
fn part_rounding_progresses_on_the_same_tsdf_box() {
    let (mut s, mut a, id) = sample(false, true);
    let mut previous = f64::INFINITY;
    for sharp in [1., 0.8, 0.] {
        handle_mesh_cmd(&mut s, &mut a, &mut vec![], build(id, true, sharp)).unwrap();
        let m = &s.meshes[&a.active_node.unwrap()];
        let volume = scan_geom::solid::validate(&m.positions, &m.indices).unwrap();
        let corner = m
            .positions
            .iter()
            .map(|p| p.iter().map(|&x| f64::from(x).powi(2)).sum::<f64>().sqrt())
            .fold(0., f64::max);
        eprintln!("sharp={sharp} corner={corner} volume={volume}");
        assert!(corner < previous, "corner: {corner}, previous: {previous}");
        previous = corner;
        assert!(s.undo(&mut a, &mut vec![]));
    }
}

#[test]
fn refusion_obeys_watertight_for_closed_and_open_scans() {
    for flat in [false, true] {
        let (mut s, mut a, id) = example(flat);
        let cloud = Arc::make_mut(s.clouds.get_mut(&id).unwrap());
        cloud.normals = cloud
            .positions
            .iter()
            .map(|p| {
                if flat {
                    return [0., 0., 1.];
                }
                let norm = p.iter().map(|v| v * v).sum::<f32>().sqrt();
                p.map(|x| x / norm)
            })
            .collect();
        let command = |watertight| MeshCmd::FuseAndMesh {
            source: id,
            params: scan_api::MeshParams {
                watertight,
                resolution: scan_api::ResolutionMode::Fixed { voxel_mm: 0.5 },
                ..Default::default()
            },
        };
        let result = handle_mesh_cmd(&mut s, &mut a, &mut vec![], command(true));
        if flat {
            assert!(result.unwrap_err().contains("Solid"));
            assert_eq!(a.active_node, Some(id));
            assert!(s.meshes.is_empty());
            handle_mesh_cmd(&mut s, &mut a, &mut vec![], command(false)).unwrap();
        } else {
            result.unwrap();
            let m = &s.meshes[&a.active_node.unwrap()];
            assert!(scan_geom::solid::validate(&m.positions, &m.indices).unwrap() > 0.);
        }
    }
}
#[test]
fn solid_from_tsdf_and_step_export() {
    let (mut s, mut a, id) = example(false);
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], build(id, true, 1.)).unwrap();
    let node = a.active_node.unwrap();
    let m = &s.meshes[&node];
    let volume = scan_geom::solid::validate(&m.positions, &m.indices).unwrap();
    assert!((240.0..330.).contains(&volume));
    assert!(a.scene.last().unwrap().name.contains("Solid"));
    let project = std::env::temp_dir().join(format!("solid-{}.raptor-proj", std::process::id()));
    assert!(!project.exists());
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::SaveProject(project.clone()),
    )
    .unwrap();
    let (mut other, mut loaded) = (SceneStore::new(), AppStateSnapshot::default());
    handle_project_cmd(
        &mut other,
        &mut loaded,
        &mut vec![],
        ProjectCmd::OpenProject(project.clone()),
    )
    .unwrap();
    std::fs::remove_file(project).unwrap();
    let reopened = &other.meshes[&node];
    assert_eq!(
        scan_geom::solid::validate(&reopened.positions, &reopened.indices).unwrap(),
        volume
    );
    assert!(
        loaded
            .mesh_report
            .as_ref()
            .unwrap()
            .safety_attempts
            .iter()
            .any(|a| a.stage == "solid" && a.accepted)
    );
    let path = std::env::temp_dir().join(format!("solid-{}.step", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::ExportNode {
            target: node,
            format: ExportFormat::StepSolid,
            path: path.clone(),
        },
    )
    .unwrap();
    let file = std::fs::read_to_string(&path).unwrap();
    assert!(file.contains("MANIFOLD_SOLID_BREP"));
    eprintln!(
        "STEP volume={volume} faces={}",
        s.meshes[&node].indices.len()
    );
    if let Some(dir) = std::env::var_os("SCAN_SOLID_TEST_DIR") {
        let out = std::path::PathBuf::from(dir).join("tested.step");
        assert!(!out.exists());
        std::fs::copy(&path, out).unwrap();
    }
    std::fs::remove_file(path).unwrap();
    assert!(s.undo(&mut a, &mut vec![]));
    assert_eq!(a.active_node, Some(id));
    assert!(!s.meshes.contains_key(&node));
}
#[test]
fn solid_rejection_preserves_scene_and_existing_file() {
    let (mut s, mut a, id) = example(true);
    let next = s.next_id;
    let error = handle_mesh_cmd(&mut s, &mut a, &mut vec![], build(id, true, 1.)).unwrap_err();
    assert!(error.contains("Solid"), "{error}");
    assert_eq!(s.next_id, next);
    assert!(s.meshes.is_empty() && !a.can_undo);
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], build(id, false, 1.)).unwrap();
    let target = a.active_node.unwrap();
    let path = std::env::temp_dir().join(format!("solid-open-{}.step", std::process::id()));
    assert!(!path.exists());
    std::fs::write(&path, "keep").unwrap();
    assert!(
        handle_project_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            ProjectCmd::ExportNode {
                target,
                format: ExportFormat::StepSolid,
                path: path.clone()
            }
        )
        .is_err()
    );
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "keep");
    std::fs::remove_file(path).unwrap();
}
#[test]
#[ignore = "requires a private scan project"]
fn solid_private_scan() {
    let mut s = SceneStore::new();
    let mut a = AppStateSnapshot::default();
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::OpenProject(std::env::var_os("SCAN_FUSION_PROJECT").unwrap().into()),
    )
    .unwrap();
    let id = a.active_node.unwrap();
    match handle_mesh_cmd(&mut s, &mut a, &mut vec![], build(id, true, 0.8)) {
        Ok(()) => {
            let m = &s.meshes[&a.active_node.unwrap()];
            eprintln!(
                "validated {} mm³",
                scan_geom::solid::validate(&m.positions, &m.indices).unwrap()
            );
        }
        Err(e) => {
            eprintln!("rejected: {e}");
            assert!(e.contains("Solid"));
            assert_eq!(a.active_node, Some(id));
            assert!(s.meshes.is_empty());
        }
    }
}
