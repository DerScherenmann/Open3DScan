//! Opt-in reproducible offline stress experiments. Never saves a scan project.
use super::*;
use scan_api::{MeshGoals, MeshOutputTopology, ReconstructionMethod};
use std::io::Write;
use std::sync::Mutex;

fn install(
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    name: &str,
    positions: Vec<[f32; 3]>,
    volume: Option<scan_slam::TsdfVolume>,
) -> SceneNodeId {
    let id = store.alloc_id();
    state.scene.push(SceneNode {
        id,
        name: name.into(),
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
            ..Default::default()
        }),
    );
    if let Some(v) = volume {
        store.volumes.insert(id, Arc::new(Mutex::new(v)));
    }
    id
}
fn synthetic(kind: usize) -> (SceneStore, AppStateSnapshot, SceneNodeId) {
    let mut pts = Vec::new();
    let mut normals = Vec::new();
    for x in -10i32..=10 {
        for y in -10i32..=10 {
            if kind == 2 && (x.abs() < 3 && y.abs() < 3 || x == 5) {
                continue;
            }
            if kind == 3 && (x + y) % 3 != 0 {
                continue;
            }
            let noise = if (x + y) % 2 == 0 { 0.06 } else { -0.06 };
            let z = if kind == 1 {
                if x < 0 {
                    (x as f64 / 4.0).sin() * 1.5
                } else {
                    x as f64 * 0.7
                }
            } else {
                0.25
            };
            pts.push([x as f64, y as f64, z + noise]);
            let slope = if kind == 1 {
                if x < 0 {
                    0.375 * (x as f64 / 4.0).cos()
                } else {
                    0.7
                }
            } else {
                0.0
            };
            let n = (slope * slope + 1.0).sqrt();
            normals.push([-slope / n, 0.0, 1.0 / n]);
        }
    }
    let mut v = scan_slam::TsdfVolume::new(1.0);
    for frame in 0..if kind == 3 { 1 } else { 5 } {
        let jitter: Vec<_> = pts
            .iter()
            .map(|p| [p[0], p[1], p[2] + if frame % 2 == 0 { 0.04 } else { -0.04 }])
            .collect();
        v.integrate_points_world(&jitter, &normals, None, None, 2.5)
            .unwrap();
    }
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let id = install(
        &mut store,
        &mut state,
        [
            "noisy_plane",
            "curved_sharp",
            "gap_hole",
            "sparse_one_frame",
        ][kind],
        pts.iter().map(|p| p.map(|v| v as f32)).collect(),
        Some(v),
    );
    (store, state, id)
}
fn quote(s: &str) -> String {
    format!("\"{}\"", s.replace('"', "\"\""))
}
#[allow(clippy::too_many_arguments)] // Explicit experiment dimensions, test harness only.
fn run(
    f: &mut std::fs::File,
    store: &mut SceneStore,
    state: &mut AppStateSnapshot,
    id: SceneNodeId,
    label: &str,
    g: MeshGoals,
    topology: MeshOutputTopology,
    method: ReconstructionMethod,
) {
    let count = store.clouds[&id].positions.len();
    let baseline = if store.volumes.contains_key(&id) {
        "retained_original_synthetic"
    } else {
        "point_fallback"
    };
    let before = store.volumes.get(&id).map(|v| {
        let mut b = Vec::new();
        v.lock().unwrap().write_snapshot(&mut b).unwrap();
        b
    });
    let now = std::time::Instant::now();
    let result = handle_mesh_cmd(
        store,
        state,
        &mut Vec::new(),
        scan_api::MeshCmd::GoalMesh {
            source: id,
            goals: g,
            topology: Some(topology),
            method: Some(method),
        },
    );
    let ms = now.elapsed().as_millis();
    let axes = (0..8)
        .map(|a| g.get(a).to_string())
        .collect::<Vec<_>>()
        .join(";");
    if let Err(e) = result {
        writeln!(
            f,
            "{},{},{},{},{:?},{:?},{},{},{},error,0,0,0,0,0,0,0,0,0,0,0,{}",
            quote(&state.scene.iter().find(|n| n.id == id).unwrap().name),
            quote(label),
            baseline,
            count,
            method,
            topology,
            quote(&axes),
            ms,
            quote("extraction"),
            quote(&e)
        )
        .unwrap();
    } else {
        let rep = state.mesh_report.as_ref().unwrap();
        let mesh = &store.meshes[&state.active_node.unwrap()];
        let m = scan_geom::RepairMesh {
            positions: mesh.positions.clone(),
            tri_faces: mesh.indices.clone(),
            quad_faces: mesh.quad_indices.clone().unwrap_or_default(),
            ..Default::default()
        };
        let final_metrics = scan_geom::safety::geometry_metrics(&m);
        assert_eq!(final_metrics.invalid, 0);
        assert_eq!(final_metrics.degenerate, 0);
        for a in &rep.safety_attempts {
            writeln!(
                f,
                "{},{},{},{},{:?},{:?},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                quote(&rep.source_name),
                quote(label),
                baseline,
                count,
                method,
                topology,
                quote(&axes),
                ms,
                quote(&a.stage),
                a.accepted,
                a.attempt,
                a.parameter,
                a.vertices,
                a.faces,
                a.max_edge_mm,
                a.max_aspect,
                a.invalid,
                a.degenerate,
                rep.deviation_rms_mm,
                rep.deviation_max_mm,
                rep.deviation_unknown_count,
                quote(&a.reason)
            )
            .unwrap();
        }
        writeln!(
            f,
            "{},{},{},{},{:?},{:?},{},{},final,true,0,0,{},{},{},{},0,0,{},{},{},{}",
            quote(&rep.source_name),
            quote(label),
            baseline,
            count,
            method,
            topology,
            quote(&axes),
            ms,
            final_metrics.vertices,
            final_metrics.faces,
            final_metrics.max_edge_mm,
            final_metrics.max_aspect,
            rep.deviation_rms_mm,
            rep.deviation_max_mm,
            rep.deviation_unknown_count,
            quote(&format!(
                "published; originals unchanged; requested={:?}; effective={:?}",
                rep.requested_recipe, rep.effective_recipe
            ))
        )
        .unwrap();
        let mid = state.active_node.unwrap();
        store.meshes.remove(&mid);
        state.scene.retain(|n| n.id != mid);
    }
    if let Some(expected) = before {
        let mut actual = Vec::new();
        store.volumes[&id]
            .lock()
            .unwrap()
            .write_snapshot(&mut actual)
            .unwrap();
        assert_eq!(expected, actual);
    }
    f.flush().unwrap();
}
fn output() -> std::fs::File {
    let mut f =
        std::fs::File::create(std::env::var("SCAN_STRESS_CSV").expect("SCAN_STRESS_CSV")).unwrap();
    writeln!(f,"fixture,profile,source,input_points,method,topology,goal_axes,elapsed_ms,stage,accepted,attempt,parameter,vertices,faces,max_edge_mm,max_aspect,invalid,degenerate,final_rms_mm,final_max_mm,unknown_deviation,reason").unwrap();
    f
}
#[test]
#[ignore = "bounded synthetic GoalMesh sweep; SCAN_STRESS_CSV required"]
fn empirical_synthetic_goal_sweep() {
    let mut f = output();
    for kind in 0..4 {
        let (mut store, mut state, id) = synthetic(kind);
        let mut cases = vec![
            ("balanced".into(), MeshGoals::BALANCED),
            ("metrology".into(), MeshGoals::METROLOGY),
            ("organic".into(), MeshGoals::ORGANIC),
            ("preview".into(), MeshGoals::PREVIEW),
        ];
        for step in 0..=10 {
            let t = step as f32 / 10.0;
            cases.push((
                format!("aggression_{step}"),
                MeshGoals {
                    surface_smoothness: t,
                    burr_suppression: t,
                    roundness: t,
                    contour_closing: t,
                    simplification: t,
                    edge_sharpness: t,
                    detail_preservation: 1.0 - t,
                    dimensional_accuracy: 1.0 - t,
                },
            ));
        }
        for axis in 0..8 {
            for value in [0.0, 1.0] {
                let mut g = MeshGoals::BALANCED;
                g.set(axis, value);
                cases.push((format!("axis_{axis}_{value}"), g));
            }
        }
        for (label, g) in cases {
            for method in [
                ReconstructionMethod::SurfaceNets,
                ReconstructionMethod::DualContouring,
            ] {
                run(
                    &mut f,
                    &mut store,
                    &mut state,
                    id,
                    &label,
                    g,
                    MeshOutputTopology::Triangles,
                    method,
                );
            }
        }
        run(
            &mut f,
            &mut store,
            &mut state,
            id,
            "quad_extreme",
            MeshGoals::ORGANIC,
            MeshOutputTopology::Quads,
            ReconstructionMethod::DualContouring,
        );
    }
}
#[test]
#[ignore = "read-only user project sweep; SCAN_STRESS_CSV required"]
fn empirical_real_project_sweep() {
    let mut f = output();
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let only = std::env::var("SCAN_STRESS_PROJECT").ok();
    for name in [
        "messchiebeerf.raptor-proj",
        "pinsel quad.raptor-proj",
        "schraubendreher.raptor-proj",
    ] {
        if only.as_ref().is_some_and(|s| s != name) {
            continue;
        }
        let project = scan_io::project::RaptorProject::load(std::io::BufReader::new(
            std::fs::File::open(root.join(name)).unwrap(),
        ))
        .unwrap();
        for node in project
            .nodes
            .into_iter()
            .filter(|n| n.kind == scan_io::project::ProjectNodeKind::PointCloud)
        {
            assert!(
                node.reconstruction.is_empty(),
                "real retained source must be loaded through project pipeline, not silently discarded"
            );
            let full = std::env::var_os("SCAN_STRESS_FULL").is_some();
            let stride = if full {
                1
            } else {
                node.positions.len().div_ceil(6000).max(1)
            };
            let count = node.positions.len();
            let positions = node.positions.into_iter().step_by(stride).collect();
            let mut store = SceneStore::new();
            let mut state = AppStateSnapshot::default();
            let id = install(
                &mut store,
                &mut state,
                &format!("{name}:{}:original_{count}:stride_{stride}", node.name),
                positions,
                None,
            );
            let cases = if full {
                vec![("full_balanced", MeshGoals::BALANCED)]
            } else {
                vec![
                    ("sample_balanced", MeshGoals::BALANCED),
                    ("sample_preview", MeshGoals::PREVIEW),
                    (
                        "sample_extreme",
                        MeshGoals {
                            surface_smoothness: 1.0,
                            roundness: 1.0,
                            contour_closing: 1.0,
                            simplification: 1.0,
                            detail_preservation: 0.0,
                            dimensional_accuracy: 0.0,
                            ..MeshGoals::BALANCED
                        },
                    ),
                ]
            };
            for (label, g) in cases {
                run(
                    &mut f,
                    &mut store,
                    &mut state,
                    id,
                    label,
                    g,
                    MeshOutputTopology::Triangles,
                    ReconstructionMethod::SurfaceNets,
                );
            }
        }
    }
}
