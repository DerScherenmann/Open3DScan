use super::*;
use scan_api::{FusionRequest, MeshCmd, MeshGoals, ProjectCmd};
mod roi_sweep;

// A shared vertex alone is not a continuous surface.
fn components(faces: &[[u32; 3]]) -> Vec<usize> {
    let mut edges = Vec::with_capacity(faces.len() * 3);
    for (i, &[a, b, c]) in faces.iter().enumerate() {
        for (u, v) in [(a, b), (b, c), (c, a)] {
            edges.push((u.min(v), u.max(v), i as u32));
        }
    }
    edges.sort_unstable();
    let mut parent: Vec<_> = (0..faces.len()).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for pair in edges.windows(2) {
        let [(a, b, i), (c, d, j)] = pair else {
            unreachable!()
        };
        if (a, b) == (c, d) {
            let x = root(&mut parent, *i as usize);
            let y = root(&mut parent, *j as usize);
            parent[y] = x;
        }
    }
    let mut sizes = vec![0; faces.len()];
    for i in 0..faces.len() {
        sizes[root(&mut parent, i)] += 1;
    }
    sizes.retain(|&s| s > 0);
    sizes.sort_unstable_by(|a, b| b.cmp(a));
    sizes
}
fn report(label: &str, p: &[[f32; 3]], f: &[[u32; 3]]) -> Vec<usize> {
    let c = components(f);
    eprintln!(
        "{label}: {} points {} faces {} parts {:?}",
        p.len(),
        f.len(),
        c.len(),
        &c[..c.len().min(5)]
    );
    c
}
fn part(source: SceneNodeId, main_only: bool) -> MeshCmd {
    MeshCmd::PartMesh {
        source,
        solid: false,
        main_only,
        max_perimeter_mm: 0.,
        goals: MeshGoals {
            edge_sharpness: 0.8,
            simplification: 0.,
            ..MeshGoals::BALANCED
        },
        method: scan_api::ReconstructionMethod::SurfaceNets,
        topology: scan_api::MeshOutputTopology::Triangles,
    }
}
#[test]
#[ignore = "requires SCAN_CONNECTIVITY_PROJECT private copy of the segmented scan"]
fn private_connectivity() {
    check_replay(0.25, 1_000_000, 0.87, "Fein.obj");
}

#[test]
#[ignore = "requires SCAN_CONNECTIVITY_PROJECT private copy of the segmented scan"]
fn private_native_connectivity() {
    check_replay(0.5, 270_000, 0.95, "Hauptflaeche.obj");
}

fn check_replay(voxel: f32, min_faces: usize, min_coverage: f64, filename: &str) {
    let mut s = SceneStore::new();
    let mut a = AppStateSnapshot::default();
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::OpenProject(
            std::env::var_os("SCAN_CONNECTIVITY_PROJECT")
                .unwrap()
                .into(),
        ),
    )
    .unwrap();
    for n in a.scene.iter().filter(|_| voxel == 0.25) {
        let id = n.id;
        eprintln!("{} {:?} {} {}", n.name, id, n.vertex_count, n.visible);
        if let Some(m) = s.meshes.get(&id) {
            report("saved", &m.positions, &m.indices);
        }
        if let Some(t) = s.timelines.get(&id) {
            let t = t.lock().unwrap();
            eprintln!(
                "timeline {} {:?} {:?} changed={}",
                t.cursor,
                t.noise,
                t.thresholds(),
                t.geometry != crate::live::history::geometry(&s.clouds[&id])
            );
        }
        if let Some(b) = fusion::recipe(&s, id) {
            let src = s.sources_for(id);
            let hist: serde_json::Value = serde_json::from_slice(&b[27..]).unwrap();
            eprintln!(
                "support={} filter={} raster={} band={} robust={} balance={} cut={}",
                fusion::support(b).unwrap(),
                b[18],
                hist["output"],
                hist["band"],
                hist["robust"],
                hist["balance"],
                src[0].support.len()
            );
            let v = src[0].volume.lock().unwrap();
            let m = v.extract_mesh_filtered(
                1.,
                fusion::support(b).unwrap(),
                if b[18] == 1 { 12 } else { 0 },
            );
            report("unmasked", &m.vertices, &m.indices);
            drop(v);
            let (m, _) = fusion::extract(&src, b, scan_slam::MeshTopology::Triangles).unwrap();
            report("masked", &m.vertices, &m.indices);
        }
    }
    let source = SceneNodeId(1);
    a.active_node = Some(source);
    for n in &mut a.scene {
        n.visible = n.id == source;
    }
    let r = FusionRequest {
        source,
        epoch: a.project_epoch,
        cursor: s.timelines[&source].lock().unwrap().cursor,
        revision: s.clouds[&source].revision,
        voxel,
        band: 2. * voxel,
        support: 1,
        filter: false,
        raster: 0.,
        optimize: false,
        robust: false,
        v2: None,
        local_normals: false,
        balance: false,
    };
    handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    )
    .unwrap();
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionApply(r)).unwrap();
    let id = a.active_node.unwrap();
    let (full, _) = fusion::extract(
        &s.sources_for(id),
        fusion::recipe(&s, id).unwrap(),
        scan_slam::MeshTopology::Triangles,
    )
    .unwrap();
    let c = report("new before repair", &full.vertices, &full.indices);
    assert!(c[0] > min_faces && c[0] * 10 > 9 * full.indices.len());
    let dominant = c[0];
    drop(full);
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], part(id, true)).unwrap();
    let m = &s.meshes[&a.active_node.unwrap()];
    let c = report("remesh", &m.positions, &m.indices);
    assert_eq!(c, [dominant]);
    let bounds = compute_bounds(&m.positions);
    assert!(bounds[1][2] - bounds[0][2] > 215.);
    // Measure against the edited input, not the much denser derived cloud.
    let points: Vec<_> = m.positions.iter().map(|p| p.map(f64::from)).collect();
    let grid = scan_slam::tracker::SpatialPointGrid::build(&points, 0.5);
    let input = &s.clouds[&source].positions;
    let covered = input
        .iter()
        .filter(|p| {
            grid.nearest_within(&points, p.map(f64::from), 0.25)
                .is_some()
        })
        .count();
    eprintln!(
        "{voxel} mm: {covered}/{} within 0.5 mm of main surface vertices",
        input.len()
    );
    assert!(covered as f64 >= min_coverage * input.len() as f64);
    if let Some(dir) = std::env::var_os("SCAN_CONNECTIVITY_OUTPUT") {
        let target = a.active_node.unwrap();
        let dir = std::path::PathBuf::from(dir);
        let path = dir.join(filename);
        assert!(!path.exists());
        handle_project_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            ProjectCmd::ExportNode {
                target,
                format: scan_api::ExportFormat::Obj,
                path,
            },
        )
        .unwrap();
        if voxel == 0.5 {
            let path = dir.join("Teil-Neu.raptor-proj");
            assert!(!path.exists());
            for n in &mut a.scene {
                n.visible = n.id == target;
            }
            handle_project_cmd(
                &mut s,
                &mut a,
                &mut vec![],
                ProjectCmd::SaveProject(path.clone()),
            )
            .unwrap();
            let mut fresh = SceneStore::new();
            let mut reopened = AppStateSnapshot::default();
            handle_project_cmd(
                &mut fresh,
                &mut reopened,
                &mut vec![],
                ProjectCmd::OpenProject(path),
            )
            .unwrap();
            assert_eq!(fresh.meshes[&target].indices, s.meshes[&target].indices);
            assert_eq!(
                reopened
                    .scene
                    .iter()
                    .filter(|n| n.visible)
                    .map(|n| n.id)
                    .collect::<Vec<_>>(),
                [target]
            );
        }
    }
}

#[test]
#[ignore = "requires SCAN_CONNECTIVITY_PROJECT with edited source 1 and fine fusion 2"]
fn compare_saved_edit_transfer() {
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let path = std::env::var_os("SCAN_CONNECTIVITY_PROJECT").unwrap();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.into()),
    )
    .unwrap();
    let source = SceneNodeId(1);
    let fine = SceneNodeId(2);
    let base = store.sources_for(source);
    let mut variant = store.sources_for(fine);
    assert_eq!((base.len(), variant.len()), (1, 1));
    let recipe = fusion::recipe(&store, fine).unwrap();
    let measure = |sources: &[sources::TsdfSource], label| {
        let (m, _) = fusion::extract(sources, recipe, scan_slam::MeshTopology::Triangles).unwrap();
        let c = report(label, &m.vertices, &m.indices);
        let mut edges = Vec::with_capacity(m.indices.len() * 3);
        for &[a, b, c] in &m.indices {
            for (i, j) in [(a, b), (b, c), (c, a)] {
                edges.push((i.min(j), i.max(j)));
            }
        }
        edges.sort_unstable();
        let mut length = 0.0;
        let mut overfull = 0;
        for group in edges.chunk_by(|a, b| a == b) {
            if let &[(i, j)] = group {
                let a = m.vertices[i as usize];
                let b = m.vertices[j as usize];
                length += (0..3)
                    .map(|k| f64::from(a[k] - b[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
            } else if group.len() > 2 {
                overfull += 1;
            }
        }
        eprintln!("{label}: boundary={length:.2} mm overfull={overfull}");
        (c[0], m.indices.len(), length)
    };
    let old = measure(&variant, "saved support");
    let t = store.timelines[&source].lock().unwrap();
    let (w, n, faces) = t.thresholds();
    let original = base[0]
        .volume
        .lock()
        .unwrap()
        .extract_mesh_filtered(w, n, faces)
        .vertices;
    let (mut cloud, faces) = {
        let v = variant[0].volume.lock().unwrap();
        assert!(v.voxel_size_mm < t.voxel);
        let m = v.extract_mesh_filtered(
            1.,
            fusion::support(recipe).unwrap(),
            if recipe[18] == 1 { 12 } else { 0 },
        );
        let cloud = scan_api::PointCloudBuffer {
            positions: m.vertices,
            point_spacing_mm: v.voxel_size_mm,
            ..Default::default()
        };
        (cloud, m.indices)
    };
    let mut kept = vec![false; cloud.positions.len()];
    let indices =
        crate::live::history::transfer_edits(&mut cloud, original, &base[0].support, t.voxel)
            .unwrap()
            .unwrap();
    for i in indices {
        kept[i] = true;
    }
    // Track the same edge IDs across masking, before coincident-vertex welding.
    let mut incidence = std::collections::HashMap::<_, (usize, usize)>::new();
    for [a, b, c] in faces {
        let inside = [a, b, c].iter().all(|&i| kept[i as usize]);
        for (i, j) in [(a, b), (b, c), (c, a)] {
            if kept[i as usize] && kept[j as usize] {
                let count = incidence.entry((i.min(j), i.max(j))).or_default();
                count.0 += 1;
                count.1 += usize::from(inside);
            }
        }
    }
    let existing = incidence.values().filter(|&&v| v == (1, 1)).count();
    let cut = incidence
        .values()
        .filter(|&&(a, b)| a > 1 && b == 1)
        .count();
    let overfull = incidence.values().filter(|&&(_, b)| b > 2).count();
    eprintln!("pre-weld: original boundary={existing} cut boundary={cut} overfull={overfull}");
    drop(incidence);
    variant[0].support = cloud.positions;
    let new = measure(&variant, "current support");
    assert!(new.0 * 10 > new.1 * 9 && new.0 > old.0);
    assert!(new.2 < old.2);
}

#[test]
fn variable_spacing_connectivity() {
    let mut s = SceneStore::new();
    let id = s.alloc_id();
    let mut positions = vec![];
    for i in -48..=48 {
        for j in -32..=32 {
            let step = if i < 0 {
                1
            } else if i < 24 {
                2
            } else {
                4
            };
            if i % step == 0 && j % step == 0 {
                positions.push([i as f32 * 0.2, j as f32 * 0.2, 0.07]);
            }
        }
    }
    let mut a = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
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
    s.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            normals: vec![[0., 0., 1.]; positions.len()],
            positions,
            revision: 1,
            ..Default::default()
        }),
    );
    let r = FusionRequest {
        source: id,
        epoch: 0,
        cursor: 0,
        revision: 1,
        voxel: 0.25,
        band: 0.5,
        support: 1,
        filter: false,
        raster: 0.,
        optimize: false,
        robust: false,
        v2: None,
        local_normals: false,
        balance: false,
    };
    handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    )
    .unwrap();
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionModel(r, rev)).unwrap();
    let m = &s.meshes[&a.active_node.unwrap()];
    let check = |m: &MeshBuffer| {
        let c = report("variable", &m.positions, &m.indices);
        assert_eq!(c.len(), 1);
        assert!(m.positions.iter().all(|p| (p[2] - 0.07).abs() < 0.01));
        let mut area = 0.;
        for &[a, b, c] in &m.indices {
            let [u, v, w] = [a, b, c].map(|i| m.positions[i as usize]);
            area += ((v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])).abs() * 0.5;
        }
        assert!(
            (0.95..1.10).contains(&(area / (19.2 * 12.8))),
            "area={area}"
        );
        assert!(
            m.indices
                .iter()
                .flatten()
                .any(|&i| m.positions[i as usize][0] > 9.),
            "coarse end missing"
        );
    };
    check(m);
    assert!(s.undo(&mut a, &mut vec![]));
    s.mesh_resolution = ResolutionMode::Fixed { voxel_mm: 0.25 };
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], part(id, false)).unwrap();
    check(&s.meshes[&a.active_node.unwrap()]);
}

#[test]
fn variable_scanline_spacing_does_not_split_a_sheet_or_bridge_a_cut() {
    // Along a scan line several points can be closer than the next line.
    // The regular dense area also contains a real slot of the same width
    // as one coarse row interval. A global radius cannot distinguish them.
    let points: Vec<_> = (-64..=64)
        .filter(|&y: &i32| {
            if y < 0 {
                (y + 32).abs() >= 4 && y % 2 == 0
            } else {
                y % 8 == 0
            }
        })
        .flat_map(|y| (-48..=48).map(move |x| [x as f64 * 0.1, y as f64 * 0.1, 0.07]))
        .collect();
    let mut v = scan_slam::TsdfVolume::new(0.2);
    v.integrate_oriented_cloud(&points, &vec![[0., 0., 1.]; points.len()], None, 2.)
        .unwrap();
    let m = v.extract_mesh(1.);
    let c = report("rows", &m.vertices, &m.indices);
    assert_eq!(c.len(), 2);
    assert!(
        m.indices
            .iter()
            .flatten()
            .any(|&i| m.vertices[i as usize][1] > 6.),
        "coarse rows have no faces"
    );
    for tri in &m.indices {
        let y = tri.map(|i| m.vertices[i as usize][1]);
        assert!(y.iter().all(|&v| v < -3.2) || y.iter().all(|&v| v > -3.2));
    }
}

#[test]
fn variable_spacing_keeps_parallel_sheets_and_bore_separate() {
    let mut pts = vec![];
    for z in [0.07, 1.57] {
        for x in -24..=24 {
            for y in -24..=24 {
                let step = if x < 0 { 1 } else { 2 };
                if x % step == 0 && y % step == 0 && x * x + y * y >= 64 {
                    let jitter = 0.01 * ((x * 37 + y * 13) as f64).sin();
                    pts.push([x as f64 * 0.3 + jitter, y as f64 * 0.3 - jitter, z]);
                }
            }
        }
    }
    let mut v = scan_slam::TsdfVolume::new(0.25);
    v.integrate_oriented_cloud(&pts, &vec![[0., 0., 1.]; pts.len()], None, 2.)
        .unwrap();
    let m = v.extract_mesh(1.);
    assert_eq!(report("bore", &m.vertices, &m.indices).len(), 2);
    for f in &m.indices {
        let tri = f.map(|i| m.vertices[i as usize]);
        assert!(
            tri.iter()
                .all(|p| p[0].hypot(p[1]) > 1.8 && (p[2] - tri[0][2]).abs() < 0.01)
        );
        assert!(
            tri.iter()
                .all(|p| (p[0] - tri[0][0]).hypot(p[1] - tri[0][1]) < 0.5)
        );
    }
}

#[test]
fn fine_replay_preserves_continuity_and_deliberate_slot() {
    let mut s = SceneStore::new();
    let id = s.alloc_id();
    let mut t = crate::timeline::Timeline::new(0.5, 2., [0; 32], scan_api::NoiseFilter::Off);
    let pts: Vec<_> = (-40..=40)
        .flat_map(|x| (-24..=24).map(move |y| [x as f64 * 0.2, y as f64 * 0.2, 0.07]))
        .collect();
    t.push(
        1,
        false,
        pts.clone(),
        vec![[0., 0., 1.]; pts.len()],
        None,
        vec![],
        None,
    );
    let v = t.rebuild(t.cursor).unwrap();
    let m = v.extract_mesh(1.);
    let mut a = AppStateSnapshot {
        active_node: Some(id),
        ..Default::default()
    };
    a.scene.push(SceneNode {
        id,
        name: "Slotted plate".into(),
        kind: SceneNodeKind::PointCloud,
        visible: true,
        locked: false,
        vertex_count: m.vertices.len(),
        triangle_count: 0,
        transform: identity_mat4(),
        bounds_mm: compute_bounds(&m.vertices),
    });
    let positions = m
        .vertices
        .into_iter()
        .filter(|p| p[0].abs() > 0.6)
        .collect();
    s.clouds.insert(
        id,
        Arc::new(PointCloudBuffer {
            positions,
            revision: 1,
            point_spacing_mm: 0.5,
            ..Default::default()
        }),
    );
    s.volumes.insert(id, Arc::new(std::sync::Mutex::new(v)));
    s.timelines.insert(id, Arc::new(std::sync::Mutex::new(t)));
    let r = FusionRequest {
        source: id,
        epoch: 0,
        cursor: 1,
        revision: 1,
        voxel: 0.2,
        band: 0.4,
        support: 1,
        filter: false,
        raster: 0.,
        optimize: false,
        robust: false,
        v2: None,
        local_normals: false,
        balance: false,
    };
    handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    )
    .unwrap();
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionModel(r, rev)).unwrap();
    let m = &s.meshes[&a.active_node.unwrap()];
    let c = report("slot", &m.positions, &m.indices);
    assert_eq!(c.len(), 2);
    assert!(c[1] > 2500);
    assert!(m.indices.iter().all(|face| {
        let x = face.map(|i| m.positions[i as usize][0]);
        x.iter().all(|&x| x > 0.6) || x.iter().all(|&x| x < -0.6)
    }));
}
