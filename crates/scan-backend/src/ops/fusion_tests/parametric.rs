use super::*;
use scan_api::{ParametricMesh, RebuildAction};

fn edit(
    a: &AppStateSnapshot,
    old: &ParametricMesh,
    draft: &ParametricMesh,
    action: RebuildAction,
) -> MeshCmd {
    MeshCmd::Rebuild {
        project_epoch: a.project_epoch,
        expected: Box::new(old.clone()),
        draft: Box::new(draft.clone()),
        action,
    }
}

#[test]
fn ultra_replays_original_branch_and_rebuilds_saved_model() {
    let (mut s, mut a, mut r) = fixture(2);
    let input = s.clouds[&r.source].clone();
    s.timelines[&r.source].lock().unwrap().noise = NoiseFilter::Adaptive;
    r.v2 = Some(scan_api::FusionV2 {
        ultra: true,
        supported: true,
        isolated: false,
        outliers: false,
        ..Default::default()
    });
    r.voxel = 0.1;
    r.band = 0.2;
    let result = handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    );
    if scan_api::memory::MemoryReading::read()
        .is_none_or(|m| m.available_mib * 1048576 <= 8_000_000_000)
    {
        assert!(result.unwrap_err().contains("RAM"));
        eprintln!("Ultra: RAM gate only; not enough available memory for integration");
        return;
    }
    result.unwrap();
    let preview = a.fusion_preview.clone().unwrap();
    assert_eq!(preview.frames, 2);
    assert_eq!(preview.cloud.point_spacing_mm, r.voxel);
    assert_eq!((preview.isolated_removed, preview.outliers_removed), (0, 0));
    let mut stale = r;
    stale.v2.as_mut().unwrap().ultra = false;
    assert!(handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionApply(stale)).is_err());
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionModel(r, preview.cloud.revision),
    );
    assert!(Arc::ptr_eq(&input, &s.clouds[&r.source]));
    let source = a.parametric[0].source;
    assert!(
        !s.merged_sources[&source][0]
            .volume
            .lock()
            .unwrap()
            .metric_noise_enabled()
    );
    let record = fusion::recipe(&s, source).unwrap();
    let history: serde_json::Value = serde_json::from_slice(&record[27..]).unwrap();
    assert_eq!(history["v2"]["ultra"], true);
    assert_eq!(history["v2"]["supported"], true);
    assert_eq!(history["ultra_plan"]["length_um"], 12000);
    assert!(history["ultra_plan"]["plan_bytes"].as_u64().unwrap() >= preview.bytes as u64);
    let path = std::env::temp_dir().join(format!("ultra-{}.raptor-proj", std::process::id()));
    for c in [
        ProjectCmd::SaveProject(path.clone()),
        ProjectCmd::OpenProject(path.clone()),
    ] {
        handle_project_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    std::fs::remove_file(path).unwrap();
    let old = a.parametric[0].clone();
    assert_eq!(old.fusion.unwrap().v2, r.v2);
    let mut draft = old.clone();
    draft
        .fusion
        .as_mut()
        .unwrap()
        .v2
        .as_mut()
        .unwrap()
        .radius_mm = 0.3;
    for action in [RebuildAction::Preview, RebuildAction::Apply] {
        let c = edit(&a, &old, &draft, action);
        cmd(&mut s, &mut a, c);
    }
    assert_eq!(a.parametric[0].fusion, draft.fusion);
    assert_ne!(a.parametric[0].source, old.source);
}

#[test]
fn parametric_paint_preview_and_rebuild() {
    let (mut s, mut a, r) = fixture(2);
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    let old = a.parametric[0].clone();
    let mesh = s.meshes[&old.target].clone();
    let mut draft = old.clone();
    draft.paint.iterations = 2;
    draft.paint.regions.push(scan_api::PaintRegion {
        detail_mm: None,
        name: "Schrift".into(),
        protect: true,
        strokes: vec![scan_api::PaintStroke {
            erase: false,
            radius_mm: 0.3,
            samples: vec![(mesh.positions[0], mesh.normals[0])],
        }],
    });
    for action in [RebuildAction::Preview, RebuildAction::Apply] {
        let c = edit(&a, &old, &draft, action);
        cmd(&mut s, &mut a, c);
        if action == RebuildAction::Preview {
            assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
            let delta = &a.rebuild_preview.as_ref().unwrap().displacement;
            assert_eq!(delta.len(), mesh.positions.len());
            assert_eq!(delta[0], 0.);
            assert!(delta.iter().any(|d| *d > 0.));
        }
    }
    let changed = &s.meshes[&old.target];
    assert_eq!(changed.positions[0], mesh.positions[0]);
    assert_ne!(changed.positions, mesh.positions);
    assert_eq!(a.parametric[0].paint, draft.paint);
    assert!(a.parametric[0].direct);
    assert!(s.undo(&mut a, &mut vec![]));
    assert_eq!(s.meshes[&old.target].positions, mesh.positions);
    assert!(a.parametric[0].paint.regions.is_empty());
    assert!(s.redo(&mut a, &mut vec![]));
    let path = std::env::temp_dir().join(format!("paint-test-{}.raptor-proj", std::process::id()));
    for c in [
        ProjectCmd::SaveProject(path.clone()),
        ProjectCmd::OpenProject(path.clone()),
    ] {
        handle_project_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    std::fs::remove_file(path).unwrap();
    assert_eq!(a.parametric[0].paint, draft.paint);
    let mut reset = a.parametric[0].clone();
    reset.paint = Default::default();
    let c = edit(&a, &a.parametric[0], &reset, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    assert_eq!(s.meshes[&old.target].positions, mesh.positions);
}

#[test]
fn parametric_exact_region_survives_smoothing_twice() {
    let (mut s, mut a, r) = fixture(2);
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    let old = a.parametric[0].clone();
    let mesh = s.meshes[&old.target].clone();
    let mut draft = old.clone();
    draft.paint.regions.push(scan_api::PaintRegion {
        detail_mm: None,
        name: "Lasso".into(),
        protect: false,
        strokes: vec![scan_api::PaintStroke {
            radius_mm: 0.,
            erase: false,
            samples: vec![(mesh.positions[0], mesh.normals[0])],
        }],
    });
    for i in [3, 1] {
        draft.paint.iterations = i;
        let c = edit(&a, &a.parametric[0], &draft, RebuildAction::Apply);
        cmd(&mut s, &mut a, c);
        draft = a.parametric[0].clone();
        let current = &s.meshes[&old.target];
        assert_eq!(draft.paint.mask(current)[0], Some(0));
        if i == 3 {
            let path = std::env::temp_dir()
                .join(format!("exact-paint-{}.raptor-proj", std::process::id()));
            for c in [
                ProjectCmd::SaveProject(path.clone()),
                ProjectCmd::OpenProject(path.clone()),
            ] {
                handle_project_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
            }
            std::fs::remove_file(path).unwrap();
            draft = a.parametric[0].clone();
            assert_eq!(draft.paint.mask(&s.meshes[&old.target])[0], Some(0));
        }
    }
}

#[test]
fn detail_field_respects_branch_crop_and_replay_guards() {
    let (mut s, mut a, r) = fixture(2);
    let roi = [[0., 0., 0.4]];
    let local = fusion::detail_field(&mut s, &mut a, r, 0.3, &roi).unwrap();
    let m = local.extract_mesh_filtered(1., 2, 0);
    assert!(!m.vertices.is_empty());
    assert!(
        m.vertices
            .iter()
            .all(|p| p[0].abs() < 4. && p[1].abs() < 4.)
    );
    assert!(a.fusion_preview.is_none());
    assert!(fusion::detail_field(&mut s, &mut a, r, 0.9, &roi).is_err());
    let mut stale = r;
    stale.cursor -= 1;
    assert!(fusion::detail_field(&mut s, &mut a, stale, 0.3, &roi).is_err());
    Arc::make_mut(s.clouds.get_mut(&r.source).unwrap())
        .positions
        .pop();
    assert!(fusion::detail_field(&mut s, &mut a, r, 0.3, &roi).is_err());
}

#[test]
fn measured_region_replays_only_supported_vertices() {
    let (mut s, mut a, r) = fixture(2);
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    let old = a.parametric[0].clone();
    let mesh = s.meshes[&old.target].clone();
    let mut draft = old.clone();
    let idx = mesh
        .positions
        .iter()
        .position(|p| p[0].abs() < 0.5 && p[1].abs() < 0.5)
        .unwrap();
    draft.paint.regions.push(scan_api::PaintRegion {
        name: "Detail".into(),
        detail_mm: Some(0.45),
        protect: true,
        strokes: vec![scan_api::PaintStroke {
            radius_mm: 2.,
            erase: false,
            samples: vec![(mesh.positions[idx], mesh.normals[idx])],
        }],
    });
    let c = edit(&a, &old, &draft, RebuildAction::ProbeDetail(0));
    cmd(&mut s, &mut a, c);
    let probe = a.rebuild_preview.as_ref().unwrap();
    assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    let scores = probe.detail_scores.clone();
    assert!(scores.len() >= 2);
    assert!(
        scores
            .windows(2)
            .all(|p| p[0].0 < p[1].0 && p[0].2 == p[1].2)
    );
    assert_eq!(
        scores.iter().find(|p| p.0 == 0.45).unwrap().1,
        probe.detail_status.iter().filter(|&&f| f == 1).count()
    );
    let c = edit(&a, &old, &draft, RebuildAction::Preview);
    cmd(&mut s, &mut a, c);
    let p = a.rebuild_preview.as_ref().unwrap();
    assert!(p.detail_scores.is_empty());
    let mask = draft.paint.mask(&mesh);
    assert_eq!(p.detail_status.len(), mask.len());
    assert!(p.detail_status.contains(&1));
    assert!(p.displacement.iter().any(|d| *d > 0.));
    for (i, &flag) in p.detail_status.iter().enumerate() {
        assert_eq!(flag != 0, mask[i].is_some());
        if flag != 1 {
            assert_eq!(p.displacement[i], 0.);
        }
    }
    assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    let c = edit(&a, &old, &draft, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    let result = &s.meshes[&old.target];
    assert_eq!(result.indices, mesh.indices);
    assert!(
        mask.iter()
            .enumerate()
            .all(|(i, m)| m.is_some() || result.positions[i] == mesh.positions[i])
    );
    assert!(s.undo(&mut a, &mut vec![]));
    assert_eq!(s.meshes[&old.target].positions, mesh.positions);
}

#[test]
#[ignore = "requires private SCAN_PAINT_ROI/samples.bin from private_roi_sweep"]
fn private_measured_region() {
    use std::io::Read;
    fn take<const N: usize>(r: &mut &[u8]) -> [u8; N] {
        let mut v = [0; N];
        r.read_exact(&mut v).unwrap();
        v
    }
    let path = std::path::PathBuf::from(std::env::var_os("SCAN_PAINT_ROI").unwrap());
    let bytes = std::fs::read(path.join("samples.bin")).unwrap();
    let mut file = bytes.as_slice();
    assert_eq!(&take::<8>(&mut file), b"ROIF64V1");
    let mut journal = Timeline::new(0.25, 2., [0; 32], NoiseFilter::Classic);
    assert_eq!(f32::from_le_bytes(take(&mut file)), journal.thresholds().0);
    while !file.is_empty() {
        let prune = take::<1>(&mut file)[0] != 0;
        let n = u64::from_le_bytes(take(&mut file));
        let mut points = vec![];
        let mut rays = vec![];
        for _ in 0..n {
            points.push(std::array::from_fn(|_| f64::from_le_bytes(take(&mut file))));
            rays.push(std::array::from_fn(|_| f64::from_le_bytes(take(&mut file))));
        }
        journal.push(
            journal.cursor as i64,
            prune,
            points,
            rays,
            None,
            vec![],
            None,
        );
    }
    assert_eq!(journal.cursor, 3854);
    let (mut s, mut a, mut r) = fixture(2);
    r.cursor = journal.cursor;
    let volume = journal.rebuild(r.cursor).unwrap();
    let base = volume.extract_mesh(1.);
    let cloud = Arc::make_mut(s.clouds.get_mut(&r.source).unwrap());
    cloud.positions = base.vertices;
    cloud.normals = base.normals;
    a.scene[0].vertex_count = cloud.positions.len();
    a.scene[0].bounds_mm = compute_bounds(&cloud.positions);
    journal.geometry = crate::live::history::geometry(cloud);
    s.timelines.insert(r.source, Arc::new(Mutex::new(journal)));
    s.volumes.insert(r.source, Arc::new(Mutex::new(volume)));
    r.local_normals = true;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    let old = a.parametric[0].clone();
    let mesh = s.meshes[&old.target].clone();
    let mut draft = old.clone();
    for c in [
        [-103., -31., -116.],
        [-110., -29., -38.],
        [-124., -28., 31.],
    ] {
        let dist = |i: usize| {
            (0..3)
                .map(|k| (mesh.positions[i][k] - c[k]).powi(2))
                .sum::<f32>()
        };
        let i = mesh
            .indices
            .iter()
            .flatten()
            .map(|&j| j as usize)
            .min_by(|&i, &j| dist(i).total_cmp(&dist(j)))
            .unwrap();
        assert!(dist(i) < 64.);
        draft.paint.regions.push(scan_api::PaintRegion {
            name: format!("ROI {}", draft.paint.regions.len()),
            detail_mm: Some(0.45),
            protect: true,
            strokes: vec![scan_api::PaintStroke {
                radius_mm: 3.,
                erase: false,
                samples: vec![(mesh.positions[i], mesh.normals[i])],
            }],
        });
    }
    for index in 0..draft.paint.regions.len() {
        let c = edit(&a, &old, &draft, RebuildAction::ProbeDetail(index));
        cmd(&mut s, &mut a, c);
        let probe = a.rebuild_preview.as_ref().unwrap();
        println!("ROI {index} comparison {:?}", probe.detail_scores);
        assert_eq!(probe.detail_probe, Some(index));
        assert!(probe.detail_scores.len() >= 3);
        assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    }
    for (r, mm) in draft.paint.regions.iter_mut().zip([0.60, 0.60, 0.45]) {
        r.detail_mm = Some(mm);
    }
    let c = edit(&a, &old, &draft, RebuildAction::Preview);
    cmd(&mut s, &mut a, c);
    let mixed = a.rebuild_preview.as_ref().unwrap();
    println!(
        "mixed supported {}",
        mixed.detail_status.iter().filter(|&&f| f == 1).count()
    );
    assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    for detail in [0.30, 0.45, 0.60] {
        for r in &mut draft.paint.regions {
            r.detail_mm = Some(detail);
        }
        let c = edit(&a, &old, &draft, RebuildAction::Preview);
        cmd(&mut s, &mut a, c);
        let preview = a.rebuild_preview.as_ref().unwrap();
        let mut counts = [0usize; scan_api::detail_status::COUNT];
        for (&d, &status) in preview
            .displacement
            .iter()
            .zip(preview.detail_status.iter())
        {
            counts[status as usize] += 1;
            if status != 1 {
                assert_eq!(d, 0.);
            }
        }
        println!(
            "detail={detail} status={counts:?}, max displacement={} mm",
            preview.displacement.iter().copied().fold(0f32, f32::max)
        );
        assert_eq!(counts.iter().sum::<usize>(), mesh.positions.len());
        assert!(counts[1] > 0);
        assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    }
    let a_before_copy = a.rebuild_preview.as_ref().unwrap().detail_status.clone();
    let c = edit(&a, &old, &draft, RebuildAction::AdaptiveCopy);
    cmd(&mut s, &mut a, c);
    let id = a.active_node.unwrap();
    assert_ne!(id, old.target);
    assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    let copy = &s.meshes[&id];
    let added = copy.positions.len() - mesh.positions.len();
    assert!(added > 0);
    let flags = &a_before_copy;
    for tri in &copy.indices {
        if tri.iter().any(|&v| v as usize >= mesh.positions.len()) {
            for i in tri
                .iter()
                .map(|&v| v as usize)
                .filter(|&v| v < mesh.positions.len())
            {
                assert_eq!(
                    flags[i],
                    scan_api::detail_status::SUPPORTED,
                    "Refinement crossed unsupported corner"
                );
            }
        }
    }
    assert_eq!(copy.indices.len(), mesh.indices.len() + 2 * added);
    assert_eq!(copy.positions.len(), copy.normals.len());
    assert!(!a.parametric.iter().any(|r| r.target == id));
    println!(
        "adaptive copy: {added} extra vertices, {} triangles",
        copy.indices.len()
    );
    assert!(s.undo(&mut a, &mut vec![]));
    assert!(!s.meshes.contains_key(&id));
}

#[test]
fn parametric_direct_model_keeps_unfiltered_surface() {
    let (mut s, mut a, r) = fixture(2);
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let rev = a.fusion_preview.as_ref().unwrap().cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    let old = a.parametric.first().expect("direct model recipe").clone();
    let original = s.meshes[&old.target].clone();
    let c = edit(&a, &old, &old, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    assert_eq!(s.meshes[&old.target].positions, original.positions);
    assert_eq!(s.meshes[&old.target].indices, original.indices);
    let mut draft = a.parametric[0].clone();
    draft.goals.surface_smoothness = 0.4;
    let c = edit(&a, &a.parametric[0], &draft, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    assert_eq!(a.mesh_report_node, Some(old.target));
}

#[test]
fn parametric_transaction() {
    let (mut s, mut a, r) = fixture(2);
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let source = a.active_node.unwrap();
    cmd(
        &mut s,
        &mut a,
        MeshCmd::PartMesh {
            source,
            goals: MeshGoals::METROLOGY,
            topology: Default::default(),
            method: Default::default(),
            max_perimeter_mm: 0.,
            solid: false,
            main_only: false,
        },
    );
    let old = a.parametric[0].clone();
    assert_eq!(old.fusion, Some(r));
    let mesh = s.meshes[&old.target].clone();
    let mut draft = old.clone();
    draft.goals.surface_smoothness = 0.3;
    for action in [
        RebuildAction::Preview,
        RebuildAction::Discard,
        RebuildAction::Variant,
    ] {
        let c = edit(&a, &old, &draft, action);
        cmd(&mut s, &mut a, c);
        assert_eq!(
            a.rebuild_preview.is_some(),
            action == RebuildAction::Preview
        );
        assert!(Arc::ptr_eq(&mesh, &s.meshes[&old.target]));
    }
    let variant = a.active_node.unwrap();
    assert_ne!(variant, old.target);
    let sibling = s.meshes[&variant].clone();
    assert_eq!(a.parametric.len(), 2);
    draft.fusion.as_mut().unwrap().voxel = 0.2;
    let c = edit(&a, &old, &draft, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    assert_eq!(a.active_node, Some(old.target));
    assert!(Arc::ptr_eq(&sibling, &s.meshes[&variant]));
    assert_ne!(s.meshes[&old.target].revision, mesh.revision);
    let new = a
        .parametric
        .iter()
        .find(|p| p.target == old.target)
        .unwrap()
        .clone();
    assert_ne!(new.source, source);
    assert_eq!(new.fusion, draft.fusion);
    let c = edit(&a, &old, &draft, RebuildAction::Apply);
    assert!(handle_mesh_cmd(&mut s, &mut a, &mut vec![], c).is_err());
    assert!(s.undo(&mut a, &mut vec![]));
    assert!(a.parametric.contains(&old));
    assert!(!s.clouds.contains_key(&new.source));
    assert!(s.redo(&mut a, &mut vec![]));
    assert!(a.parametric.contains(&new));
    let mut invalid = new.clone();
    invalid.max_perimeter_mm = f32::NAN;
    let c = edit(&a, &new, &invalid, RebuildAction::Apply);
    let current = s.meshes[&old.target].clone();
    assert!(handle_mesh_cmd(&mut s, &mut a, &mut vec![], c).is_err());
    assert!(Arc::ptr_eq(&current, &s.meshes[&old.target]));
    let path = std::env::temp_dir().join(format!("rebuild-{}.raptor-proj", std::process::id()));
    for c in [
        ProjectCmd::SaveProject(path.clone()),
        ProjectCmd::OpenProject(path.clone()),
    ] {
        handle_project_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    std::fs::remove_file(path).unwrap();
    let loaded = a
        .parametric
        .iter()
        .find(|p| p.target == old.target)
        .unwrap()
        .clone();
    assert!(loaded.enabled);
    let mut again = loaded.clone();
    again.fusion.as_mut().unwrap().voxel = 0.25;
    let c = edit(&a, &loaded, &again, RebuildAction::Apply);
    cmd(&mut s, &mut a, c);
    assert_eq!(a.active_node, Some(old.target));
    assert_eq!(a.parametric.len(), 2);
}
