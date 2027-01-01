use super::*;
mod parametric;
mod finish;

#[test]
#[ignore = "requires ODS_FUSION_DERIVED; read-only 0.1 mm memory regression"]
fn replay_memory_from_derived() {
    let file = std::fs::File::open(std::env::var_os("ODS_FUSION_DERIVED").unwrap()).unwrap();
    let mut reader = scan_io::derived::DerivedReader::open(std::io::BufReader::new(file)).unwrap();
    let (mut s, mut a, mut r) = fixture(1);
    let mut t = Timeline::new(0.2, 2., [3; 32], NoiseFilter::Classic);
    t.geometry = crate::live::history::geometry(&s.clouds[&r.source]);
    while let Some(record) = reader.next_record().unwrap() {
        let Some(frame) = record.frame() else { continue };
        if frame.tracking_quality <= 0. || !frame.pose.iter().all(|v| v.is_finite()) {
            continue;
        }
        let pose = crate::live::pose_guard::decode(frame.pose.map(f64::from));
        let points: Vec<_> = frame.points.iter().map(|p| pose.transform_point(p.map(f64::from))).collect();
        let rays = points.iter().map(|&p| scan_slam::math::normalize(scan_slam::math::sub(pose.t, p))).collect();
        t.push(frame.timestamp_us, false, points, rays, None, vec![], None);
    }
    r.cursor = t.cursor;
    r.voxel = 0.1;
    r.band = 0.2;
    if std::env::var_os("ODS_FUSION_V2").is_some() {
        r.v2 = Some(scan_api::FusionV2::default());
    } else {
        r.support = 2;
    }
    s.timelines.insert(r.source, Arc::new(Mutex::new(t)));
    fusion::preview(&mut s, &mut a, r, Default::default()).unwrap();
    let preview = a.fusion_preview.unwrap();
    eprintln!("{} frames, {} surface points, {} MiB TSDF", preview.frames, preview.full, preview.bytes >> 20);
    assert_eq!(preview.frames, r.cursor);
    assert!(preview.full > 0);
}

#[test]
fn ultra_requires_original_laser_frames() {
    let (mut s, mut a, mut r) = fixture(1);
    r.v2 = Some(scan_api::FusionV2 {
        ultra: true,
        isolated: false,
        outliers: false,
        ..Default::default()
    });
    Arc::get_mut(&mut s.timelines[&r.source].lock().unwrap().frames[0])
        .unwrap()
        .laser = None;
    let error = handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    )
    .unwrap_err();
    assert!(error.contains("Laser"), "{error}");
    assert!(a.fusion_preview.is_none());
}

#[test]
fn ultra_fine_grid_uses_journal_not_coarse_preview() {
    let (mut s, mut a, mut r) = fixture(1);
    // A small synthetic part in the journal, deliberately unrelated to the
    // 12 mm preview so that resampling the latter would fail this check.
    for frame in &mut s.timelines[&r.source].lock().unwrap().frames {
        for p in &mut Arc::get_mut(frame).unwrap().points {
            *p = p.map(|x| x * 0.1);
        }
    }
    r.voxel = 0.02;
    r.band = 0.06;
    r.v2 = Some(scan_api::FusionV2 {
        ultra: true,
        isolated: false,
        outliers: false,
        radius_mm: 0.05,
        supported: false,
    });
    let result = handle_mesh_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        MeshCmd::FusionPreview(r, Default::default()),
    );
    if scan_api::memory::MemoryReading::read()
        .is_none_or(|m| m.available_mib * 1048576 <= 16_000_000_000)
    {
        assert!(result.unwrap_err().contains("RAM"));
        eprintln!("Ultra: RAM gate only; not enough available memory for 20 µm");
        return;
    }
    result.unwrap();
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let id = a.active_node.unwrap();
    let cloud = &s.clouds[&id];
    assert!(!cloud.positions.is_empty());
    assert!(cloud.positions.iter().all(|p| p[0].abs() < 0.7));
    assert_eq!(
        s.merged_sources[&id][0]
            .volume
            .lock()
            .unwrap()
            .voxel_size_mm,
        0.02
    );
    eprintln!(
        "Ultra 20 µm: {} points from two synthetic frames",
        cloud.positions.len()
    );
}

#[test]
fn fusion_graph() {
    let shape: Vec<_> = (0..180)
        .map(|i| [(i % 11) as f64, (i / 11) as f64, ((i * 37) % 13) as f64])
        .collect();
    let mut frames: Vec<Vec<_>> = (0..4)
        .map(|k| {
            shape
                .iter()
                .map(|p| [p[0] + k as f64 * 0.06, p[1], p[2]])
                .collect()
        })
        .collect();
    let (poses, _, _) = fusion::solve(&frames, &Default::default()).unwrap();
    assert_eq!(poses[0], Pose3::identity());
    for (i, p) in poses.iter().enumerate() {
        assert!((p.transform_point(frames[i][30])[0] - shape[30][0]).abs() < 0.005);
    }
    for p in &mut frames[0] {
        p[0] += 50.;
    }
    assert!(fusion::solve(&frames, &Default::default()).is_err());
    for f in &mut frames {
        *f = shape.iter().map(|p| [p[0], p[1], 0.]).collect();
    }
    assert!(fusion::solve(&frames, &Default::default()).is_err());
}
#[test]
fn fusion_wall() {
    let p = vec![
        [0.1, 0.1, 0.1],
        [0.2, 0.1, 0.1],
        [0.1, 0.1, 0.2],
        [0.1, 0.2, 0.1],
    ];
    let n = vec![[0., 0., 1.], [0., 0., 1.], [0., 0., -1.], [1., 0., 0.]];
    assert_eq!(fusion::owners(&p, &n, 1., 0.05), [0, 0, 2, 3]);
}
use crate::timeline::{LaserDetail, Timeline};
mod crop;
use scan_api::{FusionRequest, MeshCmd, MeshGoals, NoiseFilter, ProjectCmd};
use std::sync::Mutex;
fn fixture(n: usize) -> (SceneStore, AppStateSnapshot, FusionRequest) {
    let mut s = SceneStore::new();
    let id = s.alloc_id();
    let mut t = Timeline::new(0.25, 2., [3; 32], NoiseFilter::Off);
    let mut pts = vec![];
    for x in -30..=30 {
        for y in -30..=30 {
            let u = x as f64 * 0.2;
            pts.push([u, y as f64 * 0.2, 0.07 + 0.35 * (u * 2.).cos()]);
        }
    }
    for i in 0..=n {
        if i == 2 {
            t.cursor = 1;
        }
        t.push(
            i as i64,
            false,
            pts.clone(),
            vec![[0., 0., 1.]; pts.len()],
            None,
            vec![],
            Some(Box::new(LaserDetail {
                pose: [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 200.],
                ids: vec![0; pts.len()],
                marker_rms_mm: None,
            })),
        );
    }
    let v = t.rebuild(t.cursor).unwrap();
    let m = v.extract_mesh(1.);
    let positions = m.vertices;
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
            positions,
            revision: 1,
            ..Default::default()
        }),
    );
    t.geometry = crate::live::history::geometry(&s.clouds[&id]);
    s.volumes.insert(id, Arc::new(Mutex::new(v)));
    s.timelines.insert(id, Arc::new(Mutex::new(t)));
    (
        s,
        a,
        FusionRequest {
            source: id,
            epoch: 0,
            cursor: n + 1,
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
        },
    )
}
fn cmd(s: &mut SceneStore, a: &mut AppStateSnapshot, c: MeshCmd) {
    handle_mesh_cmd(s, a, &mut vec![], c).unwrap()
}
fn mesh(s: &mut SceneStore, a: &mut AppStateSnapshot, id: SceneNodeId) -> Arc<MeshBuffer> {
    cmd(
        s,
        a,
        MeshCmd::GoalMesh {
            source: id,
            goals: MeshGoals::METROLOGY,
            topology: None,
            method: None,
        },
    );
    let derived_import = fusion::recipe(s, id).is_some_and(fusion::from_import);
    assert_eq!(a.mesh_report.as_ref().unwrap().used_retained_volume, !derived_import);
    if derived_import {
        assert!(a.selected_archive_detail.is_none());
    }
    s.meshes[&a.active_node.unwrap()].clone()
}
#[test]
fn fusion_cut_reduces_blocks_without_changing_retained_surface() {
    // Compare with a complete replay followed by the original exact owner mask.
    for (pitch, filter) in [(0.125, false), (0.25, true)] {
        let (mut s, mut a, mut r) = fixture(4);
        r.voxel = pitch;
        r.band = 2. * pitch;
        r.balance = true;
        r.robust = true;
        r.filter = filter;
        let id = r.source;
        let original = s.clouds[&id].positions.clone();
        {
            let mut t = s.timelines[&id].lock().unwrap();
            for f in &mut t.frames {
                let f = Arc::get_mut(f).unwrap();
                f.colors = Some((0..f.points.len()).map(|i| [i as u8, 42, 0]).collect());
            }
        }
        let run = |s: &mut SceneStore, a: &mut AppStateSnapshot, request| {
            cmd(s, a, MeshCmd::FusionPreview(request, Default::default()));
            a.fusion_preview.clone().unwrap()
        };
        let full = run(&mut s, &mut a, r);
        let indices = original
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] > -3.5)
            .map(|(i, _)| i as u32)
            .collect();
        for c in [
            EditCmd::SelectPoints {
                target: id,
                indices,
                additive: false,
                deselect: false,
            },
            EditCmd::DeleteSelectedPoints,
        ] {
            handle_edit_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
        }
        r.revision = s.clouds[&id].revision;
        let mut reference = (*full.cloud).clone();
        crate::live::history::transfer_edits(
            &mut reference,
            original,
            &s.clouds[&id].positions,
            0.25,
        )
        .unwrap();
        let cut = run(&mut s, &mut a, r);
        let rows = |cloud: &PointCloudBuffer| {
            let mut rows: Vec<_> = cloud
                .positions
                .iter()
                .enumerate()
                .map(|(i, &p)| {
                    (
                        p.map(f32::to_bits),
                        cloud.normals[i].map(f32::to_bits),
                        cloud.colors_rgba[i],
                        cloud.quality.as_ref().unwrap()[i].to_bits(),
                    )
                })
                .collect();
            rows.sort_unstable();
            rows
        };
        assert_eq!(cut.frames, full.frames);
        assert!(!reference.positions.is_empty());
        assert!(
            rows(&cut.cloud) == rows(&reference),
            "replay changed retained samples at {pitch}"
        );
        eprintln!("pitch={pitch} full={} cut={}", full.bytes, cut.bytes);
        assert!(
            cut.bytes < full.bytes,
            "removed observations still allocate blocks"
        );
    }
}

#[test]
fn fusion_cut_evidence_excludes_deleted_halo_before_raster() {
    let (mut s, mut a, mut r) = fixture(4);
    // Only the deleted side loses observations in the last two frames.
    for frame in s.timelines[&r.source]
        .lock()
        .unwrap()
        .frames
        .iter_mut()
        .rev()
        .take(2)
    {
        let f = Arc::get_mut(frame).unwrap();
        f.points.retain(|p| p[0] <= 0.);
        f.rays.truncate(f.points.len());
        f.laser.as_mut().unwrap().ids.truncate(f.points.len());
    }
    let indices = s.clouds[&r.source]
        .positions
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] > -1.)
        .map(|(i, _)| i as u32)
        .collect();
    for c in [
        EditCmd::SelectPoints {
            target: r.source,
            indices,
            additive: false,
            deselect: false,
        },
        EditCmd::DeleteSelectedPoints,
    ] {
        handle_edit_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    r.revision = s.clouds[&r.source].revision;
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let full = a.fusion_preview.clone().unwrap();
    assert!(
        (full.evidence[1] - full.frames as f32).abs() < 1e-3,
        "{:?}",
        full.evidence
    );
    r.raster = 1.5;
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let cut = a.fusion_preview.clone().unwrap();
    assert!(cut.cloud.positions.len() < cut.full);
    for (actual, expected) in cut.evidence.into_iter().zip(full.evidence) {
        assert!((actual - expected).abs() < 1e-3);
    }
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let record = fusion::recipe(&s, a.active_node.unwrap()).unwrap();
    let history: serde_json::Value = serde_json::from_slice(&record[27..]).unwrap();
    let saved: [f32; 4] = serde_json::from_value(history["evidence"].clone()).unwrap();
    assert_eq!(saved, cut.evidence);
}

#[test]
fn fusion_v2_separate_radius_reproducible_without_mutating_source() {
    let (mut s, mut a, mut r) = fixture(1);
    let input = s.clouds[&r.source].clone();
    r.local_normals = true;
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let v1 = a.fusion_preview.clone().unwrap();
    r.v2 = Some(scan_api::FusionV2::default());
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let v2 = a.fusion_preview.clone().unwrap();
    assert_ne!(v1.cloud.positions.len(), 0);
    assert!(v1.cloud.positions != v2.cloud.positions);
    assert_eq!(v2.isolated_removed, 0);
    let rev = v2.cloud.revision;
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, rev));
    assert_eq!(a.parametric[0].fusion.unwrap().v2, r.v2);
    assert!(Arc::ptr_eq(&input, &s.clouds[&r.source]));
}

#[test]
fn fusion_v2_does_not_inherit_live_noise_pruning() {
    let (mut s, mut a, mut r) = fixture(0);
    {
        let mut t = s.timelines[&r.source].lock().unwrap();
        t.noise = NoiseFilter::Strict;
        for i in 1..=185 {
            t.push(
                i,
                i == 185,
                vec![[25., 0., 0.]],
                vec![[0., 0., 1.]],
                None,
                vec![],
                None,
            );
        }
        r.cursor = t.cursor;
    }
    r.v2 = Some(scan_api::FusionV2 {
        isolated: false,
        outliers: false,
        ..Default::default()
    });
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    assert!(a.fusion_preview.unwrap().cloud.positions.len() > 1000);
}

#[test]
fn fusion_v2_rejects_bad_radius_and_one_frame() {
    for (n, radius) in [(0, 0.35), (1, 0.), (1, f32::NAN), (1, 1.1)] {
        let (mut s, mut a, mut r) = fixture(n);
        r.v2 = Some(scan_api::FusionV2 {
            radius_mm: radius,
            ..Default::default()
        });
        assert!(fusion::preview(&mut s, &mut a, r, Default::default()).is_err());
        assert!(a.fusion_preview.is_none());
    }
}

#[test]
fn fusion_local_normals_changes_geometry_without_mutating_source() {
    let (mut s, mut a, mut r) = fixture(1);
    let input = s.clouds[&r.source].clone();
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let classic = a.fusion_preview.clone().unwrap();
    r.local_normals = true;
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    let fit = a.fusion_preview.clone().unwrap();
    assert!(classic.cloud.positions != fit.cloud.positions);
    assert_eq!(fit.frames, classic.frames);
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    assert!(Arc::ptr_eq(&input, &s.clouds[&r.source]));
    let record = fusion::recipe(&s, a.active_node.unwrap()).unwrap();
    let history: serde_json::Value = serde_json::from_slice(&record[27..]).unwrap();
    assert_eq!(history["local_normals"], true);
}

#[test]
fn fusion_local_normals_rejects_single_frame() {
    let (mut s, mut a, mut r) = fixture(0);
    r.local_normals = true;
    let error = fusion::preview(&mut s, &mut a, r, Default::default()).unwrap_err();
    assert!(error.contains("zwei Frames"), "{error}");
    assert!(a.fusion_preview.is_none());
}

#[test]
fn fusion_evidence_controls_and_source_cut() {
    let (mut s, mut a, mut r) = fixture(4);
    let mut weights = vec![];
    for (robust, balance) in [(false, false), (true, false), (false, true)] {
        r.robust = robust;
        r.balance = balance;
        cmd(
            &mut s,
            &mut a,
            MeshCmd::FusionPreview(r, Default::default()),
        );
        weights.push(a.fusion_preview.as_ref().unwrap().evidence[0]);
    }
    assert!(
        weights[1] < weights[0] && weights[2] < weights[0],
        "{weights:?}"
    );
    let indices = s.clouds[&r.source]
        .positions
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] > 1.)
        .map(|(i, _)| i as u32)
        .collect();
    for c in [
        EditCmd::SelectPoints {
            target: r.source,
            indices,
            additive: false,
            deselect: false,
        },
        EditCmd::DeleteSelectedPoints,
    ] {
        handle_edit_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    r.revision = s.clouds[&r.source].revision;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let p = a.fusion_preview.as_ref().unwrap();
    assert!(p.cloud.positions.iter().all(|v| v[0] < 1.5));
    assert!(p.cloud.positions.iter().any(|v| v[0] < -4.));
}

#[test]
fn fusion_preserves_reference_role() {
    let (mut s, mut a, r) = fixture(4);
    let marker = DetectedMarker {
        position_mm: [2., 3., 4.], image_uv: [0.; 2], normal: [0., 0., 1.],
        curvature: [0.; 3], distance_mm: 300., diameter_mm: 6., visible: true,
    };
    Arc::make_mut(s.clouds.get_mut(&r.source).unwrap()).markers.push(marker);
    s.timelines[&r.source].lock().unwrap().geometry = crate::live::history::geometry(&s.clouds[&r.source]);
    s.record_marker_roles(r.source, scan_api::MarkerMode::Reference, &[marker], &[scan_api::MarkerRole::Reference]).unwrap();
    cmd(&mut s, &mut a, MeshCmd::FusionPreview(r, Default::default()));
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    assert_eq!(s.marker_roles(a.active_node.unwrap(), &a.markers).1, [scan_api::MarkerRole::Reference]);
}

#[test]
fn fusion_cloned_variant_keeps_its_own_surface_recipe() {
    let (mut s, mut a, mut r) = fixture(4);
    r.raster = 1.5;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let id = a.active_node.unwrap();
    let epoch = a.project_epoch;
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::CloneOriginal { node: id, epoch },
    )
    .unwrap();
    let clone = a.active_node.unwrap();
    assert!(fusion::recipe(&s, clone).is_some());
    assert_eq!(
        mesh(&mut s, &mut a, clone).positions,
        mesh(&mut s, &mut a, id).positions
    );
}

#[test]
fn fusion_guard_scope_and_stale_preview() {
    let (mut s, mut a, r) = fixture(4);
    let preview = || MeshCmd::FusionPreview(r, Default::default());
    Arc::make_mut(s.clouds.get_mut(&r.source).unwrap()).selected = vec![true];
    assert!(handle_mesh_cmd(&mut s, &mut a, &mut vec![], preview()).is_err());
    Arc::make_mut(s.clouds.get_mut(&r.source).unwrap())
        .selected
        .clear();
    cmd(&mut s, &mut a, preview());
    for changed in [
        FusionRequest { epoch: 1, ..r },
        FusionRequest { revision: 2, ..r },
        FusionRequest { voxel: 0.4, ..r },
        FusionRequest { cursor: 1, ..r },
    ] {
        assert!(
            handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionApply(changed)).is_err()
        );
    }
    assert!(!a.can_undo);
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    assert!(a.can_undo);
    assert!(a.fusion_preview.is_none());
    assert_eq!(a.scene.len(), 2);
    assert!(s.undo(&mut a, &mut vec![]));
    assert_eq!(a.scene.len(), 1);
    assert!(a.fusion_preview.is_none());
    assert!(s.redo(&mut a, &mut vec![]));
    assert_eq!(a.scene.len(), 2);
}

#[test]
fn bound_import_fusion_does_not_claim_scan_origin() {
    use scan_api::{CloudSourceKind, UiCommand};
    let (mut s, mut a, mut r) = fixture(4);
    s.timelines.clear();
    s.volumes.clear();
    let input = Arc::make_mut(s.clouds.get_mut(&r.source).unwrap());
    input.normals = vec![[0., 0., 1.]; input.positions.len()];
    r.cursor = 0;
    a.active_node = None;
    a.scene[0].visible = false;
    let bound = |cmd| UiCommand::WithCloudSource {
        source: r.source, project_epoch: r.epoch, revision: r.revision,
        command: Box::new(UiCommand::Mesh(cmd)),
    };
    s.run_cloud_input(&mut a, &mut vec![], bound(MeshCmd::FusionPreview(r, Default::default()))).unwrap();
    assert!(a.active_node.is_none() && !a.scene[0].visible);
    s.run_cloud_input(&mut a, &mut vec![], bound(MeshCmd::FusionApply(r))).unwrap();
    let derived = s.cloud_inputs(&a)[1];
    assert_eq!(derived.kind, CloudSourceKind::Derived);
    assert!(!mesh(&mut s, &mut a, derived.node).indices.is_empty());
    // Legacy FUSION01 wrote original=true even for cursor-zero single surfaces.
    s.originals.remove(&derived.node);
    Arc::make_mut(s.merged_sources.get_mut(&derived.node).unwrap())[0].original = true;
    s.retain_original(&mut a, derived.node, false);
    let path = std::env::temp_dir().join(format!("legacy-oriented-{}.raptor-proj", std::process::id()));
    handle_project_cmd(&mut s, &mut a, &mut vec![], ProjectCmd::SaveProject(path.clone())).unwrap();
    handle_project_cmd(&mut s, &mut a, &mut vec![], ProjectCmd::OpenProject(path.clone())).unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(s.cloud_inputs(&a)[1].kind, CloudSourceKind::Derived);
    assert!(!mesh(&mut s, &mut a, derived.node).indices.is_empty());
}

#[test]
fn fusion_without_history_is_explicitly_a_single_surface() {
    let (mut s, mut a, mut r) = fixture(4);
    s.timelines.clear();
    s.volumes.clear();
    let input = Arc::make_mut(s.clouds.get_mut(&r.source).unwrap());
    input.normals = vec![[0., 0., 1.]; input.positions.len()];
    assert!(
        handle_mesh_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            MeshCmd::FusionPreview(r, Default::default())
        )
        .is_err()
    );
    r.cursor = 0;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    assert_eq!(a.fusion_preview.as_ref().unwrap().frames, 0);
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    let id = a.active_node.unwrap();
    assert!(!mesh(&mut s, &mut a, id).indices.is_empty());
}

#[test]
#[ignore = "requires a private full project with a scan timeline"]
fn fusion_real_project() {
    let path = std::env::var_os("SCAN_FUSION_PROJECT").unwrap();
    let mut s = SceneStore::new();
    let mut a = AppStateSnapshot::default();
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::OpenProject(path.into()),
    )
    .unwrap();
    let id = *s.timelines.keys().min_by_key(|x| x.0).unwrap();
    let t = s.timelines[&id].lock().unwrap().clone();
    let input = s.clouds[&id].clone();
    eprintln!(
        "active={:?} id={id:?} steps={} total={} original={} points={} pitch={} visible={}",
        a.active_node,
        t.cursor,
        t.frames.len(),
        crate::live::history::geometry(&input) == t.geometry,
        input.positions.len(),
        t.voxel,
        a.scene.iter().find(|x| x.id == id).unwrap().visible
    );
    a.active_node = Some(id);
    a.scene.iter_mut().find(|n| n.id == id).unwrap().visible = true;
    let r = FusionRequest {
        source: id,
        epoch: a.project_epoch,
        cursor: t.cursor,
        revision: input.revision,
        voxel: 0.25,
        band: 0.5,
        support: 1,
        filter: false,
        optimize: false,
        raster: 0.,
        robust: false,
        v2: None,
        local_normals: false,
        balance: false,
    };
    let before = a.scene.len();
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let p = a.fusion_preview.clone().unwrap();
    eprintln!(
        "frames={} points={} bytes={} quality={}",
        p.frames, p.full, p.bytes, p.quality
    );
    assert_eq!(before, a.scene.len());
    cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
    assert_eq!(a.scene.len(), before + 1);
    assert!(Arc::ptr_eq(&input, &s.clouds[&id]));
    assert!(Arc::ptr_eq(&p.cloud, &s.clouds[&a.active_node.unwrap()]));
}

#[test]
fn fusion_grid() {
    let (mut s, mut a, mut r) = fixture(4);
    let mut sizes = vec![];
    for pitch in [0.25, 0.5] {
        r.voxel = pitch;
        let start = std::time::Instant::now();
        cmd(
            &mut s,
            &mut a,
            MeshCmd::FusionPreview(r, Default::default()),
        );
        let p = a.fusion_preview.as_ref().unwrap();
        assert_eq!(p.frames, 4);
        let points = &p.cloud.positions;
        let inner: Vec<_> = points
            .iter()
            .filter(|v| v[0].abs() < 5.5 && v[1].abs() < 5.5)
            .collect();
        let mae = inner
            .iter()
            .map(|v| (v[2] - 0.07 - 0.35 * (v[0] * 2.).cos()).abs())
            .sum::<f32>()
            / inner.len() as f32;
        let peak = inner.iter().map(|v| v[2]).fold(f32::MIN, f32::max);
        let holes = (-9..=9)
            .flat_map(|x| (-9..=9).map(move |y| (x, y)))
            .filter(|&(x, y)| {
                !inner
                    .iter()
                    .any(|v| (v[0] - x as f32 / 2.).hypot(v[1] - y as f32 / 2.) < 0.6)
            })
            .count();
        println!(
            "pitch={pitch} mae={mae} peak={peak} holes={holes}/361 chunk_bytes={} time={:?}",
            p.bytes,
            start.elapsed()
        );
        assert!(mae < 0.25 && holes == 0 && peak > 0.15);
        sizes.push(points.len());
    }
    assert!(sizes[0] > sizes[1]);
}
#[test]
fn fusion_model_is_an_atomic_visible_mesh() {
    let (mut s, mut a, mut r) = fixture(5);
    r.raster = 1.5;
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    let p = a.fusion_preview.clone().unwrap();
    assert!(
        handle_mesh_cmd(
            &mut s,
            &mut a,
            &mut vec![],
            MeshCmd::FusionModel(r, p.cloud.revision + 1)
        )
        .is_err()
    );
    assert_eq!(a.scene.len(), 1);
    cmd(&mut s, &mut a, MeshCmd::FusionModel(r, p.cloud.revision));
    let id = a.active_node.unwrap();
    assert_eq!(a.scene.len(), 3);
    assert_eq!(
        a.scene
            .iter()
            .filter(|n| n.visible)
            .map(|n| n.id)
            .collect::<Vec<_>>(),
        [id]
    );
    assert!(!s.meshes[&id].indices.is_empty());
    assert!(s.meshes[&id].positions.len() > p.cloud.positions.len());
    assert!(s.undo(&mut a, &mut vec![]));
    assert_eq!(a.scene.len(), 1);
    assert!(a.scene[0].visible);
    assert!(s.redo(&mut a, &mut vec![]));
    assert!(s.meshes.contains_key(&id));
}
#[test]
fn fusion_roundtrip() {
    let (mut s, mut a, mut r) = fixture(5);
    let orig = s.clouds[&r.source].clone();
    cmd(
        &mut s,
        &mut a,
        MeshCmd::FusionPreview(r, Default::default()),
    );
    cmd(&mut s, &mut a, MeshCmd::FusionCancel);
    assert!(a.fusion_preview.is_none());
    assert!(handle_mesh_cmd(&mut s, &mut a, &mut vec![], MeshCmd::FusionApply(r)).is_err());
    assert_eq!(a.scene.len(), 1);
    let mut meshes = vec![];
    for grid in [0., 1.5] {
        a.active_node = Some(r.source);
        a.scene[0].visible = true;
        r.raster = grid;
        cmd(
            &mut s,
            &mut a,
            MeshCmd::FusionPreview(r, Default::default()),
        );
        let p = a.fusion_preview.as_ref().unwrap();
        if grid > 0. {
            assert!(p.cloud.positions.len() < p.full);
        }
        cmd(&mut s, &mut a, MeshCmd::FusionApply(r));
        let id = a.active_node.unwrap();
        meshes.push(mesh(&mut s, &mut a, id));
        a.active_node = Some(id);
    }
    assert_eq!(meshes[0].indices, meshes[1].indices);
    assert_eq!(meshes[0].positions, meshes[1].positions);
    assert_eq!(s.clouds[&r.source].positions, orig.positions);
    let id = a.active_node.unwrap();
    let indices = s.clouds[&id]
        .positions
        .iter()
        .enumerate()
        .filter(|(_, v)| v[0] > 1.)
        .map(|(i, _)| i as u32)
        .collect();
    for c in [
        EditCmd::SelectPoints {
            target: id,
            indices,
            additive: false,
            deselect: false,
        },
        EditCmd::DeleteSelectedPoints,
    ] {
        handle_edit_cmd(&mut s, &mut a, &mut vec![], c).unwrap();
    }
    let path = std::env::temp_dir().join(format!("fc-{}.raptor-proj", std::process::id()));
    assert!(!path.exists());
    handle_project_cmd(
        &mut s,
        &mut a,
        &mut vec![],
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut b = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    handle_project_cmd(
        &mut b,
        &mut state,
        &mut vec![],
        ProjectCmd::OpenProject(path.clone()),
    )
    .unwrap();
    std::fs::remove_file(path).unwrap();
    assert_eq!(s.branch_recipes, b.branch_recipes);
    assert!(!b.branch_recipes.is_empty());
    assert_eq!(b.clouds[&id].quality, s.clouds[&id].quality);
    assert_eq!(b.timelines[&r.source].lock().unwrap().cursor, r.cursor);
    let m = mesh(&mut b, &mut state, id);
    assert!(m.positions.iter().all(|v| v[0] < 3.));
    assert!(m.positions.iter().any(|v| v[0] < -4.));
}
