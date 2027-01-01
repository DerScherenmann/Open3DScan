#![cfg(feature = "experimental-t14")]
use scan_backend::ops::derived_fusion::{laser::*, raw_reference_for};
use scan_cal::{CameraIntrinsics, LaserPlane, ScannerCalibration, capture::*};
use scan_io::{derived::*, raw_recording::*};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File},
    path::PathBuf,
};
struct Pair {
    raw: PathBuf,
    derived: PathBuf,
    cal: [u8; 32],
}
impl Drop for Pair {
    fn drop(&mut self) {
        fs::remove_dir_all(self.raw.parent().unwrap()).unwrap();
    }
}
fn fixture(name: &str) -> Pair {
    fixture_with_update(name, None)
}
fn fixture_with_update(name: &str, update_time: Option<i64>) -> Pair {
    let dir = std::env::temp_dir().join(format!("laser-replay-{name}-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let raw = dir.join("pair.raptor-raw");
    let derived = dir.join("pair.raptor-derv");
    let k = CameraIntrinsics {
        width: 128,
        height: 64,
        fx: 100.,
        fy: 100.,
        cx: 64.,
        cy: 32.,
    };
    let active = encode_active_calibration(&ScannerCalibration {
        ir1_intrinsics: k,
        ir2_intrinsics: k,
        rgb_intrinsics: k,
        ir1_distortion: Default::default(),
        ir2_distortion: Default::default(),
        rgb_distortion: Default::default(),
        ir1_to_ir2: Default::default(),
        ir1_to_rgb: Default::default(),
        imu: Default::default(),
        frame_mapping: Default::default(),
        laser_planes: (0..7)
            .map(|i| LaserPlane::new(i, 1., 0., 0., -(i as f64)))
            .collect(),
    });
    let mut active = active;
    let sample = |t: f32| {
        let mut bytes = vec![0; 44];
        bytes[2..6].copy_from_slice(&t.to_le_bytes());
        bytes[6..10].copy_from_slice(&t.to_le_bytes());
        bytes
    };
    let mut warm = Vec::new();
    if update_time.is_some() {
        let mut c = decode_active_calibration(&active).unwrap();
        for k in [&mut c.ir1_intrinsics, &mut c.ir2_intrinsics] {
            k.width = 1920;
            k.height = 1200;
        }
        c.ir1_to_ir2.translation[0] = -129.;
        active = encode_active_calibration(&c);
        c.ir1_to_ir2.translation[0] -= 0.002;
        for k in [&mut c.ir1_intrinsics, &mut c.ir2_intrinsics] {
            k.fx -= 0.03;
            k.fy -= 0.03;
        }
        warm = encode_active_calibration(&c);
    }
    let cal = Sha256::digest(&active).into();
    let mut w = RawWriter::create(File::create(&raw).unwrap()).unwrap();
    let mut put = |kind, sequence, timestamp_us, payload| {
        w.write_record(&RawRecord {
            kind,
            width: 128,
            height: 64,
            sequence,
            timestamp_us,
            payload,
            fourcc: 0,
        })
        .unwrap()
    };
    if update_time.is_some() {
        put(StreamKind::CalibBlob, scan_cal::raptor_temperature::CURRENT, 0, sample(28.));
    }
    put(
        StreamKind::CalibBlob,
        ACTIVE_CALIBRATION_RECORD_ID,
        0,
        active,
    );
    put(StreamKind::CaptureConfig, 0, 0, vec![1, 0, 1]);
    for seq in 0..3 {
        put(StreamKind::Ir1, seq, seq as i64 * 100, vec![1]);
        put(StreamKind::Ir2, seq + 20, seq as i64 * 100 + 1, vec![2]);
    }
    if let Some(time) = update_time {
        let mut payload = sample(29.);
        payload.extend_from_slice(&warm);
        put(StreamKind::CalibBlob, scan_cal::raptor_temperature::UPDATE, time, payload);
    }
    w.write_end_record(400).unwrap();
    let mut writer = DerivedWriter::create(
        File::create(&derived).unwrap(),
        &raw_reference_for(&raw).unwrap(),
    )
    .unwrap();
    for seq in 0..3 {
        let points = (0..7)
            .flat_map(|x| {
                (0..7).map(move |y| [x as f32, y as f32, if seq == 2 { 250.4 } else { 250. }])
            })
            .collect::<Vec<_>>();
        let samples = points
            .iter()
            .map(|p| LaserSample {
                plane_index: p[0] as u8,
                row: p[1] as u32 + 32,
                match_error_px: 0.42,
            })
            .collect();
        let frame = FrameDerived {
            frame_seq: seq,
            timestamp_us: seq as i64 * 100,
            pose: if seq == 0 {
                [f32::NAN; 12]
            } else {
                [0., 1., 0., -1., 0., 0., 0., 0., 1., 5., 1., 0.]
            },
            tracking_quality: if seq == 0 { 0. } else { 1. },
            points,
            sigmas_mm: vec![],
            normals: vec![],
        };
        writer
            .write_observed(
                &DerivedRecord::Frame(frame),
                Some(&LaserEvidence {
                    calibration_sha256: if seq == 2 && update_time.is_some() {
                        Sha256::digest(&warm).into()
                    } else { cal },
                    ir2_seq: 20 + seq,
                    ir2_timestamp_us: seq as i64 * 100 + 1,
                    registration: if seq == 0 {
                        Registration::Unavailable
                    } else {
                        Registration::Marker
                    },
                    samples,
                }),
            )
            .unwrap();
    }
    writer.finish().unwrap();
    Pair { raw, derived, cal }
}
#[test]
fn thermal_replay_checks_first_affected_ir1_even_if_recorded_later() {
    let run = |name, time| {
        let pair = fixture_with_update(name, Some(time));
        LaserReplay::open(&pair.raw, &pair.derived).unwrap().fuse(1., LaserMode::UniformRay)
    };
    assert_eq!(run("warm", 200).unwrap().frames, 2);
    assert!(matches!(run("late", 201), Err(e) if e == "active calibration mismatch"));
}
#[test]
fn measured_command_roundtrip() {
    use scan_api::{AppStateSnapshot, MeshCmd, ProjectCmd, ReplayMethod, ResolutionMode};
    use scan_backend::ops::{SceneStore, handle_mesh_cmd, handle_project_cmd};
    let p = fixture("command");
    let replay = LaserReplay::open(&p.raw, &p.derived).unwrap();
    let s = replay.source();
    let model = p.raw.with_extension("laser-model");
    let rows: Vec<_> = (1..=2)
        .flat_map(|seq| {
            (0..49).map(move |i| {
                (
                    seq,
                    seq * 100,
                    i,
                    [0., 0., -1.],
                    if seq == 1 { 0.05 } else { 0.2 },
                    seq,
                )
            })
        })
        .collect();
    let table = serde_json::to_vec(&(
        "laser-model/1",
        s.raw_sha256,
        s.derived_sha256,
        s.calibration_sha256,
        "synthetic",
        rows,
    ))
    .unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    let mut events = vec![];
    let cmd = |method, project_epoch, mode| MeshCmd::ReconstructMeasured {
        raw: p.raw.clone(),
        derived: p.derived.clone(),
        method,
        mode,
        project_epoch,
    };
    let fixed = ResolutionMode::Fixed { voxel_mm: 1. };
    let epoch = state.project_epoch;
    let weighted = cmd(ReplayMethod::Huber, epoch, fixed);
    assert!(
        handle_mesh_cmd(&mut store, &mut state, &mut events, weighted.clone())
            .unwrap_err()
            .contains("laser-model")
    );
    assert!(state.scene.is_empty());
    let report = |store: &SceneStore, state: &AppStateSnapshot| {
        let preview = state.voxel_preview.as_ref().unwrap();
        let mesh = &store.meshes[&preview.node];
        let counts = preview.replay_frames.unwrap();
        assert_eq!(
            (counts.used, counts.untracked, counts.correlated),
            (2, 1, 0)
        );
        let mut z: Vec<_> = mesh
            .positions
            .iter()
            .map(|p| f64::from(p[2]) - 250.)
            .collect();
        z.sort_unstable_by(f64::total_cmp);
        let mean = z.iter().sum::<f64>() / z.len() as f64;
        let spread = (z.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / z.len() as f64).sqrt();
        eprintln!(
            "{:?} grid={:?} n={} triangles={} mean_z_offset_mm={mean:.6} spread_mm={spread:.6} rejected={:?}",
            preview.method,
            preview.effective_mm,
            z.len(),
            mesh.indices.len(),
            preview.rejected
        );
        z
    };
    let mut results = vec![];
    fs::write(&model, &table).unwrap();
    for method in [
        ReplayMethod::Ray,
        ReplayMethod::Surface,
        ReplayMethod::Huber,
    ] {
        handle_mesh_cmd(
            &mut store,
            &mut state,
            &mut events,
            cmd(method, epoch, fixed),
        )
        .unwrap();
        results.push(report(&store, &state));
    }
    let owner = state.active_node.unwrap();
    let recipe = store.branch_recipes[0].clone();
    let path = p.raw.with_extension("raptor-proj");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let path = p.raw.parent().unwrap().join("copy.raptor-proj");
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::SaveProject(path.clone()),
    )
    .unwrap();
    let mut store = SceneStore::new();
    let mut state = AppStateSnapshot::default();
    handle_project_cmd(
        &mut store,
        &mut state,
        &mut events,
        ProjectCmd::OpenProject(path),
    )
    .unwrap();
    assert_eq!(store.branch_recipes, [recipe]);
    state.active_node = Some(owner);
    let restore = cmd(ReplayMethod::Restore(owner), state.project_epoch, fixed);
    fs::remove_file(&model).unwrap();
    assert!(
        handle_mesh_cmd(&mut store, &mut state, &mut events, restore.clone())
            .unwrap_err()
            .contains("laser-model")
    );
    assert_eq!(state.scene.len(), 3);
    let mut changed: serde_json::Value = serde_json::from_slice(&table).unwrap();
    changed[5][0][4] = serde_json::json!(0.08);
    fs::write(&model, changed.to_string()).unwrap();
    assert!(handle_mesh_cmd(&mut store, &mut state, &mut events, restore.clone()).is_err());
    assert_eq!(state.scene.len(), 3);
    fs::write(&model, &table).unwrap();
    handle_mesh_cmd(&mut store, &mut state, &mut events, restore).unwrap();
    assert_eq!(report(&store, &state), results[2]);
    assert_eq!(store.branch_recipes.len(), 2);
    let adaptive = cmd(
        ReplayMethod::Huber,
        state.project_epoch,
        ResolutionMode::Adaptive {
            min_mm: 0.5,
            max_mm: 1.,
        },
    );
    handle_mesh_cmd(&mut store, &mut state, &mut events, adaptive).unwrap();
    report(&store, &state);
    assert_eq!(store.branch_recipes.len(), 3);
    store.branch_recipes.swap_remove(0);
    let bad = p.raw.with_extension("broken.raptor-proj");
    assert!(
        handle_project_cmd(
            &mut store,
            &mut state,
            &mut events,
            ProjectCmd::SaveProject(bad.clone())
        )
        .is_err(),
        "orphaned Huber iteration saved"
    );
    assert!(!bad.exists());
}
fn measurement(o: &Observation) -> Option<Measurement> {
    assert_eq!(o.ir2_seq, o.id.ir1_seq + 20);
    assert_eq!(o.stripe.plane_index as u32, o.id.point_index / 7);
    assert!(o.view[2] < -0.99);
    Some(Measurement {
        id: o.id,
        normal: [0., 0., -1.],
        sigma_mm: if o.id.ir1_seq == 1 { 0.05 } else { 0.2 },
        support_group: u64::from(o.id.ir1_seq),
    })
}
fn huber() -> scan_slam::FusionWeighting {
    scan_slam::FusionWeighting {
        mode: scan_slam::WeightingMode::Huber { delta_mm: 0.1 },
        sigma_ref_mm: 0.05,
        sigma_floor_mm2: 0.0001,
    }
}
#[test]
fn original_weights_drive_fit_reduction_and_pose_refusion() {
    let pair = fixture("originals");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    let model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: "fixture",
        evaluate: &measurement,
    };
    let b = Branch::load(&mut replay, &model, huber(), 1.).unwrap();
    let swapped = CalibrationModel {
        evaluate: &|o| {
            Some(Measurement {
                sigma_mm: if o.id.ir1_seq == 1 { 0.2 } else { 0.05 },
                ..measurement(o)?
            })
        },
        ..model
    };
    let c = Branch::load(&mut replay, &swapped, huber(), 1.).unwrap();
    assert!(b.plane().unwrap().0.point[2] < 250.05);
    assert!(c.plane().unwrap().0.point[2] > 250.35);
    assert!(b.reduced().iter().all(|p| p[2] < 250.05));
    assert!(c.reduced().iter().all(|p| p[2] > 250.35));
    assert!(b.deviation([0., 0., 1.], 250.).unwrap() < c.deviation([0., 0., 1.], 250.).unwrap());
    let crop = b.select(|p| p[0] < 3.);
    assert!(crop.reduced().len() < b.reduced().len());
    assert_eq!(b.restore(&crop.recipe()).unwrap().reduced(), crop.reduced());
    let matches: Vec<_> = (0..49).map(|i| [(0, i), (1, i)]).collect();
    assert!(b.register_and_refuse(&matches[..3], 0.5).is_err());
    assert!(b.register_and_refuse(&matches, 0.2).is_err());
    let (corrected, field, _) = b.register_and_refuse(&matches, 0.5).unwrap();
    assert!(field.sample_world_signed_mm([2., 4., 250.]).unwrap().abs() < 1e-5);
    assert!(corrected.deviation([0., 0., 1.], 250.).unwrap() < 1e-5);
    assert!(b.deviation([0., 0., 1.], 250.).unwrap() > 0.01);
}

#[test]
fn branch_rebuilds_both_fields_from_bound_evidence() {
    let pair = fixture("branch");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    let model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: "fixture",
        evaluate: &measurement,
    };
    let original = Branch::load(&mut replay, &model, huber(), 1.).unwrap();
    let mut branch = original.clone();
    branch.merge(&original).unwrap();
    assert_eq!(branch.frames(), 2);
    let mut pose = scan_slam::Pose3::identity();
    pose.t[2] = 4.;
    branch.transform(pose).unwrap();
    let recipe = branch.recipe();
    let restored = original.restore(&recipe).unwrap();
    assert_eq!(restored.recipe(), recipe);
    assert!(original.restore(b"{}").is_err());
    let (fixed, counts) = restored.fixed().unwrap();
    assert!(counts.accepted > 0);
    assert!(fixed.sample_world_signed_mm([2., 4., 254.]).unwrap().abs() < 0.015);
    assert!(
        original
            .fixed()
            .unwrap()
            .0
            .sample_world_signed_mm([2., 4., 254.])
            .is_none()
    );
    let adaptive = restored.adaptive(0.5, 100000).unwrap();
    let mesh = adaptive.extract(1);
    let owner = scan_api::SceneNodeId(42);
    let grid = BranchGrid::Adaptive {
        min_mm: 0.5,
        budget: 100000,
    };
    let saved = restored.result_recipe(owner, grid).unwrap();
    assert!(
        original
            .restore_result(scan_api::SceneNodeId(43), &saved, 100000)
            .is_err()
    );
    assert!(original.restore_result(owner, &saved, 99999).is_err());
    assert!(
        original
            .restore_result(owner, &saved[..20], 100000)
            .is_err()
    );
    let (again, settings) = original.restore_result(owner, &saved, 100000).unwrap();
    assert_eq!(settings, grid);
    assert_eq!(again.recipe(), recipe);
    let fixed_bytes = restored.result_recipe(owner, BranchGrid::Fixed).unwrap();
    assert_eq!(
        original.restore_result(owner, &fixed_bytes, 0).unwrap().1,
        BranchGrid::Fixed
    );
    assert!(!mesh.indices.is_empty());
    assert_eq!(mesh.vertices.len(), mesh.quality.len());
    assert!(
        mesh.stats
            .iter()
            .any(|s| s.obs_frames == 2. && s.weight > 0.)
    );
    assert!(restored.adaptive(0.6, 100000).is_err());
    let altered = CalibrationModel {
        evaluate: &|o| {
            Some(Measurement {
                sigma_mm: 0.1,
                ..measurement(o)?
            })
        },
        ..model
    };
    let other = Branch::load(&mut replay, &altered, huber(), 1.).unwrap();
    assert!(other.restore(&recipe).is_err());
    let weak = CalibrationModel {
        source: replay.source().clone(),
        evaluate: &|o| {
            Some(Measurement {
                sigma_mm: 0.4,
                ..measurement(o)?
            })
        },
        ..model
    };
    let weak_branch = Branch::load(&mut replay, &weak, huber(), 1.).unwrap();
    assert!(original.for_spacing(0.5).is_ok());
    assert!(weak_branch.for_spacing(0.5).is_err());
    assert!(weak_branch.for_spacing(1.).is_ok());
    assert!(original.for_spacing(0.).is_err());
    let mut conflicting = original.clone();
    assert!(conflicting.merge(&weak_branch).is_err());
    assert_eq!(conflicting.recipe(), original.recipe());
}

#[test]
fn calibrated_replay_changes_estimate_not_frame_count() {
    let pair = fixture("weighted");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    let model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: "synthetic-fixture",
        evaluate: &measurement,
    };
    let reference = replay.fuse(1., LaserMode::UniformSurface(&model)).unwrap();
    let weighted = replay.fuse(1., LaserMode::Robust(&model, huber())).unwrap();
    let z = |r: &LaserResult| r.volume.sample_world_signed_mm([2., 4., 250.]).unwrap();
    assert!(
        z(&reference).abs() > 0.15 && z(&weighted).abs() < 0.015,
        "{} {}",
        z(&reference),
        z(&weighted)
    );
    assert_eq!(weighted.frames, reference.frames);
    assert!(weighted.splats.correlated > 0);
    assert_eq!(weighted.splats.accepted, reference.splats.accepted);
    let mut reject = huber();
    reject.mode = scan_slam::WeightingMode::Tukey { c_mm: 0.01 };
    let rejected = replay.fuse(1., LaserMode::Robust(&model, reject)).unwrap();
    assert!(rejected.splats.rejected > 0);
    assert_eq!(
        rejected.splats.rejected + rejected.splats.accepted,
        weighted.splats.accepted
    );
    let correlated = CalibrationModel {
        evaluate: &|o| {
            Some(Measurement {
                support_group: 0,
                ..measurement(o)?
            })
        },
        ..model
    };
    let grouped = replay
        .fuse(1., LaserMode::Robust(&correlated, huber()))
        .unwrap();
    assert_eq!(
        (grouped.frames, grouped.correlated, grouped.points),
        (1, 1, 49)
    );
}
#[test]
fn rejects_unbound_unknown_or_misindexed_model_values() {
    let pair = fixture("invalid");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    let mut model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: "synthetic",
        evaluate: &measurement,
    };
    model.source.calibration_sha256[0] ^= 1;
    assert!(replay.fuse(1., LaserMode::Robust(&model, huber())).is_err());
    model.source = replay.source().clone();
    model.evaluate = &|_| None;
    assert!(replay.fuse(1., LaserMode::Robust(&model, huber())).is_err());
    model.evaluate = &|o| {
        Some(Measurement {
            id: ObservationId {
                point_index: 0,
                ..o.id
            },
            ..measurement(o)?
        })
    };
    assert!(replay.fuse(1., LaserMode::Robust(&model, huber())).is_err());
    for sigma_mm in [f32::NAN, -1., 0., f32::INFINITY] {
        let invalid = CalibrationModel {
            evaluate: &|o| {
                Some(Measurement {
                    sigma_mm,
                    ..measurement(o)?
                })
            },
            ..model.clone()
        };
        assert!(
            replay
                .fuse(1., LaserMode::Robust(&invalid, huber()))
                .is_err()
        );
    }
}
#[test]
fn evidence_stream_keeps_surface_view_and_support_distinct() {
    let pair = fixture("stream");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    let model = CalibrationModel {
        source: replay.source().clone(),
        validation_id: "test-only",
        evaluate: &measurement,
    };
    let mut count = 0;
    let run = replay
        .fuse_with_evidence(1., LaserMode::Robust(&model, huber()), |frame| {
            assert_eq!(frame.group, Some(u64::from(frame.frame.frame_seq)));
            assert_eq!(frame.laser.samples[0].match_error_px, 0.42);
            assert_eq!(frame.world_mm[7][..2], [5., 2.]);
            assert!(frame.views[7][1] < 0.);
            assert_eq!(frame.surface_normals.unwrap()[7], [0., 0., -1.]);
            assert_eq!(
                frame.sigmas_mm.unwrap()[0],
                if count == 0 { 0.05 } else { 0.2 }
            );
            count += 1;
            Ok(())
        })
        .unwrap();
    assert_eq!(count, run.frames);
}
#[test]
fn rejects_relabelled_stripe_even_with_fresh_record_crc() {
    let pair = fixture("relabel");
    let bytes = fs::read(&pair.derived).unwrap();
    let mut reader = DerivedReader::open(bytes.as_slice()).unwrap();
    let mut writer =
        DerivedWriter::create(File::create(&pair.derived).unwrap(), &reader.reference).unwrap();
    while let Some((frame, laser)) = reader.next_observed().unwrap() {
        let mut laser = laser.unwrap();
        laser.samples[0].plane_index = 6;
        writer.write_observed(&frame, Some(&laser)).unwrap();
    }
    writer.finish().unwrap();
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    assert!(
        replay
            .fuse(1., LaserMode::UniformRay)
            .err()
            .is_some_and(|e| e.contains("laser sheet"))
    );
}
#[test]
fn uniform_replays_only_registered_pairs_and_keeps_real_view_support() {
    let pair = fixture("uniform");
    let mut replay = LaserReplay::open(&pair.raw, &pair.derived).unwrap();
    assert_eq!(replay.source().calibration_sha256, pair.cal);
    let result = replay.fuse(1., LaserMode::UniformRay).unwrap();
    assert_eq!((result.frames, result.untracked, result.points), (2, 1, 98));
    let mesh = result.volume.extract_mesh(0.1);
    assert!(!mesh.stats.is_empty());
    assert!(
        mesh.stats
            .iter()
            .any(|s| s.obs_frames == 2. && s.view_diversity >= 1.)
    );
    assert!(mesh.stats.iter().all(|s| s.obs_frames <= 2.));
    let repeat = replay.fuse(1., LaserMode::UniformRay).unwrap();
    assert_eq!(
        result.volume.sample_world_signed_mm([2., 4., 250.]),
        repeat.volume.sample_world_signed_mm([2., 4., 250.])
    );
}
