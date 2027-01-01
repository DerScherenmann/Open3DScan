use super::*;
use scan_cal::cbr1::evaluate_cbr1_stereo_frame;

mod paired_lengths;

#[test]
fn stereo_clipping_marks_either_camera_by_dot_id() {
    let dot = |dot_index, saturated_fraction| scan_cal::cbr1::IndexedCbr1Dot {
        dot_index,
        saturated_fraction,
        board_mm: [0.; 2],
        raw_uv: [0.; 2],
        cal_uv: [0.; 2],
        undistorted_xy: [0.; 2],
        area_px: 100,
        peak_intensity: 255,
    };
    let a = [dot(1, 0.26), dot(3, 0.25), dot(7, 0.)];
    let b = [dot(1, 0.), dot(2, 1.), dot(3, 0.), dot(7, 0.4)];
    let eyes = [a.as_slice(), b.as_slice()];
    let q = archive::dot_quality(eyes, &[], true);
    assert_eq!(
        q["transport_stream_for_cal_camera"],
        serde_json::json!([2, 1])
    );
    assert_eq!(q["cameras"][0].as_array().unwrap().len(), 3);
    assert_eq!(q["cameras"][1][1]["id"], 2);
    assert_eq!(q["cameras"][1][1]["saturated_fraction"], 1.0);
    assert_eq!(dot_clipping(eyes, 1), [true, false]);
    assert_eq!(dot_clipping(eyes, 3), [false, false]);
    assert_eq!(dot_clipping(eyes, 7), [false, true]);
}

#[test]
fn exposure_trim_checks_both_eyes_before_changing_shared_exposure() {
    let dark = [20; 1600];
    let hot = [255; 1600];
    let mut ok = dark;
    ok[1440..].fill(200);
    for (a, b, expected) in [
        (&dark, &dark, 4050),
        (&dark, &ok, 2700),
        (&ok, &hot, 1800),
        (&hot, &hot, 1800),
    ] {
        for pair in [[a.as_slice(), b.as_slice()], [b.as_slice(), a.as_slice()]] {
            let mut trim = AutoTrim::default();
            trim.start();
            let mut requested = 2700;
            assert_eq!(
                trim.step(pair, &mut requested, |_| Ok(())).unwrap(),
                expected != 2700
            );
            assert_eq!(requested, expected);
        }
    }
    for pair in [
        [dark.as_slice(), hot.as_slice()],
        [hot.as_slice(), dark.as_slice()],
        [ok.as_slice(), &[]],
    ] {
        let mut trim = AutoTrim::default();
        trim.start();
        let mut requested = 2700;
        assert!(trim.step(pair, &mut requested, |_| panic!()).is_err());
        assert_eq!(requested, 2700);
    }
}

#[test]
fn exposure_trim_uses_only_settled_pairs_and_stops_on_error() {
    let mut trim = AutoTrim::default();
    trim.start();
    let mut requested = 2700;
    assert!(!settled_pair(130, 129, 120, 130));
    assert!(!settled_pair(119, 130, 120, 100));
    assert!(settled_pair(130, 130, 120, 130));
    assert!(
        trim.step([&[255; 512]; 2], &mut requested, |_| Ok(()))
            .unwrap()
    );
    assert_eq!(requested, 1800);
    assert!(
        trim.step([&[255; 512]; 2], &mut requested, |_| Err(
            std::io::Error::other("queue full")
        ))
        .is_err()
    );
    assert_eq!(requested, 1800);
    assert!(
        !trim
            .step([&[255; 512]; 2], &mut requested, |_| panic!())
            .unwrap()
    );
    trim.start();
    for _ in 0..3 {
        assert!(
            trim.step([&[10; 512]; 2], &mut requested, |_| Ok(()))
                .unwrap()
        );
    }
    assert!(
        !trim
            .step([&[10; 512]; 2], &mut requested, |_| panic!())
            .unwrap()
    );
}

#[test]
fn exposure_trim_preserves_zero_median_with_bright_highlights() {
    let mut gray = [0; 1600];
    gray[1440..].fill(200);
    let mut trim = AutoTrim::default();
    trim.start();
    let mut requested = 2700;
    assert!(!trim.step([&gray; 2], &mut requested, |_| panic!()).unwrap());
    assert_eq!(requested, 2700);
}

#[test]
#[ignore = "set CBR1_SESSION to a complete nine-pose recording"]
fn review_and_retake_from_saved_set() {
    let dir = std::path::PathBuf::from(std::env::var_os("CBR1_SESSION").unwrap());
    let source = archive::Archive::open_complete(&dir).unwrap();
    let (meta, _, _) = source.read_pose(0).unwrap();
    let ctx = &meta["session"];
    let board = CalibrationBoard {
        serial: ctx["board"].as_str().unwrap().into(),
        points_mm: serde_json::from_value(ctx["points_mm"].clone()).unwrap(),
        reference_values: serde_json::from_value(ctx["reference_values"].clone()).unwrap(),
    };
    let id = scan_api::ScannerId(ctx["scanner"].as_str().unwrap().into());
    assert!(restore::load(&source, &board, &scan_api::ScannerId("wrong".into()), None).is_err());
    let set = restore::load(&source, &board, &id, None).unwrap();
    let mut snap = CalibrationWizardSnapshot::default();
    let report = set.review(&board, false, &mut snap).unwrap();
    assert_eq!(report.calibrated_metrics.pose_count, 9);
    let coverage: Vec<_> = report
        .warnings
        .iter()
        .filter(|w| w.starts_with("Tiefenabdeckung"))
        .collect();
    assert!(coverage.len() <= 1);
    if std::env::var_os("CBR1_EXPECT_GAPS").is_some() {
        assert_eq!(coverage.len(), 1);
    }
    if let Some(msg) = coverage.first() {
        eprintln!("{msg}");
    }
    for (i, p) in snap.captured_slots.iter().enumerate() {
        let p = p.as_ref().unwrap();
        eprintln!(
            "slot={} clip={:.1} before={:.4} after={:.4}",
            i + 1,
            p.clipped_pct,
            p.laser_rms_mm,
            p.solved_rms_mm.unwrap()
        );
    }
    let mut copy = archive::Archive::create(&std::env::temp_dir()).unwrap();
    source.copy_except(&mut copy, 4).unwrap();
    let slots: serde_json::Value =
        serde_json::from_slice(&std::fs::read(copy.dir.join("current.json")).unwrap()).unwrap();
    for i in 0..9 {
        if i == 4 {
            assert!(slots["slots"][i].is_null());
            continue;
        }
        assert_eq!(source.read_pose(i).unwrap().2, copy.read_pose(i).unwrap().2);
    }
    assert!(archive::Archive::open_complete(&copy.dir).is_err());
    std::fs::remove_dir_all(copy.dir).unwrap();
}

#[test]
fn stereo_motion_detects_one_sided_jumps_without_following_one_outlier() {
    let still = [Some([400., 300.]); 38];
    let mut moved = still;
    moved[0] = Some([450., 300.]);
    let prev = [still, still];
    assert_eq!(stereo_motion(&prev, &[still, moved]), Some([0., 0.]));
    moved[1..].fill(Some([416., 300.]));
    assert_eq!(stereo_motion(&prev, &[still, moved]), Some([0., 16.]));
    assert_eq!(stereo_motion(&prev, &[moved, still]), Some([16., 0.]));
    assert_eq!(stereo_motion(&prev, &[still, [None; 38]]), None);
}

#[test]
fn disappearing_dot_is_not_hand_motion() {
    let mut previous = [None; 38];
    for (i, p) in previous.iter_mut().take(15).enumerate() {
        *p = Some([100. * i as f64, 500.]);
    }
    let mut current = previous;
    current[0] = None;
    assert_eq!(common_dot_motion(&previous, &current), Some(0.));
    for p in current.iter_mut().flatten() {
        p[0] += 15.;
    }
    assert_eq!(common_dot_motion(&previous, &current), Some(15.));
    assert_eq!(common_dot_motion(&previous, &[None; 38]), None);
    assert!(too_bright(&[255; 512], &[30; 512]));
    assert!(!too_bright(&[22; 512], &[30; 512]));
}

#[test]
fn supplemental_targets_preserve_depth_and_direction() {
    for position in [1, 5] {
        for direction in 6..=9 {
            let spec = supplemental_target(position, direction).unwrap();
            let flat = GUIDED_POSES[position - 1];
            let tilt = GUIDED_POSES[direction - 1];
            assert_eq!(spec.index, flat.index);
            assert_eq!(spec.dist_min_mm, flat.dist_min_mm);
            assert_eq!(spec.dist_max_mm, flat.dist_max_mm);
            assert_eq!(spec.target_tilt_axis, tilt.target_tilt_axis);
            assert!(spec.max_flat_tilt_deg.is_none());
            assert_eq!(
                spec.min_stereo_dots,
                flat.min_stereo_dots.max(tilt.min_stereo_dots)
            );
            assert!(!tilt_matches(&spec, [0., 0.]));
        }
    }
    for pair in [(0, 6), (1, 0), (3, 7), (5, 5), (5, 10)] {
        assert!(supplemental_target(pair.0, pair.1).is_err());
    }
}

#[test]
fn signed_tilts_are_disjoint() {
    for (xy, slot) in [
        ([-18., 2.], 5),
        ([18., -1.], 6),
        ([13., -16.], 7),
        ([-13., 16.], 8),
    ] {
        let hits: Vec<_> = GUIDED_POSES
            .iter()
            .filter(|s| tilt_matches(s, xy))
            .map(|s| s.index)
            .collect();
        assert_eq!(hits, [slot]);
    }
    for xy in [[0., 0.], [0., 33.], [0., f64::NAN], [15., 15.]] {
        assert!(!GUIDED_POSES.iter().any(|s| tilt_matches(s, xy)));
    }
}

#[test]
#[ignore = "set CBR1_SESSION to a wizard capture directory"]
fn replay_archived_guidance() {
    use scan_io::raw_recording::{CaptureConfig, RawReader, StreamKind};
    use std::{fs, io::BufReader};
    let root = std::path::PathBuf::from(std::env::var_os("CBR1_SESSION").unwrap());
    let mut count = 0;
    for file in fs::read_dir(root).unwrap() {
        let path = file.unwrap().path();
        if !path.extension().is_some_and(|s| s == "raptor-raw") {
            continue;
        }
        let mut reader = RawReader::open(BufReader::new(fs::File::open(path).unwrap())).unwrap();
        let mut meta = serde_json::Value::Null;
        let mut cal = None;
        let mut images = [Vec::new(), Vec::new()];
        let mut size = (0, 0);
        while let Some(r) = reader.next_record().unwrap() {
            match r.kind {
                StreamKind::CaptureConfig => {
                    meta =
                        serde_json::from_slice(&CaptureConfig::decode(&r.payload).unwrap().context)
                            .unwrap()
                }
                StreamKind::CalibBlob
                    if r.sequence == scan_cal::capture::ACTIVE_CALIBRATION_RECORD_ID =>
                {
                    cal = Some(scan_cal::capture::decode_active_calibration(&r.payload).unwrap())
                }
                StreamKind::Ir1 | StreamKind::Ir2 => {
                    size = (u32::from(r.width), u32::from(r.height));
                    images[usize::from(r.kind == StreamKind::Ir2)] =
                        scan_driver::rle::decode_mjpg_gray(
                            &r.payload,
                            r.width.into(),
                            r.height.into(),
                        )
                        .unwrap();
                }
                _ => {}
            }
        }

        let slot = meta["slot"].as_u64().unwrap() as usize;
        let board = CalibrationBoard {
            serial: String::new(),
            points_mm: serde_json::from_value(meta["session"]["points_mm"].clone()).unwrap(),
            reference_values: serde_json::from_value(meta["session"]["reference_values"].clone())
                .unwrap(),
        };
        let cal = cal.unwrap();
        let ev = evaluate_cbr1_stereo_frame(&images[0], &images[1], size.0, size.1, &cal, &board);
        let q = archive::dot_quality(
            [&ev.ir1.indexed_dots, &ev.ir2.indexed_dots],
            &ev.stereo_dots,
            cal.frame_mapping.swap_cameras,
        );
        let bytes = serde_json::to_vec(&q).unwrap();
        let saved: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(
            saved["stereo"].as_array().unwrap().len(),
            ev.stereo_dots.len()
        );
        for (i, d) in ev.stereo_dots.iter().enumerate() {
            assert_eq!(saved["stereo"][i]["id"], d.dot_index);
            assert!(
                (saved["stereo"][i]["ray_skew_mm"].as_f64().unwrap() - d.ray_skew_mm).abs() < 1e-12
            );
        }
        eprintln!(
            "quality slot={slot} bytes={} stereo={}",
            bytes.len(),
            ev.stereo_dots.len()
        );
        let mut exposure = images.each_ref().map(|eye| exposure_level(eye).unwrap());
        if cal.frame_mapping.swap_cameras {
            exposure.swap(0, 1);
        }
        eprintln!(
            "exposure slot={slot} swap={} cal1={:?} cal2={:?}",
            cal.frame_mapping.swap_cameras, exposure[0], exposure[1]
        );
        for d in &ev.stereo_dots {
            let [a, b] = dot_clipping([&ev.ir1.indexed_dots, &ev.ir2.indexed_dots], d.dot_index);
            eprintln!(
                "local,{slot},{},{},{},{},{}",
                d.dot_index, a as u8, b as u8, d.cmm_error_3d_mm, d.ray_skew_mm
            );
        }
        let (valid, hint) = check_pose_target(&GUIDED_POSES[slot - 1], &ev);
        eprintln!(
            "slot={slot} exp={} tilt={:.2?} dots={} clipped={:.1}%/{:.1}% CMM={:.4} stereo={:.3} valid={valid}",
            meta["requested_exposure_us"],
            ev.board_tilt_xy_deg,
            ev.stereo_dots.len(),
            100. * ev.ir1.clipped_dot_fraction,
            100. * ev.ir2.clipped_dot_fraction,
            ev.cmm_rms_3d_mm,
            ev.stereo_reproj_rms_px
        );
        // Historical captures could match the minor axis of a diagonal tilt.
        let matches: Vec<_> = GUIDED_POSES
            .iter()
            .filter(|s| check_pose_target(s, &ev).0)
            .map(|s| s.index + 1)
            .collect();
        eprintln!("accepted now: {matches:?}");
        assert!(
            valid || (slot >= 6 && matches.len() == 1 && matches[0] >= 6),
            "{hint}"
        );
        count += 1;
    }
    assert!(count > 0);
}
