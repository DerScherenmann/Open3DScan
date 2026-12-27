use super::*;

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
