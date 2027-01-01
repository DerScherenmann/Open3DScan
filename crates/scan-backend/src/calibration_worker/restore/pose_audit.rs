//! Offline audit of a complete Profile V3 archive, without device or plate identifiers.
use super::*;

#[test]
#[ignore = "requires SCAN_CBR1_ARCHIVE (nine Profile V3 poses, fixed stereo)"]
fn audit_profile_pose_counts() {
    let path = std::env::var_os("SCAN_CBR1_ARCHIVE").unwrap();
    let source = archive::Archive::open_complete(std::path::Path::new(&path)).unwrap();
    let meta = source.read_pose(0).unwrap().0;
    let s = &meta["session"];
    let board = CalibrationBoard {
        points_mm: serde_json::from_value(s["points_mm"].clone()).unwrap(),
        reference_values: serde_json::from_value(s["reference_values"].clone()).unwrap(),
        serial: s["board"].as_str().unwrap().to_owned(),
    };
    let id = scan_api::ScannerId(s["scanner"].as_str().unwrap().to_owned());
    let set = load(&source, &board, &id, None).unwrap();
    let mut snap = CalibrationWizardSnapshot::default();
    let report = set.review(&board, false, &mut snap).unwrap();
    let mut total = 0;
    let mut kept = 0;
    for (i, slot) in snap.captured_slots.iter().enumerate() {
        let s = slot.as_ref().unwrap();
        let (m, cal, [left, right]) = source.read_pose(i).unwrap();
        assert!(m["laser_geometry"] == archive::PROFILE);
        assert!(m["schema"] == "CBR1-POSE-2");
        let (g1, low) = archive::decode_profile(&left).unwrap();
        let g2 = archive::decode_profile_ir2(&right).unwrap();
        let (w, h) = (left.width.into(), left.height.into());
        let ev = evaluate_cbr1_stereo_frame_v2(&g1, &g2, w, h, &cal, &board);
        let (_, _, laser) =
            capture_evaluated_pose([&g1, &g2], (w, h), &cal, &board, "audit", &ev, Some(&low))
                .unwrap();
        let n = laser.samples.len();
        let stride = m["solver_stride"].as_u64().unwrap() as usize;
        let pose = set.poses[i].as_ref().unwrap();
        let metric =
            evaluate_calibration_on_poses(&report.calibrated, &board, std::slice::from_ref(pose));
        println!(
            "POSE {} dots={} n={}/{} step={} kept={} scored={} d={:.4}/{:.4} tilt={:.3} xy={:.2?} clip={:.3}% cmm={:.5} px={:.5} rms_all={:.5} rms={:.5}/{:.5} temp={} low={}",
            i + 1,
            s.dot_count,
            n,
            m["samples"].as_array().unwrap().len(),
            stride,
            pose.laser_obs.len(),
            metric.laser_sample_count,
            s.distance_mm,
            m["distance_mm"].as_f64().unwrap(),
            s.tilt_deg,
            ev.board_tilt_xy_deg,
            s.clipped_pct,
            s.factory_cmm_rms_mm,
            ev.stereo_reproj_rms_px,
            laser.overall_rms_depth_mm,
            s.laser_rms_mm,
            s.solved_rms_mm.unwrap(),
            m["acquisition"]["temperature"]["status"],
            low.iter().any(|&v| v != 0)
        );
        assert_eq!(n, m["samples"].as_array().unwrap().len());
        assert_eq!(n.div_ceil(stride), pose.laser_obs.len());
        assert_eq!(s.dot_count, m["dots"].as_array().unwrap().len());
        assert!((s.distance_mm - m["distance_mm"].as_f64().unwrap()).abs() < 1e-5);
        total += n;
        kept += pose.laser_obs.len();
    }
    println!("TOTAL {total} {kept} safety={}", report.safety_passed);
    for m in [
        &report.factory_metrics,
        &report.calibrated_metrics,
        report.holdout_factory_metrics.as_ref().unwrap(),
        report.holdout_calibrated_metrics.as_ref().unwrap(),
    ] {
        println!(
            "METRIC dots={} n={} rms={:.6} cmm={:.6}",
            m.total_dot_obs, m.laser_sample_count, m.laser_depth_rms_mm, m.cmm_rms_3d_mm
        );
    }
}
