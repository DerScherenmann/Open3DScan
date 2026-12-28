//! Re-evaluate the exact stereo observations, never trust archived summary scores.
use super::*;
use scan_cal::calibrate_solve::evaluate_calibration_on_poses;

pub(super) struct Set {
    factory: ScannerCalibration,
    pub poses: [Option<CalibrationPoseCapture>; 9],
    pub summaries: [Option<CapturedPoseSummary>; 9],
}

pub(super) fn scores(
    summaries: &mut [Option<CapturedPoseSummary>; 9],
    poses: &[CalibrationPoseCapture],
    board: &CalibrationBoard,
    factory: &ScannerCalibration,
    report: &CalibrationSolveReport,
) {
    for (summary, pose) in summaries.iter_mut().flatten().zip(poses) {
        let metric =
            evaluate_calibration_on_poses(&report.calibrated, board, std::slice::from_ref(pose));
        summary.solved_rms_mm = (metric.laser_sample_count > 0
            && metric.laser_depth_rms_mm.is_finite())
        .then_some(metric.laser_depth_rms_mm);
        summary.laser_rms_mm =
            evaluate_calibration_on_poses(factory, board, std::slice::from_ref(pose))
                .laser_depth_rms_mm;
    }
}

impl Set {
    pub fn review(
        &self,
        board: &CalibrationBoard,
        refine: bool,
        snap: &mut CalibrationWizardSnapshot,
    ) -> Result<CalibrationSolveReport, String> {
        let poses: Vec<_> = self.poses.iter().flatten().cloned().collect();
        let report = solve_cbr1_calibration(
            &self.factory,
            board,
            &poses,
            &CalibrationSolveConfig {
                refine_stereo_extrinsics: refine,
                ..Default::default()
            },
        )?;
        snap.captured_slots = self.summaries.clone();
        snap.preview_flip_x = self.factory.frame_mapping.flip_x;
        scores(
            &mut snap.captured_slots,
            &poses,
            board,
            &self.factory,
            &report,
        );
        Ok(report)
    }
}

pub(super) fn load(
    source: &archive::Archive,
    board: &CalibrationBoard,
    id: &scan_api::ScannerId,
    expected: Option<&ScannerCalibration>,
) -> Result<Set, String> {
    let factory = expected;
    let mut set = Set {
        factory: source.read_pose(0).map_err(|e| e.to_string())?.1,
        poses: Default::default(),
        summaries: Default::default(),
    };
    for (i, spec) in GUIDED_POSES.iter().enumerate() {
        let (meta, cal, [left, right]) = source
            .read_pose(i)
            .map_err(|e| format!("Position {}: {e}", i + 1))?;
        let s = &meta["session"];
        let points: Vec<[f64; 2]> =
            serde_json::from_value(s["points_mm"].clone()).map_err(|e| e.to_string())?;
        let refs: [f64; 4] =
            serde_json::from_value(s["reference_values"].clone()).map_err(|e| e.to_string())?;
        if s["scanner"] != id.0
            || s["driver"] != "creality-raptor"
            || s["board"] != board.serial
            || points.len() != board.points_mm.len()
            || points
                .iter()
                .flatten()
                .chain(&refs)
                .zip(
                    board
                        .points_mm
                        .iter()
                        .flatten()
                        .chain(&board.reference_values),
                )
                .any(|(x, y)| (x - y).abs() > 1e-8)
            || cal != set.factory
            || factory.is_some_and(|v| v != &cal)
        {
            return Err(format!(
                "Position {}: Scanner, Platte oder Werkskalibrierung stimmt nicht überein",
                i + 1
            ));
        }
        let decode = |r: &scan_io::raw_recording::RawRecord| {
            scan_driver::rle::decode_mjpg_gray(&r.payload, r.width.into(), r.height.into())
        };
        let (pose, mut summary, _) = capture_instant_genlocked_pose(
            &decode(&left)?,
            &decode(&right)?,
            left.width.into(),
            left.height.into(),
            &cal,
            board,
            spec.label,
        )
        .map_err(|e| format!("Position {}: {e}", i + 1))?;
        summary.slot_index = i;
        set.poses[i] = Some(pose);
        set.summaries[i] = Some(summary);
    }
    Ok(set)
}
