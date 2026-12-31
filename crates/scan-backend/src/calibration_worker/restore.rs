//! Re-evaluate the exact stereo observations, never trust archived summary scores.
use super::*;
use scan_cal::calibrate_solve::evaluate_calibration_on_poses;

#[cfg(test)]
mod edge;
#[cfg(test)]
mod fixed_replay;
#[cfg(test)]
mod pose_audit;
#[cfg(test)]
mod profiles;
mod recommend;
pub(super) mod review;
#[cfg(test)]
mod series;

// Full rows avoid artificial background taps at the edge of a cropped window.
#[cfg(test)]
fn adjacent_trace<T: Copy + Into<u16>>(image: &[T], w: usize, [u, v]: [f64; 2], bits: u32) -> bool {
    if w == 0 || v.fract() != 0. || !(1.0..(image.len() / w).saturating_sub(1) as f64).contains(&v)
    {
        return false;
    }
    let y = v as usize;
    let [above, below] = [y - 1, y + 1].map(|r| {
        let gray: Vec<_> = image[r * w..(r + 1) * w]
            .iter()
            .map(|&p| (p.into() >> bits) as u8)
            .collect();
        scan_cal::triangulate::extract_vertical_stripes_adaptive(&gray, w as u32, 1, 1, 3, 22)[0]
            .iter()
            .map(|p| p.subpixel_col)
            .collect::<Vec<_>>()
    });
    profiles::supported(u, &above, &below)
}

pub(super) struct Set {
    factory: ScannerCalibration,
    legacy_positions: Vec<String>,
    pub poses: [Option<CalibrationPoseCapture>; 9],
    pub repeats: burst::Repeats,
    pub summaries: [Option<CapturedPoseSummary>; 9],
}

fn coverage_warning(
    slots: &[usize],
    support: &[Vec<Option<scan_cal::calibrate_solve::coverage::DepthSupport>>],
) -> Option<String> {
    if slots.len() != support.len() {
        return Some("Tiefenabdeckung nicht verfügbar: Positionen nicht zugeordnet.".into());
    }
    let mut missing = Vec::new();
    let mut valid = 0;
    let mut covered = 0;
    let mut total = 0;
    for (slot, hits) in slots.iter().zip(support) {
        total += hits.len();
        valid += hits.iter().flatten().count();
        let n = hits
            .iter()
            .flatten()
            .filter(|h| h.inside_other_ranges > 0)
            .count();
        covered += n;
        if n == 0 {
            missing.push((slot + 1).to_string());
        }
    }
    if valid == 0 {
        return Some("Tiefenabdeckung nicht verfügbar: keine gültigen Stereotiefen.".into());
    }
    if total == covered && missing.is_empty() {
        return None;
    }
    let mut msg = format!(
        "Tiefenabdeckung (Werk): {covered} von {valid} gültigen Messungen liegen im Tiefenbereich derselben Laserlinie einer anderen Position. Ungültig: {}.",
        total - valid
    );
    if !missing.is_empty() {
        msg.push_str(&format!(
            " Ohne bestätigte Überlappung: Position {}.",
            missing.join(", ")
        ));
    }
    msg.push_str(" Das ist keine Aussage zur Maßgenauigkeit.");
    Some(msg)
}

#[test]
fn coverage_reports_original_slots_and_unknown_depths() {
    use scan_cal::calibrate_solve::coverage::DepthSupport;
    let hit = Some(DepthSupport {
        z_mm: 300.,
        inside_other_ranges: 1,
        nearest: Some((0, 0.)),
    });
    assert_eq!(coverage_warning(&[0, 4], &[vec![hit], vec![hit]]), None);
    let msg = coverage_warning(&[0, 4], &[vec![hit], vec![None]]).unwrap();
    assert!(msg.contains("Ungültig: 1") && msg.contains("Position 5."));
    assert!(
        coverage_warning(&[0], &[vec![None]])
            .unwrap()
            .contains("nicht verfügbar")
    );
}

pub(super) fn scores(
    summaries: &mut [Option<CapturedPoseSummary>; 9],
    poses: &[CalibrationPoseCapture],
    groups: &[usize],
    board: &CalibrationBoard,
    factory: &ScannerCalibration,
    report: &mut CalibrationSolveReport,
) {
    let slots: Vec<_> = summaries.iter().flatten().map(|s| s.slot_index).collect();
    let indices = |slot: usize| groups.iter().enumerate()
        .filter_map(move |(i, &g)| (g == slot + 1).then_some(i));
    let warning = match scan_cal::calibrate_solve::coverage::grouped_depth_support(factory, poses, groups) {
        Ok(data) => {
            let hits: Vec<Vec<_>> = slots.iter().map(|&s| indices(s)
                .flat_map(|i| data[i].iter().copied()).collect()).collect();
            coverage_warning(&slots, &hits).map(|mut message| {
                let lines: Vec<Vec<_>> = slots.iter().map(|&s| indices(s)
                    .flat_map(|i| poses[i].laser_obs.iter().map(|o| o.plane_index)).collect()).collect();
                message.push_str(&recommend::plan(summaries, &lines, &hits));
                message
            })
        }
        Err(e) => Some(format!("Tiefenabdeckung nicht verfügbar: {e}")),
    };
    if let Some(message) = warning {
        report.warnings.push(message);
    }
    for summary in summaries.iter_mut().flatten() {
        let views: Vec<_> = indices(summary.slot_index).map(|i| poses[i].clone()).collect();
        let metric =
            evaluate_calibration_on_poses(&report.calibrated, board, &views);
        summary.solved_rms_mm = (metric.laser_sample_count > 0
            && metric.laser_depth_rms_mm.is_finite())
        .then_some(metric.laser_depth_rms_mm);
        summary.laser_rms_mm =
            evaluate_calibration_on_poses(factory, board, &views)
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
        let (poses, groups) = burst::ordered(&self.poses, &self.repeats);
        let cfg = CalibrationSolveConfig {
            refine_stereo_extrinsics: refine,
            ..Default::default()
        };
        let report = if poses.len() > 9 {
            scan_cal::calibrate_solve::solve_cbr1_bursts(&self.factory, board, &poses, &cfg, &groups)?
        } else {
            solve_cbr1_calibration(&self.factory, board, &poses, &cfg)?
        };
        self.populate_review(board, snap, &poses, &groups, report)
    }

    fn base_count(&self) -> usize {
        self.summaries.iter().flatten().map(|s| s.frame_count).sum()
    }

    fn populate_review(
        &self,
        board: &CalibrationBoard,
        snap: &mut CalibrationWizardSnapshot,
        poses: &[CalibrationPoseCapture],
        groups: &[usize],
        mut report: CalibrationSolveReport,
    ) -> Result<CalibrationSolveReport, String> {
        if !self.legacy_positions.is_empty() {
            report.warnings.push(format!(
                "Altarchiv CBR1-POSE-1: keine zeitbezogenen 1056-Daten für Position(en) {}. Wiedergabe mit gespeicherter Basis.",
                self.legacy_positions.join(", ")
            ));
        }
        snap.captured_slots = self.summaries.clone();
        snap.preview_flip_x = self.factory.frame_mapping.flip_x;
        let base = self.base_count();
        if poses.len() == base {
            snap.spatial = spatial::evaluate(&self.factory, board, poses,
                groups.iter().copied(), base);
        }
        scores(
            &mut snap.captured_slots,
            &poses[..base],
            &groups[..base],
            board,
            &self.factory,
            &mut report,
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
    load_selected(source, board, id, expected, None)
}

fn load_selected(
    source: &archive::Archive,
    board: &CalibrationBoard,
    id: &scan_api::ScannerId,
    expected: Option<&ScannerCalibration>,
    extra: Option<usize>,
) -> Result<Set, String> {
    use scan_cal::capture::encode_active_calibration;
    let first = extra.unwrap_or(0);
    #[cfg(test)]
    let first = if extra.is_none() {
        (0..GUIDED_POSES.len())
            .find(|&i| source.recorded(i))
            .ok_or("Leeres Archiv")?
    } else {
        first
    };
    let mut set = Set {
        factory: source.read_pose(first).map_err(|e| e.to_string())?.1,
        legacy_positions: Vec::new(),
        poses: Default::default(),
        repeats: Default::default(),
        summaries: Default::default(),
    };
    // Compare the exact ACTCAL01 bytes. The live IMU time offset belongs to
    // property 4036 and was never part of this geometry snapshot.
    let basis = encode_active_calibration(&set.factory);
    if expected.is_some_and(|v| encode_active_calibration(v) != basis) {
        return Err("Gespeicherte ACTCAL01-Basis stimmt nicht mit dem Scanner überein".into());
    }
    for (i, spec) in GUIDED_POSES.iter().enumerate() {
        #[cfg(test)]
        if extra.is_none() && !source.recorded(i) {
            continue;
        }
        if extra.is_some_and(|slot| slot != i) {
            continue;
        }
        let count = source.frame_count(i);
        if count == 0 { return Err(format!("Position {} fehlt", i + 1)); }
        let mut rows = Vec::with_capacity(count);
        for index in 0..count {
            let (meta, cal, [left, right]) = source
                .read_member(i, index)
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
                || encode_active_calibration(&cal) != basis
            {
                return Err(format!(
                    "Position {}: Scanner, Platte oder Werkskalibrierung stimmt nicht überein",
                    i + 1
                ));
            }
            let decode = |r: &scan_io::raw_recording::RawRecord| {
                scan_driver::rle::decode_mjpg_gray(&r.payload, r.width.into(), r.height.into())
            };
            if meta["schema"] == "CBR1-POSE-1" {
                set.legacy_positions.push((i + 1).to_string());
            }
            // Old poses stay on their original geometry, even if RLE is available.
            let (g1, g2, low) = match meta.get("laser_geometry") {
                None => (decode(&left)?, decode(&right)?, None),
                Some(v) if v == archive::PROFILE => {
                    let (gray, low) = archive::decode_profile(&left)?;
                    (gray, archive::decode_profile_ir2(&right)?, Some(low))
                }
                Some(_) => return Err(format!("Position {}: Unbekannte Lasergeometrie", i+1)),
            };
            let (w, h) = (left.width.into(), left.height.into());
            let evaluate = match meta["schema"].as_str() {
                Some("CBR1-POSE-1") => scan_cal::cbr1::evaluate_cbr1_stereo_frame,
                Some("CBR1-POSE-2") => evaluate_cbr1_stereo_frame_v2,
                _ => return Err(format!("Position {}: Unbekanntes Punktmodell", i + 1)),
            };
            let ev = evaluate(&g1, &g2, w, h, &cal, board);
            let label = if extra.is_some() {
                let direction = s["extra_direction"]
                    .as_u64()
                    .and_then(|d| usize::try_from(d).ok())
                    .ok_or("Zusatzaufnahme ohne gültige Neigungsrichtung")?;
                let target = supplemental_target(i + 1, direction)?;
                let (valid, hint) = check_pose_target(&target, &ev);
                if !valid {
                    return Err(format!("Zusatzaufnahme {}: {hint}", i + 1));
                }
                if !(ev.board_distance_mm.is_finite()
                    && ev.board_tilt_xy_deg.iter().all(|v| v.is_finite())
                    && ev.cmm_rms_3d_mm <= 0.14
                    && ev.stereo_reproj_rms_px <= 0.45)
                {
                    return Err("Zusatzaufnahme: ungültige Geometrie oder Messqualität".into());
                }
                target.label
            } else {
                if count > 1 && (!check_pose_target(spec, &ev).0 || !ev.board_distance_mm.is_finite()
                    || !ev.board_tilt_deg.is_finite() || !(ev.cmm_rms_3d_mm <= 0.14 && ev.stereo_reproj_rms_px <= 0.45)) {
                    return Err(format!("Position {}: ungültiges Serienbild {}", i + 1, index + 1));
                }
                spec.label
            };
            let (mut pose, mut summary, _) = capture_evaluated_pose(
                [&g1, &g2], (w, h), &cal, board, label, &ev, low.as_deref(),
            )
            .map_err(|e| format!("Position {}: {e}", i + 1))?;
            let stride = match meta.get("solver_stride") {
                None => (pose.laser_obs.len() / 1200).max(1),
                Some(v) => v.as_u64().and_then(|n| usize::try_from(n).ok())
                    .filter(|&n| n == 1 || n == pose.laser_obs.len() / 1200 && n > 0)
                    .ok_or("Ungültige CBR1-Schrittweite")?,
            };
            if stride > 1 {
                pose.laser_obs = pose.laser_obs.into_iter().step_by(stride).collect();
                summary.laser_samples = pose.laser_obs.len();
            }
            summary.slot_index = i;
            if index == 0 { set.poses[i] = Some(pose); } else { set.repeats[i].push(pose); }
            rows.push(summary);
        }
        set.summaries[i] = Some(burst::summarize(&rows));
    }
    Ok(set)
}

#[test]
#[ignore = "requires SCAN_CBR1_ARCHIVE: nine upright Raptor Profile V3 poses, UP at +Y"]
fn private_raptor_axis_contract() {
    use scan_cal::capture::encode_active_calibration;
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
    let selected = scan_cal::cal_store::selected_override("creality-raptor", &id.0).unwrap();
    eprintln!("AXIS selected_override={}", selected.is_some());
    if let Some((_, ov)) = selected {
        let applied = ov.apply_to_factory(&set.factory);
        assert!(applied.frame_mapping.swap_cameras && applied.frame_mapping.flip_x);
        assert_eq!(encode_active_calibration(&applied), encode_active_calibration(&ov.apply_to_factory(&applied)));
    }
    let mut total = 0;
    let mut positions = Vec::new();
    for i in 0..9 {
        let (meta, cal, [a, b]) = source.read_pose(i).unwrap();
        assert_eq!(meta["laser_geometry"], archive::PROFILE);
        assert!(cal.frame_mapping.swap_cameras && cal.frame_mapping.flip_x);
        let (wire1, low) = archive::decode_profile(&a).unwrap();
        let wire2 = archive::decode_profile_ir2(&b).unwrap();
        assert!(low.iter().any(|&v| v != 0));
        let ev = evaluate_cbr1_stereo_frame_v2(&wire1, &wire2, a.width.into(), a.height.into(), &cal, &board);
        let (live, _, laser) = capture_evaluated_pose([&wire1, &wire2], (a.width.into(), a.height.into()), &cal, &board, "full", &ev, Some(&low)).unwrap();
        assert_eq!(live.laser_obs.len(), laser.samples.len());
        let stride = meta["solver_stride"].as_u64().unwrap() as usize;
        assert_eq!(set.poses[i].as_ref().unwrap().laser_obs.len(), laser.samples.len().div_ceil(stride));
        let pose = scan_cal::cbr1::scanner_in_board(&cal, ev.board_to_ir1.as_ref().unwrap());
        let [x, y, z] = pose.translation;
        let table = [75. - y, 90. - x, -z];
        eprintln!("AXIS pos={} xyz={table:.2?} n={} reproj={:.4}", i+1, ev.stereo_dots.len(), ev.stereo_reproj_rms_px);
        positions.push(table);
        assert!(ev.stereo_reproj_rms_px <= 0.45 && table[2] > 0.);
        for d in ev.stereo_dots {
            assert_eq!(board.points_mm[d.dot_index], d.board_mm);
            for ([u, v], [cu, cv]) in [(d.cam2_raw_uv, d.ir1_cal_uv), (d.cam1_raw_uv, d.ir2_cal_uv)] {
                assert!((u + cu - (f64::from(a.width) - 1.)).abs() < 1e-8);
                assert_eq!(v, cv);
            }
            total += 1;
        }
    }
    eprintln!("AXIS total={total}");
    assert!(positions[5][1] > 0. && positions[6][1] < 0.);
    assert!(positions[7][0] > 0. && positions[8][0] < 0.);
}

#[test]
#[ignore = "requires SCAN_CBR1_ARCHIVE with nine private stereo pairs"]
fn private_cbr1_lengths() {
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
    if let Some(test) = std::env::var_os("SCAN_CBR1_HOLDOUT") {
        fixed_replay::cross_session(&source, std::path::Path::new(&test), &board, &id);
        return;
    }
    let set = load(&source, &board, &id, None).unwrap();
    let mut poses = set.poses.map(Option::unwrap);
    if std::env::var_os("SCAN_CBR1_ALL_ROWS").is_some() {
        let cal = &set.factory;
        for (i, p) in poses.iter_mut().enumerate() {
            let (_, _, [l, r]) = source.read_pose(i).unwrap();
            let (w, h) = (usize::from(l.width), usize::from(l.height));
            let a = scan_driver::rle::decode_mjpg_gray(&l.payload, w, h).unwrap();
            let b = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
            let (w, h) = (w as u32, h as u32);
            let pose = scan_cal::cbr1::evaluate_cbr1_stereo_frame(&a, &b, w, h, cal, &board)
                .board_to_ir1
                .unwrap();
            let dense = scan_cal::cbr1::evaluate_cbr1_laser_on_board_all_rows(
                &a, &b, w, h, cal, &board, &pose,
            );
            let all: Vec<_> = dense
                .samples
                .into_iter()
                .map(|s| PoseLaserObservation {
                    plane_index: s.plane_index,
                    ir1_cal_uv: s.ir1_cal_uv,
                    ir2_cal_uv: s.ir2_cal_uv,
                })
                .collect();
            let even = all.iter().filter(|s| s.ir1_cal_uv[1] % 2. == 0.);
            let stride = (even.clone().count() / 1200).max(1);
            assert!(even.step_by(stride).eq(p.laser_obs.iter()), "pose {i}");
            eprintln!("ALL_ROWS {i}: {} -> {}", p.laser_obs.len(), all.len());
            p.laser_obs = all;
        }
    }
    if std::env::var_os("SCAN_CBR1_TEN_TEST").is_some() {
        assert!(std::env::var_os("SCAN_CBR1_DISK_TEST").is_none());
        assert!(std::env::var_os("SCAN_CBR1_EDGE_TEST").is_none());
        let map = &set.factory.frame_mapping;
        for (i, p) in poses.iter_mut().enumerate() {
            let (_, _, [l, _]) = source.read_pose(i).unwrap();
            let w = usize::from(l.width);
            let ten =
                scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, l.height.into()).unwrap();
            let pairs =
                scan_cal::cbr1::precision::paired_centers(&ten, l.width.into(), l.height.into())
                    .unwrap();
            let flip = |u: f64| if map.flip_x { (w - 1) as f64 - u } else { u };
            let mut max = 0f64;
            for d in &mut p.dots {
                let uv = if map.swap_cameras {
                    &mut d.ir2_cal_uv
                } else {
                    &mut d.ir1_cal_uv
                };
                let (b, [x, y]) = pairs
                    .iter()
                    .copied()
                    .find(|(b, _)| (flip(b.u) - uv[0]).hypot(b.v - uv[1]) < 1e-6)
                    .unwrap();
                max = max.max((b.u - x).hypot(b.v - y));
                *uv = [flip(x), y];
            }
            eprintln!("TEN pose={} dots={} max={max}", i + 1, p.dots.len());
        }
    }
    if std::env::var_os("SCAN_CBR1_DISK_TEST").is_some() {
        assert!(std::env::var_os("SCAN_CBR1_EDGE_TEST").is_none());
        let cal = &set.factory;
        for (i, p) in poses.iter_mut().enumerate() {
            let (_, _, [l, r]) = source.read_pose(i).unwrap();
            let w = usize::from(l.width);
            let h = usize::from(l.height);
            let left = scan_driver::rle::decode_mjpg_gray(&l.payload, w, h).unwrap();
            let right = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
            let ten = scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, h).map(|v| {
                assert_eq!(v.len(), left.len());
                assert!(v.iter().zip(&left).all(|(&x, &y)| x >> 2 == u16::from(y)));
                v.iter().filter(|&&x| x & 3 != 0).count()
            });
            let eval = scan_cal::cbr1::evaluate_cbr1_stereo_frame(
                &left,
                &right,
                l.width.into(),
                l.height.into(),
                cal,
                &board,
            );
            let pose = eval.board_to_ir1.unwrap();
            let mut max = 0f64;
            for d in &mut p.dots {
                let [x, y] = d.board_mm;
                for (j, uv) in [&mut d.ir1_cal_uv, &mut d.ir2_cal_uv]
                    .into_iter()
                    .enumerate()
                {
                    let bias = edge::disk_bias(|dx, dy| {
                        let q = pose.transform_point([x + dx, y + dy, 0.]);
                        if j == 0 {
                            scan_cal::geometry::project_point(
                                q,
                                &cal.ir1_intrinsics,
                                &cal.ir1_distortion,
                            )
                        } else {
                            scan_cal::geometry::project_point(
                                cal.ir1_to_ir2.transform_point(q),
                                &cal.ir2_intrinsics,
                                &cal.ir2_distortion,
                            )
                        }
                    })
                    .unwrap();
                    max = max.max(bias[0].hypot(bias[1]));
                    uv[0] -= bias[0];
                    uv[1] -= bias[1];
                }
            }
            eprintln!(
                "DISK pose={} dots={} max={max} lowbits={ten:?}",
                i + 1,
                p.dots.len()
            );
        }
    }
    if std::env::var_os("SCAN_CBR1_EDGE_TEST").is_some() {
        let map = &set.factory.frame_mapping;
        let mut counts = [0usize; 2];
        for (i, p) in poses.iter_mut().enumerate() {
            let (_, _, records) = source.read_pose(i).unwrap();
            for (cam, r) in records.iter().enumerate() {
                let w = usize::from(r.width);
                let img =
                    scan_driver::rle::decode_mjpg_gray(&r.payload, w, r.height.into()).unwrap();
                let blobs =
                    scan_cal::cbr1::detect_cbr1_blobs(&img, r.width.into(), r.height.into());
                let flip = |u: f64| if map.flip_x { (w - 1) as f64 - u } else { u };
                for d in &mut p.dots {
                    let uv = if (cam == 0) != map.swap_cameras {
                        &mut d.ir1_cal_uv
                    } else {
                        &mut d.ir2_cal_uv
                    };
                    let xy = [flip(uv[0]), uv[1]];
                    let blob = blobs
                        .iter()
                        .find(|b| (b.u - xy[0]).hypot(b.v - xy[1]) < 1e-5)
                        .unwrap();
                    let alt = edge::center(
                        &img,
                        w,
                        xy,
                        (blob.area_px as f64 / std::f64::consts::PI).sqrt(),
                    );
                    counts[usize::from(alt.is_some())] += 1;
                    if i == 5 && matches!(d.dot_index, 33 | 35) {
                        eprintln!(
                            "EDGE cam={cam} dot={} raw={xy:?} new={alt:?} sat={} peak={} ratio={}",
                            d.dot_index,
                            blob.saturated_fraction,
                            blob.peak_intensity,
                            blob.circularity
                        );
                    }
                    if let Some([x, y]) = alt {
                        *uv = [flip(x), y];
                    }
                }
            }
        }
        eprintln!("EDGE fallback/refit={counts:?}");
    }
    if std::env::var_os("SCAN_CBR1_STRIPE_TEST").is_some() {
        let map = &set.factory.frame_mapping;
        assert!(
            map.swap_cameras,
            "secondary-ray control requires RLE on calibration IR2"
        );
        let mut profile = scan_compute::ComputeProfile::default();
        profile.stripes.row_stride = 1;
        let pipeline = scan_compute::DepthPipeline::cpu_reference(profile);
        let cfg = CalibrationSolveConfig {
            refine_stereo_extrinsics: true,
            ..Default::default()
        };

        let validate = if std::env::var_os("SCAN_CBR1_CLAIMS").is_some() {
            assert!(std::env::var_os("SCAN_CBR1_OVERLAP").is_none());
            scan_cal::calibrate_solve::validate_cbr1_claim_lengths
        } else if std::env::var_os("SCAN_CBR1_OVERLAP").is_some() {
            assert_eq!(std::env::var("SCAN_CBR1_CENTER").as_deref(), Ok("guard"));
            scan_cal::calibrate_solve::validate_cbr1_overlap_lengths
        } else {
            scan_cal::calibrate_solve::validate_cbr1_lengths
        };
        let solve = |obs: &[_]| validate(&set.factory, &board, obs, &cfg).unwrap();
        let before = solve(&poses);
        if std::env::var_os("SCAN_CBR1_FIXED_REPLAY").is_some() {
            fixed_replay::run(&source, &board, &before, &set.factory);
            return;
        }
        let mut profile_csv = std::env::var_os("SCAN_CBR1_PROFILE_CSV").map(|path| {
            use std::io::Write;
            let mut out=std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
            writeln!(out,"pose,line,index,error,rle_peak,rle_bg,rle_width,rle_full,jpeg_peak,jpeg_bg,jpeg_width,jpeg_full,rle_dz,rle_dn,jpeg_dz,jpeg_dn,primary_mm,joint_mm,joint_rle_dz,joint_rle_dn,joint_jpeg_dz,joint_jpeg_dn,half_rle_dz,half_rle_dn,half_jpeg_dz,half_jpeg_dn,secondary_bias_px,offset_joint_mm").unwrap();
            out
        });
        let mut windows = std::env::var_os("SCAN_CBR1_WINDOWS_CSV").map(|path| {
            use std::io::Write;
            assert!(profile_csv.is_some(), "also set SCAN_CBR1_PROFILE_CSV");
            let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
            write!(out, "pose,index,line,camera,u,v").unwrap();
            for i in -24..=24 {
                write!(out, ",dn{i}").unwrap();
            }
            writeln!(out).unwrap();
            out
        });
        let mut measured_rows = Vec::new();
        let mut neighbours = Vec::new();
        let mut shifted = 0usize;
        for (i, p) in poses.iter_mut().enumerate() {
            let (_, _, [l, _]) = source.read_pose(i).unwrap();
            let (w, h) = (u32::from(l.width), u32::from(l.height));
            let (gray, bits) = scan_driver::rle::extract_gray8_with_low2_from_rle(
                &l.payload, w as usize, h as usize,
            )
            .unwrap();
            let orig =
                scan_cal::triangulate::extract_vertical_stripes_adaptive(&gray, w, h, 1, 1, 22);
            let mut rows = orig.clone();
            pipeline
                .refine_ir1_10bit(&mut rows, &gray, &bits, w, h)
                .unwrap();
            let flip = |u: f64| if map.flip_x { f64::from(w - 1) - u } else { u };
            let mut candidates = Vec::new();
            for obs in &mut p.laser_obs {
                let [u, v] = obs.ir2_cal_uv;
                let row = v as usize;
                assert_eq!(v, row as f64);
                let k = orig[row]
                    .iter()
                    .position(|q| flip(q.subpixel_col) == u)
                    .unwrap();
                let new = flip(rows[row][k].subpixel_col);
                shifted += usize::from(new != u);
                obs.ir2_cal_uv[0] = new;
                let mut adjacent = Vec::new();
                for r in [row.checked_sub(1), Some(row + 1)].into_iter().flatten() {
                    if let Some(peaks) = rows.get(r) {
                        for peak in peaks {
                            let x = flip(peak.subpixel_col);
                            if (x - new).abs() <= 2.0 {
                                adjacent.push([x, r as f64]);
                            }
                        }
                    }
                }
                candidates.push(adjacent);
            }
            if std::env::var_os("SCAN_CBR1_SATELLITE_CSV").is_some() {
                measured_rows.push(
                    rows.iter()
                        .map(|row| row.iter().map(|p| flip(p.subpixel_col)).collect::<Vec<_>>())
                        .collect::<Vec<_>>(),
                );
            }
            neighbours.push(candidates);
        }
        let dual = scan_cal::calibrate_solve::validate_cbr1_dual_lengths(
            &set.factory,
            &board,
            &poses,
            &cfg,
        )
        .unwrap();
        let single = solve(&poses);
        // Offline hypotheses only; never modify the original observations.
        let satellite = std::env::var_os("SCAN_CBR1_SATELLITE_CSV");
        let half = std::env::var_os("SCAN_CBR1_HALF_CSV");
        assert!(satellite.is_none() || half.is_none());
        let paired = satellite.is_some();
        let center = std::env::var_os("SCAN_CBR1_CENTER").map(|v| v.into_string().unwrap());
        if let Some(mode) = center.as_deref() {
            assert!(
                paired
                    && matches!(
                        mode,
                        "jpeg"
                            | "rle"
                            | "both"
                            | "mixed"
                            | "trace"
                            | "guard"
                            | "soft"
                            | "symmetric"
                            | "sustained"
                            | "stereo-step"
                            | "fractional"
                            | "bracket"
                            | "fractional-unique"
                            | "step"
                            | "gauss"
                            | "gauss-jpeg"
                            | "gauss-rle"
                            | "gauss-fixed"
                    )
            );
            eprintln!("extended capped center: {mode}");
        }
        if let Some(path) = satellite.or(half) {
            use std::io::Write;
            let mut out = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
            let mut cross = std::env::var_os("SCAN_CBR1_CROSS_CSV").map(|path| {
                let mut log = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
                writeln!(log, "variant,pose,index,line,du1,du2,dv2,base,pick,fit,both").unwrap();
                log
            });
            let mut zones = std::env::var_os("SCAN_CBR1_ZONES_CSV").map(|path| {
                assert!(paired && std::env::var_os("SCAN_CBR1_STEREO_CSV").is_some());
                let mut log = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
                writeln!(
                    log,
                    "pose,index,line,x_mm,y_mm,depth_mm,dn0,dn1,dn0_half,dn1_half"
                )
                .unwrap();
                log
            });
            let mut stereo = std::env::var_os("SCAN_CBR1_STEREO_CSV").map(|path| {
                assert!(paired);
                let mut log = std::io::BufWriter::new(std::fs::File::create_new(path).unwrap());
                writeln!(
                    log,
                    "pose,index,line,raw_mm,raw_gap_mm,offset_mm,offset_gap_mm,depth_mm,depth_gap_mm,raw_z_mm,du_px"
                )
                .unwrap();
                log
            });
            writeln!(
                out,
                "variant,pose,index,line,du1,du2,bias,primary,joint,corrected"
            )
            .unwrap();
            let names: &[&str] = if paired {
                &[
                    "paired",
                    "same_sign",
                    "within_one",
                    "unique",
                    "supported",
                    "projected",
                    "weak3",
                    "extended",
                ]
            } else {
                &["jpeg", "rle", "both"]
            };
            let mut variants = vec![poses.clone(); names.len()];
            let mut shifts = Vec::new();
            for (i, pose) in poses.iter().enumerate() {
                let (_, _, [l, r]) = source.read_pose(i).unwrap();
                assert_eq!((l.width, l.height), (r.width, r.height));
                let (w, h) = (usize::from(l.width), usize::from(l.height));
                let left = scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, h).unwrap();
                let right = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
                let flip = |u| if map.flip_x { (w - 1) as f64 - u } else { u };
                let mut deltas = Vec::new();
                for (j, obs) in pose.laser_obs.iter().enumerate() {
                    let [u, v] = obs.ir1_cal_uv;
                    let [x, y] = obs.ir2_cal_uv;
                    let (a, b) = if paired {
                        (
                            profiles::satellite(&right, w, [flip(u), v], 0).map(flip),
                            profiles::satellite(&left, w, [flip(x), y], 2).map(flip),
                        )
                    } else {
                        (
                            profiles::half_center(&right, w, [flip(u), v]).map(flip),
                            profiles::half_center(&left, w, [flip(x), y]).map(flip),
                        )
                    };
                    deltas.push([a.map_or(f64::NAN, |p| p - u), b.map_or(f64::NAN, |p| p - x)]);
                    for (k, variant) in variants[..3].iter_mut().enumerate() {
                        let sample = &mut variant[i].laser_obs[j];
                        if paired {
                            if let (Some(p), Some(q)) = (a, b) {
                                let (da, db) = (p - u, q - x);
                                if k == 0
                                    || (k == 1 && da * db > 0.)
                                    || (k == 2 && (da - db).abs() <= 1.)
                                {
                                    sample.ir1_cal_uv[0] = p;
                                    sample.ir2_cal_uv[0] = q;
                                }
                            }
                        } else {
                            if k != 1 {
                                sample.ir1_cal_uv[0] = a.unwrap_or(u);
                            }
                            if k != 0 {
                                sample.ir2_cal_uv[0] = b.unwrap_or(x);
                            }
                        }
                    }
                }
                if paired {
                    let (input, output) = variants.split_at_mut(3);
                    let proposals = &input[0][i].laser_obs;
                    for (j, candidate) in proposals.iter().enumerate() {
                        if *candidate == pose.laser_obs[j] {
                            continue;
                        }
                        let target = [candidate.ir1_cal_uv, candidate.ir2_cal_uv];
                        let occupied = pose
                            .laser_obs
                            .iter()
                            .chain(proposals)
                            .enumerate()
                            .filter(|(k, _)| *k != proposals.len() + j)
                            .map(|(_, obs)| [obs.ir1_cal_uv, obs.ir2_cal_uv]);
                        if !profiles::unclaimed(target, occupied) {
                            continue;
                        }
                        output[0][i].laser_obs[j] = *candidate;
                        let [[u, v], [x, y]] = target;
                        let jpeg = adjacent_trace(&right, w, [flip(u), v], 0);
                        let rle = adjacent_trace(&left, w, [flip(x), y], 2);
                        eprintln!("TRACE pose={} index={j} jpeg={jpeg} rle={rle}", i + 1);
                        if jpeg && rle {
                            output[1][i].laser_obs[j] = *candidate;
                        }
                    }
                    // Audit original matches before any reassignments. Never use board
                    // residuals to choose a replacement in the held-out pose.
                    let cal = &set.factory;
                    let project = |p| {
                        scan_cal::geometry::project_point(
                            cal.ir1_to_ir2.transform_point(p),
                            &cal.ir2_intrinsics,
                            &cal.ir2_distortion,
                        )
                    };
                    let mut alternatives = Vec::new();
                    let mut targets = vec![None; pose.laser_obs.len()];
                    for group in profiles::shared_hits(pose.laser_obs.iter().map(|o| o.ir2_cal_uv))
                    {
                        for &j in &group {
                            let obs = &pose.laser_obs[j];
                            let [x, y] = obs.ir2_cal_uv;
                            let [u, v] = obs.ir1_cal_uv;
                            let ray = scan_cal::geometry::undistort_pixel(
                                u,
                                v,
                                &cal.ir1_intrinsics,
                                &cal.ir1_distortion,
                            );
                            let sheet = cal
                                .laser_planes
                                .iter()
                                .find(|p| p.index as usize == obs.plane_index as usize)
                                .and_then(|p| scan_cal::triangulate::intersect_ray_plane(ray, p))
                                .and_then(project);
                            let rows = &measured_rows[i];
                            let nearby: Vec<_> = rows
                                .iter()
                                .enumerate()
                                .skip((y as usize).saturating_sub(3))
                                .take(7)
                                .flat_map(|(r, hits)| {
                                    hits.iter()
                                        .filter(move |&&u| (u - x).abs() <= 3.)
                                        .map(move |&u| (r, u))
                                })
                                .collect();
                            eprintln!(
                                "SHARED pose={} group={group:?} j={j} row={y} x={x} sheet={sheet:?} nearby={nearby:?}",
                                i + 1
                            );
                            if let Some((px, py)) = sheet
                                && (px - x).abs() <= 2.
                                && let Some(hit) = profiles::projected_peak(rows, x, py)
                                && (hit[1] - y).abs() <= 2.
                            {
                                targets[j] = Some(hit);
                                if hit[1] != y {
                                    alternatives.push((j, hit));
                                }
                            }
                        }
                    }
                    let propose = |radius| {
                        let mut wide = pose.laser_obs.clone();
                        for obs in &mut wide {
                            let [u, v] = obs.ir1_cal_uv;
                            let [x, y] = obs.ir2_cal_uv;
                            if let (Some(a), Some(b)) = (
                                profiles::context_run(&right, w, [flip(u), v], 0, 3, radius),
                                profiles::context_run(&left, w, [flip(x), y], 2, 3, radius),
                            ) {
                                obs.ir1_cal_uv[0] = flip(a);
                                obs.ir2_cal_uv[0] = flip(b);
                            }
                        }
                        wide
                    };
                    let wide = propose(24);
                    let extended = propose(32);
                    for (dst, proposals) in [
                        (2, proposals.as_slice()),
                        (3, wide.as_slice()),
                        (4, extended.as_slice()),
                    ] {
                        // Predict from the factory sheet, never from the held-out board residual.
                        let mut projected = pose.laser_obs.clone();
                        for (j, candidate) in proposals.iter().enumerate() {
                            if *candidate == pose.laser_obs[j] {
                                continue;
                            }
                            let [u, v] = candidate.ir1_cal_uv;
                            let [x, y] = candidate.ir2_cal_uv;
                            let ray = scan_cal::geometry::undistort_pixel(
                                u,
                                v,
                                &cal.ir1_intrinsics,
                                &cal.ir1_distortion,
                            );
                            let Some(plane) = cal
                                .laser_planes
                                .iter()
                                .find(|p| p.index as usize == candidate.plane_index as usize)
                            else {
                                continue;
                            };
                            let Some(point) =
                                scan_cal::triangulate::intersect_ray_plane(ray, plane)
                            else {
                                continue;
                            };
                            let Some((_, py)) = scan_cal::geometry::project_point(
                                cal.ir1_to_ir2.transform_point(point),
                                &cal.ir2_intrinsics,
                                &cal.ir2_distortion,
                            ) else {
                                continue;
                            };
                            let hit = profiles::projected_peak(&measured_rows[i], x, py);
                            eprintln!(
                                "ROW variant={dst} pose={} index={j} original={y} prediction={py} hit={hit:?}",
                                i + 1
                            );
                            if let Some(uv) = hit
                                && (uv[1] - y).abs() <= 2.
                            {
                                projected[j] = *candidate;
                                projected[j].ir2_cal_uv = uv;
                            }
                        }
                        for (j, candidate) in projected.iter().enumerate() {
                            if *candidate == pose.laser_obs[j] {
                                continue;
                            }
                            let occupied = pose
                                .laser_obs
                                .iter()
                                .chain(&projected)
                                .enumerate()
                                .filter(|(k, _)| *k != projected.len() + j)
                                .map(|(_, obs)| [obs.ir1_cal_uv, obs.ir2_cal_uv]);
                            let [u, v] = candidate.ir1_cal_uv;
                            let [x, y] = candidate.ir2_cal_uv;
                            if profiles::unclaimed([[u, v], [x, y]], occupied)
                                && adjacent_trace(&right, w, [flip(u), v], 0)
                                && adjacent_trace(&left, w, [flip(x), y], 2)
                            {
                                output[dst][i].laser_obs[j] = *candidate;
                            }
                        }
                    }
                    if std::env::var_os("SCAN_CBR1_GROUP_TEST").is_some() {
                        assert!(std::env::var_os("SCAN_CBR1_SHARED_TEST").is_none());
                        let samples = &mut output[4][i].laser_obs;
                        let source: Vec<_> = samples.iter().map(|o| o.ir2_cal_uv).collect();
                        for (j, obs) in samples.iter().enumerate() {
                            if *obs != pose.laser_obs[j] {
                                targets[j] = None;
                            }
                        }
                        let moves = profiles::resolve_groups(&source, &targets);
                        let count = moves.len();
                        for (j, hit) in moves {
                            samples[j].ir2_cal_uv = hit;
                        }
                        let remaining = profiles::shared_hits(samples.iter().map(|o| o.ir2_cal_uv));
                        let repeated: usize = remaining.iter().map(Vec::len).sum();
                        eprintln!("GROUP pose={} moves={count} repeated={repeated}", i + 1);
                    }
                    if std::env::var_os("SCAN_CBR1_SHARED_TEST").is_some() {
                        let samples = &mut output[4][i].laser_obs;
                        for &(j, hit) in &alternatives {
                            if samples[j] == pose.laser_obs[j]
                                && !samples
                                    .iter()
                                    .map(|s| s.ir2_cal_uv)
                                    .chain(
                                        alternatives.iter().filter(|(k, _)| *k != j).map(|p| p.1),
                                    )
                                    .any(|[u, v]| v == hit[1] && (u - hit[0]).abs() <= 0.5)
                            {
                                eprintln!("REPAIR pose={} j={j} hit={hit:?}", i + 1);
                                samples[j].ir2_cal_uv = hit;
                            }
                        }
                    }
                }
                if let Some(mode) = center.as_deref() {
                    assert_eq!(names.last(), Some(&"extended"));
                    let mut interpolated = 0usize;
                    let mut shared = std::collections::BTreeSet::new();
                    if mode == "fractional-unique" {
                        let hits = pose.laser_obs.iter().map(|o| o.ir2_cal_uv);
                        shared.extend(profiles::shared_hits(hits).into_iter().flatten());
                    }
                    let samples = &mut variants.last_mut().unwrap()[i].laser_obs;
                    for (j, obs) in samples.iter_mut().enumerate() {
                        let mode = match mode {
                            "fractional-unique" if shared.contains(&j) => "symmetric",
                            "fractional-unique" => "fractional",
                            other => other,
                        };
                        let [u, v] = obs.ir1_cal_uv;
                        let [x, y] = obs.ir2_cal_uv;
                        if mode == "mixed"
                            && !profiles::try_mixed(&left, &right, w, [flip(x), y], [flip(u), v])
                        {
                            // Retain both original centers and the observation.
                            continue;
                        }
                        if mode == "step" {
                            obs.ir1_cal_uv[0] = profiles::step_center(&right, w, [flip(u), v], 0)
                                .map(flip)
                                .unwrap_or(u);
                            obs.ir2_cal_uv[0] = profiles::step_center(&left, w, [flip(x), y], 2)
                                .map(flip)
                                .unwrap_or(x);
                            continue;
                        }
                        let mode = if matches!(mode, "stereo-step" | "fractional" | "bracket") {
                            let cal = &set.factory;
                            let project = |col, row| {
                                let plane = cal
                                    .laser_planes
                                    .iter()
                                    .find(|p| p.index as usize == obs.plane_index as usize)?;
                                let ray = scan_cal::geometry::undistort_pixel(
                                    flip(col),
                                    row,
                                    &cal.ir1_intrinsics,
                                    &cal.ir1_distortion,
                                );
                                let point = scan_cal::triangulate::intersect_ray_plane(ray, plane)?;
                                let (px, py) = scan_cal::geometry::project_point(
                                    cal.ir1_to_ir2.transform_point(point),
                                    &cal.ir2_intrinsics,
                                    &cal.ir2_distortion,
                                )?;
                                Some((flip(px), py))
                            };
                            if matches!(mode, "fractional" | "bracket") {
                                if let Some(a) =
                                    profiles::symmetric_center(&right, w, [flip(u), v], 0)
                                    && let Some((_, target)) = project(a, v)
                                    && let Some([b, row]) =
                                        profiles::fractional_rle(&left, w, [flip(x), y], target)
                                            .or_else(|| {
                                                if mode != "bracket" || (target - y).abs() <= 1. {
                                                    return None;
                                                }
                                                profiles::measured_bracket(
                                                    &left,
                                                    w,
                                                    &measured_rows[i],
                                                    [x, y],
                                                    target,
                                                    flip,
                                                )
                                            })
                                {
                                    obs.ir1_cal_uv[0] = flip(a);
                                    obs.ir2_cal_uv = [flip(b), row];
                                    interpolated += 1;
                                    continue;
                                }
                            } else if let Some([a, b]) = profiles::stereo_step(
                                &right,
                                &left,
                                w,
                                [flip(u), v],
                                [flip(x), y],
                                project,
                            ) {
                                obs.ir1_cal_uv[0] = flip(a);
                                obs.ir2_cal_uv[0] = flip(b);
                                eprintln!("STEREO_STEP pose={} line={}", i + 1, obs.plane_index);
                                continue;
                            }
                            "symmetric"
                        } else {
                            mode
                        };
                        if matches!(mode, "guard" | "soft" | "symmetric" | "sustained")
                            || mode.starts_with("gauss")
                        {
                            // Modes name physical streams, not calibrated camera indices.
                            let jpeg = if mode == "sustained" {
                                profiles::sustained_center
                            } else if mode == "symmetric" {
                                profiles::symmetric_center
                            } else if mode == "soft" {
                                profiles::soft_center
                            } else if mode == "gauss-fixed" {
                                profiles::fixed_gaussian_center
                            } else if matches!(mode, "gauss" | "gauss-jpeg") {
                                profiles::gaussian_center
                            } else {
                                profiles::guarded_center
                            };
                            let rle = if mode == "sustained" {
                                profiles::sustained_center
                            } else if mode == "symmetric" {
                                profiles::symmetric_center
                            } else if mode == "soft" {
                                profiles::soft_center
                            } else if mode == "gauss-fixed" {
                                profiles::fixed_gaussian_center
                            } else if matches!(mode, "gauss" | "gauss-rle") {
                                profiles::gaussian_center
                            } else {
                                profiles::guarded_center
                            };
                            obs.ir1_cal_uv[0] =
                                jpeg(&right, w, [flip(u), v], 0).map(flip).unwrap_or(u);
                            obs.ir2_cal_uv[0] =
                                rle(&left, w, [flip(x), y], 2).map(flip).unwrap_or(x);
                            continue;
                        }
                        if mode == "trace" {
                            obs.ir1_cal_uv[0] = profiles::trace_center(&right, w, [flip(u), v], 0)
                                .map(flip)
                                .unwrap_or(u);
                            obs.ir2_cal_uv[0] = profiles::trace_center(&left, w, [flip(x), y], 2)
                                .map(flip)
                                .unwrap_or(x);
                            continue;
                        }
                        if mode != "rle" {
                            obs.ir1_cal_uv[0] = profiles::capped(&right, w, [flip(u), v], 0)
                                .map(flip)
                                .unwrap_or(u);
                        }
                        if mode != "jpeg" {
                            obs.ir2_cal_uv[0] = profiles::capped(&left, w, [flip(x), y], 2)
                                .map(flip)
                                .unwrap_or(x);
                        }
                    }
                    if matches!(mode, "fractional" | "bracket" | "fractional-unique") {
                        eprintln!("FRACTIONAL pose={} used={interpolated}", i + 1);
                    }
                }
                shifts.push(deltas);
            }
            for (name, variant) in names.iter().zip(&variants) {
                if *name == "extended" {
                    let support =
                        scan_cal::calibrate_solve::coverage::depth_support(&set.factory, variant)
                            .unwrap();
                    for (i, hits) in support.iter().enumerate() {
                        assert_eq!(hits.len(), variant[i].laser_obs.len());
                        let valid = hits.iter().flatten().count();
                        let covered = hits
                            .iter()
                            .flatten()
                            .filter(|h| h.inside_other_ranges > 0)
                            .count();
                        let mut gaps: Vec<_> = hits
                            .iter()
                            .flatten()
                            .filter_map(|h| h.nearest.map(|(_, d)| d))
                            .collect();
                        gaps.sort_unstable_by(f64::total_cmp);
                        eprintln!(
                            "COVERAGE pose={} total={} valid={valid} covered={covered} peers={} min={:?} middle={:?} max={:?}",
                            i + 1,
                            hits.len(),
                            gaps.len(),
                            gaps.first(),
                            gaps.get(gaps.len() / 2),
                            gaps.last()
                        );
                    }
                }
                for fold in solve(variant) {
                    let i = fold.index;
                    assert_eq!(fold.rms_mm, single[i].rms_mm);
                    if let Some(log) = cross.as_mut() {
                        assert_eq!(poses[i].dots, variant[i].dots);
                        let pick = single[i].frozen_depth_errors(&board, &variant[i]);
                        let fit = fold.frozen_depth_errors(&board, &poses[i]);
                        assert_eq!(pick.len(), fit.len());
                        for (j, original) in poses[i].laser_obs.iter().enumerate() {
                            let q = &variant[i].laser_obs[j];
                            assert_eq!(q.plane_index, original.plane_index);
                            assert_eq!(q.ir1_cal_uv[1], original.ir1_cal_uv[1]);
                            let du1 = q.ir1_cal_uv[0] - original.ir1_cal_uv[0];
                            let du2 = q.ir2_cal_uv[0] - original.ir2_cal_uv[0];
                            let dv2 = q.ir2_cal_uv[1] - original.ir2_cal_uv[1];
                            let [a, b, c, d] = [
                                single[i].depth_errors[j][1],
                                pick[j],
                                fit[j],
                                fold.depth_errors[j][1],
                            ]
                            .map(|x| x.unwrap_or(f64::NAN));
                            writeln!(
                                log,
                                "{name},{},{j},{},{du1},{du2},{dv2},{a},{b},{c},{d}",
                                i + 1,
                                original.plane_index
                            )
                            .unwrap();
                        }
                    }
                    let bias = fold.secondary_bias_px.unwrap();
                    for (j, [du, dx]) in shifts[i].iter().enumerate() {
                        let original = &poses[i].laser_obs[j];
                        let line = original.plane_index;
                        let adjusted = &variant[i].laser_obs[j];
                        let (du, dx) = if matches!(
                            *name,
                            "unique" | "supported" | "projected" | "weak3" | "extended"
                        ) {
                            (
                                adjusted.ir1_cal_uv[0] - original.ir1_cal_uv[0],
                                adjusted.ir2_cal_uv[0] - original.ir2_cal_uv[0],
                            )
                        } else {
                            (*du, *dx)
                        };
                        if *name == "extended"
                            && let Some(log) = stereo.as_mut()
                        {
                            if let Some(reason) = fold.primary_miss[j] {
                                eprintln!("MISS pose={} index={j} line={line} {reason:?}", i + 1);
                            }
                            let [a, b] = fold.stereo_control[j].unwrap_or([f64::NAN; 2]);
                            let [c, d] = fold
                                .offset_stereo_control(adjusted)
                                .unwrap_or([f64::NAN; 2]);
                            let [e, f, z, du] =
                                fold.depth_stereo_control(adjusted).unwrap_or([f64::NAN; 4]);
                            if let Some(zone) = zones.as_mut() {
                                let [x, y] = fold.board_xy_mm[j].unwrap_or([f64::NAN; 2]);
                                if let Some(scan_cal::calibrate_solve::BoardMiss::Window {
                                    xy_mm,
                                }) = fold.primary_miss[j]
                                {
                                    assert_eq!([x, y], xy_mm);
                                }
                                let normal = |h| {
                                    fold.depth_column_response(adjusted, h)
                                        .map(|pair| pair.map(|v| v[1]))
                                        .unwrap_or([f64::NAN; 2])
                                };
                                let [r, s] = normal(1e-4);
                                let [t, u] = normal(5e-5);
                                writeln!(zone, "{},{j},{line},{x},{y},{e},{r},{s},{t},{u}", i + 1)
                                    .unwrap();
                            }
                            writeln!(log, "{},{j},{line},{a},{b},{c},{d},{e},{f},{z},{du}", i + 1)
                                .unwrap();
                        }
                        writeln!(
                            out,
                            "{name},{},{j},{line},{du},{dx},{bias},{},{},{}",
                            i + 1,
                            fold.primary_mm[j].unwrap_or(f64::NAN),
                            fold.joint_mm[j].unwrap_or(f64::NAN),
                            fold.offset_joint_mm[j].unwrap_or(f64::NAN)
                        )
                        .unwrap();
                    }
                }
            }
            out.flush().unwrap();
            if let Some(mut log) = cross {
                log.flush().unwrap();
            }
            if let Some(mut log) = stereo {
                log.flush().unwrap();
            }
            if let Some(mut log) = zones {
                log.flush().unwrap();
            }
        }
        let mut both = [[0f64; 4]; 8];
        let mut paired = [0usize; 8];
        let mut train = [0usize; 2];
        let mut availability = [0usize; 16];
        // Old/new pairs: primary, secondary, joint with explicit primary fallback.
        let mut normals = [[([0f64; 6], [0f64; 6], 0usize); 8]; 2];
        let mut fits = [0usize; 4];
        // Each observation contributes once per partition, never excluded by a bin.
        let mut views = std::collections::BTreeMap::new();
        for (one, two) in single.iter().zip(&dual) {
            assert_eq!(one.index, two.index);
            assert_eq!(one.rms_mm, two.rms_mm);
            assert_eq!(one.laser_planes_updated, two.laser_planes_updated);
            assert_eq!(one.stereo_control, two.stereo_control);
            assert_eq!(one.dot_height_mm, two.dot_height_mm);
            let spatial = one.spatial_errors(&poses).unwrap();
            assert_eq!(spatial.len(), one.stereo_control.len());
            let mut sse = [0.; 4];
            for row in &spatial {
                for (s, e) in sse.iter_mut().zip(row) {
                    *s += e * e;
                }
            }
            eprintln!("SPATIAL {} {} {sse:?}", one.index, spatial.len());
            if let Some(out) = profile_csv.as_mut() {
                use std::io::Write;
                let (_, _, [l, r]) = source.read_pose(one.index).unwrap();
                assert_eq!((l.width, l.height), (r.width, r.height));
                let (w, h) = (usize::from(l.width), usize::from(l.height));
                let left = scan_driver::rle::decode_raptor_ir1_10bit(&l.payload, w, h).unwrap();
                let right = scan_driver::rle::decode_mjpg_gray(&r.payload, w, h).unwrap();
                let raw = |[u, v]: [f64; 2]| [if map.flip_x { (w - 1) as f64 - u } else { u }, v];
                let joint = one.joint_column_probe();
                for (i, (obs, e)) in poses[one.index].laser_obs.iter().zip(&spatial).enumerate() {
                    if let Some(log) = windows.as_mut() {
                        let rle = raw(obs.ir2_cal_uv);
                        let jpeg = raw(obs.ir1_cal_uv);
                        let a = profiles::window(&left, w, rle);
                        let b = profiles::window(&right, w, jpeg);
                        for (name, [x, y]) in [("rle", rle), ("jpeg", jpeg)] {
                            write!(
                                log,
                                "{},{i},{},{name},{x},{y}",
                                one.index + 1,
                                obs.plane_index
                            )
                            .unwrap();
                            for k in 0..49 {
                                let dn = if name == "rle" {
                                    a.map(|p| f64::from(p[k]))
                                } else {
                                    b.map(|p| f64::from(p[k]))
                                };
                                write!(log, ",{}", dn.unwrap_or(f64::NAN)).unwrap();
                            }
                            writeln!(log).unwrap();
                        }
                    }
                    let a = profiles::profile(&left, w, raw(obs.ir2_cal_uv), 1023);
                    let b = profiles::profile(&right, w, raw(obs.ir1_cal_uv), 255);
                    write!(out, "{},{},{i},{}", one.index + 1, obs.plane_index, e[0]).unwrap();
                    for value in [a, b].into_iter().flat_map(|p| p.unwrap_or([f64::NAN; 4])) {
                        write!(out, ",{value}").unwrap();
                    }
                    let response = one
                        .stereo_column_response(obs)
                        .unwrap_or([[f64::NAN; 2]; 2]);
                    for value in response.into_iter().flatten() {
                        write!(out, ",{value}").unwrap();
                    }
                    let fit = one.joint_mm[i];
                    write!(
                        out,
                        ",{},{}",
                        one.primary_mm[i].unwrap_or(f64::NAN),
                        fit.unwrap_or(f64::NAN)
                    )
                    .unwrap();
                    for step in [1e-4, 5e-5] {
                        let j = fit
                            .and_then(|_| joint(obs, step))
                            .unwrap_or([[f64::NAN; 2]; 2]);
                        for value in j.into_iter().flatten() {
                            write!(out, ",{value}").unwrap();
                        }
                    }
                    writeln!(
                        out,
                        ",{},{}",
                        one.secondary_bias_px.unwrap_or(f64::NAN),
                        one.offset_joint_mm[i].unwrap_or(f64::NAN)
                    )
                    .unwrap();
                }
                out.flush().unwrap();
                if let Some(log) = windows.as_mut() {
                    log.flush().unwrap();
                }
            }
            assert_eq!(one.dot_check_mm.len(), poses[one.index].dots.len());
            assert_eq!(one.dot_height_mm.len(), one.stereo_control.len());
            let heights: Vec<_> = one
                .stereo_control
                .iter()
                .zip(&one.dot_height_mm)
                .map(|(&hit, &height)| Some([hit?[0], height?]))
                .collect();
            for (name, data) in [("laser", &heights), ("dot", &one.dot_check_mm)] {
                let mut sums = [0.; 5];
                let mut n = 0;
                for &[z, h] in data.iter().flatten() {
                    n += 1;
                    for (s, v) in sums
                        .iter_mut()
                        .zip([z, z - h, z * z, (z - h).powi(2), h * h])
                    {
                        *s += v;
                    }
                }
                eprintln!("LOCAL {name} {} {} {n} {sums:?}", one.index, data.len());
            }
            assert_eq!(one.stereo_control.len(), poses[one.index].laser_obs.len());
            let mut counts = [0usize; 4]; // no crossing, ambiguous, missing baseline, paired
            let mut moments = [0.0; 6];
            for (i, obs) in poses[one.index].laser_obs.iter().enumerate() {
                let mut hits = neighbours[one.index][i]
                    .iter()
                    .filter_map(|&uv| one.epipolar_control(obs, uv));
                let Some([z, gap]) = hits.next() else {
                    counts[0] += 1;
                    continue;
                };
                if hits.next().is_some() {
                    counts[1] += 1;
                    continue;
                }
                let Some([old, _]) = one.stereo_control[i] else {
                    counts[2] += 1;
                    continue;
                };
                counts[3] += 1;
                for (sum, v) in
                    moments
                        .iter_mut()
                        .zip([old, z, old * old, z * z, (old - z).powi(2), gap * gap])
                {
                    *sum += v;
                }
            }
            assert_eq!(counts.iter().sum::<usize>(), one.stereo_control.len());
            eprintln!("EPI {} {counts:?} {moments:?}", one.index);
            let original = &before[one.index];
            assert_eq!(original.index, one.index);
            assert_eq!(original.stereo_control.len(), one.stereo_control.len());
            for (group, fold) in [("gray8", original), ("all", one), ("close", one)] {
                let mut n = 0usize;
                let mut sum = [0.0; 3];
                for &[z, gap] in fold.stereo_control.iter().flatten() {
                    if group != "close" || gap < 0.02 {
                        n += 1;
                        sum[0] += z;
                        sum[1] += z * z;
                        sum[2] += gap * gap;
                    }
                }
                eprintln!(
                    "CONTROL {group} {} {} {n} {sum:?}",
                    one.index,
                    one.stereo_control.len()
                );
            }
            for [a, b] in two.training_rays {
                train[0] += a;
                train[1] += b;
            }
            for (i, obs) in poses[one.index].laser_obs.iter().enumerate() {
                let values = [
                    one.depth_errors[i][1],
                    two.depth_errors[i][1],
                    one.secondary_mm[i],
                    two.secondary_mm[i],
                ];
                let mask = values
                    .iter()
                    .enumerate()
                    .fold(0, |m, (j, v)| m | (usize::from(v.is_some()) << j));
                availability[mask] += 1;
                if mask == 15 {
                    let a = one.primary_mm[i].unwrap();
                    let b = two.primary_mm[i].unwrap();
                    let view = one.view[i].unwrap();
                    let [du, dv] = view.secondary_delta_px;
                    let [u, v] = obs.ir2_cal_uv;
                    let bin =
                        |x: f64, lo: f64, hi: f64| usize::from(x >= lo) + usize::from(x >= hi);
                    let sec = one.secondary_mm[i].unwrap();
                    let joint = one.joint_mm[i].unwrap_or(a);
                    for key in [
                        ("pose", one.index + 1),
                        ("z", bin(view.z_mm, 250., 325.)),
                        ("tilt", bin(view.tilt_deg, 10., 20.)),
                        ("u", bin(u, 640., 1280.)),
                        ("v", bin(v, 400., 800.)),
                        ("row", bin(dv.abs(), 0.1, 0.5)),
                        ("signed", bin(dv, -0.1, 0.1)),
                    ] {
                        let (n, sum) = views.entry(key).or_insert((0usize, [0f64; 10]));
                        *n += 1;
                        for (s, x) in sum.iter_mut().zip([
                            view.z_mm,
                            view.tilt_deg,
                            du,
                            dv,
                            a,
                            sec,
                            joint,
                            a * a,
                            sec * sec,
                            joint * joint,
                        ]) {
                            *s += x;
                        }
                    }
                    let fit = usize::from(one.joint_mm[i].is_some())
                        + 2 * usize::from(two.joint_mm[i].is_some());
                    fits[fit] += 1;
                    let errors = [
                        a,
                        b,
                        one.secondary_mm[i].unwrap(),
                        two.secondary_mm[i].unwrap(),
                        one.joint_mm[i].unwrap_or(a),
                        two.joint_mm[i].unwrap_or(b),
                    ];
                    for group in normals.iter_mut().take(1 + usize::from(fit == 3)) {
                        for k in [usize::from(obs.plane_index), 7] {
                            let (sum, sq, n) = &mut group[k];
                            *n += 1;
                            for j in 0..6 {
                                sum[j] += errors[j];
                                sq[j] += errors[j] * errors[j];
                            }
                        }
                    }
                    for k in [usize::from(obs.plane_index), 7] {
                        paired[k] += 1;
                        for (s, x) in both[k].iter_mut().zip(values) {
                            *s += x.unwrap().powi(2);
                        }
                    }
                }
            }
        }
        assert_eq!(paired[7], availability[15]);
        for name in ["pose", "z", "tilt", "u", "v", "row", "signed"] {
            assert_eq!(
                views
                    .iter()
                    .filter(|((k, _), _)| *k == name)
                    .map(|(_, x)| x.0)
                    .sum::<usize>(),
                paired[7]
            );
        }
        for ((key, i), (n, sum)) in views {
            let mut stats = sum.map(|s| s / n as f64);
            for v in &mut stats[7..] {
                *v = v.sqrt();
            }
            eprintln!("VIEW {key} {i} {n} {stats:?}");
        }
        assert_eq!(normals[0][7].2, paired[7]);
        assert_eq!(normals[1][7].2, fits[3]);
        assert!(fits[3] > 0);
        eprintln!("FITS {fits:?}");
        for (g, group) in normals.iter().enumerate() {
            for (k, &(sum, sq, n)) in group.iter().enumerate() {
                if n > 0 {
                    let bias = sum.map(|s| s / n as f64);
                    let rms = sq.map(|s| (s / n as f64).sqrt());
                    eprintln!("NORMAL {g} {k} n={n} bias={bias:?} rms={rms:?}");
                } else {
                    eprintln!("NORMAL {g} {k} n=0");
                }
            }
        }
        eprintln!("TRAIN {train:?} availability={availability:?}");
        for (k, c) in paired.into_iter().enumerate() {
            let rms = (c > 0).then(|| both[k].map(|s| (s / c as f64).sqrt()));
            eprintln!("DUAL {k} n={c} {rms:?}");
        }
        let mut mask = [0usize; 4];
        let mut sums = [[0f64; 2]; 8];
        let mut n = [0usize; 8];
        let mut primary_changes = 0usize;
        for (old, new) in before.iter().zip(single) {
            assert_eq!(old.index, new.index);
            for (i, obs) in poses[old.index].laser_obs.iter().enumerate() {
                primary_changes += usize::from(old.depth_errors[i][1] != new.depth_errors[i][1]);
                let a = old.secondary_mm[i];
                let b = new.secondary_mm[i];
                mask[usize::from(a.is_some()) + 2 * usize::from(b.is_some())] += 1;
                if let (Some(a), Some(b)) = (a, b) {
                    for k in [usize::from(obs.plane_index), 7] {
                        sums[k][0] += a * a;
                        sums[k][1] += b * b;
                        n[k] += 1;
                    }
                }
            }
        }
        assert_eq!(
            mask.iter().sum::<usize>(),
            poses.iter().map(|p| p.laser_obs.len()).sum::<usize>()
        );
        assert_eq!(n[7], mask[3]);
        eprintln!("STRIPE {shifted} primary_changes={primary_changes} mask={mask:?}");
        for (k, c) in n.into_iter().enumerate() {
            let rms = (c > 0).then(|| sums[k].map(|s| (s / c as f64).sqrt()));
            eprintln!("RAY {k} n={c} {rms:?}");
        }
    }
    let mut baseline = Vec::new();
    let mut common = [[0f64; 3]; 8];
    let mut counts = [0usize; 8];
    let mut masks = [0usize; 8];
    for refine_stereo_extrinsics in [false, true] {
        let cfg = CalibrationSolveConfig {
            refine_stereo_extrinsics,
            ..Default::default()
        };
        let folds =
            scan_cal::calibrate_solve::validate_cbr1_lengths(&set.factory, &board, &poses, &cfg)
                .unwrap();
        assert_eq!(folds.len(), 9);
        for f in folds {
            if !refine_stereo_extrinsics {
                baseline.push(f.depth_errors.clone());
            } else {
                let prev = &baseline[f.index];
                eprintln!("DOTS pose={} {:?}", f.index + 1, f.endpoint_rms([33, 35]));
                let mut line = [0f64; 3];
                let mut n = 0usize;
                assert_eq!(prev.len(), f.depth_errors.len());
                for (i, &[factory, stereo]) in f.depth_errors.iter().enumerate() {
                    assert_eq!(factory, prev[i][0]);
                    let laser = prev[i][1];
                    masks[usize::from(factory.is_some())
                        + 2 * usize::from(laser.is_some())
                        + 4 * usize::from(stereo.is_some())] += 1;
                    if let [Some(a), Some(b), Some(c)] = [factory, laser, stereo] {
                        let plane = usize::from(poses[f.index].laser_obs[i].plane_index);
                        assert!(plane < 7);
                        if plane == 5 {
                            n += 1;
                            for (s, v) in line.iter_mut().zip([a, b, c]) {
                                *s += v * v;
                            }
                        }
                        for k in [plane, 7] {
                            counts[k] += 1;
                            for (s, v) in common[k].iter_mut().zip([a, b, c]) {
                                *s += v * v;
                            }
                        }
                    }
                }
                eprintln!(
                    "SIX pose={} n={n} rms={:?}",
                    f.index + 1,
                    (n > 0).then(|| line.map(|s| (s / n as f64).sqrt()))
                );
                for j in 0..2 {
                    let worst = f
                        .pairs
                        .iter()
                        .max_by(|a, b| a.error_mm[j].abs().total_cmp(&b.error_mm[j].abs()))
                        .unwrap();
                    eprintln!(
                        "WORST pose={} model={j} dots={:?} nominal={} errors={:?}",
                        f.index + 1,
                        worst.dots,
                        worst.nominal_mm,
                        worst.error_mm
                    );
                }
            }
            let max = [0, 1].map(|i| {
                f.pairs
                    .iter()
                    .map(|p| p.error_mm[i].abs())
                    .fold(0., f64::max)
            });
            eprintln!(
                "LENGTH refine={refine_stereo_extrinsics} pose={} pairs={} rms={:?} max={max:?} laser={:?} counts={:?} updated={:?}",
                f.index + 1,
                f.pairs.len(),
                f.rms_mm,
                f.laser_depth_mm,
                f.laser_counts,
                f.laser_planes_updated
            );
        }
    }
    assert_eq!(
        masks.iter().sum::<usize>(),
        poses.iter().map(|p| p.laser_obs.len()).sum::<usize>()
    );
    assert_eq!(masks[7], counts[7]);
    eprintln!("MASKS {masks:?}");
    for (i, n) in counts.into_iter().enumerate() {
        let rms = (n > 0).then(|| common[i].map(|s| (s / n as f64).sqrt()));
        eprintln!("PAIRED {i} n={n} rms={rms:?}");
    }
}
