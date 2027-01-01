use super::*;
use scan_cal::calibrate_solve::{LengthFold, validate_cbr1_grouped_lengths};
use std::path::{Path, PathBuf};

pub(super) fn append_unique(
    poses: &mut Vec<CalibrationPoseCapture>,
    p: CalibrationPoseCapture,
) -> bool {
    if poses
        .iter()
        .any(|q| q.dots == p.dots && q.laser_obs == p.laser_obs)
    {
        return false;
    }
    poses.push(p);
    true
}

/// Experimental offline evaluation only. Never installs a calibration.
/// Append selected views from complete sets or marked single captures. Input and
/// output positions are one-based; fold indices follow base then request order.
pub fn review_cbr1_views(
    base: &Path,
    extras: &[(usize, PathBuf)],
) -> Result<Vec<(usize, LengthFold)>, String> {
    Ok(review_cbr1_coverage(base, extras)?
        .into_iter()
        .map(|(slot, fold, _)| (slot, fold))
        .collect())
}

/// Same grouped evaluation, with factory Z counts [valid, spanned by any
/// other view, spanned by a different guided position] on the same sheet.
pub fn review_cbr1_coverage(
    base: &Path,
    extras: &[(usize, PathBuf)],
) -> Result<Vec<(usize, LengthFold, [usize; 3])>, String> {
    use scan_cal::calibrate_solve::coverage::{depth_support, grouped_depth_support};
    let n = GUIDED_POSES.len();
    if extras.iter().any(|(slot, _)| !(1..=n).contains(slot)) {
        return Err(format!("Position außerhalb 1–{n}"));
    }
    let open = |p: &Path| archive::Archive::open_complete(p).map_err(|e| e.to_string());
    let source = open(base)?;
    let meta = source.read_pose(0).map_err(|e| e.to_string())?.0;
    let s = &meta["session"];
    let text = |key: &str| {
        s[key]
            .as_str()
            .filter(|v| !v.is_empty())
            .map(str::to_owned)
            .ok_or_else(|| format!("Fehlende Kennung: {key}"))
    };
    let board = CalibrationBoard {
        points_mm: serde_json::from_value(s["points_mm"].clone()).map_err(|e| e.to_string())?,
        reference_values: serde_json::from_value(s["reference_values"].clone())
            .map_err(|e| e.to_string())?,
        serial: text("board")?,
    };
    let id = scan_api::ScannerId(text("scanner")?);
    let set = load(&source, &board, &id, None)?;
    let (poses, groups, _) = collect_views(&set, &board, &id, extras)?;
    let cfg = CalibrationSolveConfig {
        refine_stereo_extrinsics: true,
        ..Default::default()
    };
    let folds = validate_cbr1_grouped_lengths(&set.factory, &board, &poses, &cfg, &groups)?;
    let any = depth_support(&set.factory, &poses)?;
    let other = grouped_depth_support(&set.factory, &poses, &groups)?;
    Ok(folds
        .into_iter()
        .map(|f| {
            let i = f.index;
            let counts = [
                any[i].iter().flatten().count(),
                any[i]
                    .iter()
                    .flatten()
                    .filter(|h| h.inside_other_ranges > 0)
                    .count(),
                other[i]
                    .iter()
                    .flatten()
                    .filter(|h| h.inside_other_ranges > 0)
                    .count(),
            ];
            (groups[i], f, counts)
        })
        .collect())
}

fn collect_views(
    set: &Set,
    board: &CalibrationBoard,
    id: &scan_api::ScannerId,
    extras: &[(usize, PathBuf)],
) -> Result<(Vec<CalibrationPoseCapture>, Vec<usize>, bool), String> {
    let mut legacy_extra = false;
    if extras
        .iter()
        .any(|(slot, _)| !(1..=GUIDED_POSES.len()).contains(slot))
    {
        return Err("Ungültige Zusatzposition".into());
    }
    let mut poses = Vec::new();
    let mut groups = Vec::new();
    let mut add = |slot: usize, p: Option<CalibrationPoseCapture>| {
        if !append_unique(
            &mut poses,
            p.ok_or_else(|| format!("Position {slot} fehlt"))?,
        ) {
            return Err(format!(
                "Position {slot}: identische Messung bereits vorhanden"
            ));
        }
        groups.push(slot);
        Ok(())
    };
    for (i, p) in set.poses.iter().cloned().enumerate() {
        add(i + 1, p)?;
    }
    for (i, members) in set.repeats.iter().enumerate() {
        for p in members {
            add(i + 1, Some(p.clone()))?;
        }
    }
    for (slot, path) in extras {
        let mut other = if path
            .join("extra.json")
            .try_exists()
            .map_err(|e| e.to_string())?
        {
            let single =
                archive::Archive::open_extra(path, *slot - 1).map_err(|e| e.to_string())?;
            load_selected(&single, board, id, Some(&set.factory), Some(*slot - 1))?
        } else {
            load(
                &archive::Archive::open_complete(path).map_err(|e| e.to_string())?,
                board,
                id,
                Some(&set.factory),
            )?
        };
        legacy_extra |= other.legacy_positions.contains(&slot.to_string());
        add(*slot, other.poses[*slot - 1].take())?;
    }
    Ok((poses, groups, legacy_extra))
}

/// Independent fits from the same absolute factory baseline; never stack corrections.
pub(in crate::calibration_worker) fn augmented_review(
    set: &Set,
    board: &CalibrationBoard,
    id: &scan_api::ScannerId,
    extras: &[(usize, PathBuf)],
    snap: &mut CalibrationWizardSnapshot,
) -> Result<CalibrationSolveReport, String> {
    let (poses, groups, legacy_extra) = collect_views(set, board, id, extras)?;
    let cfg = CalibrationSolveConfig {
        refine_stereo_extrinsics: false,
        ..Default::default()
    };
    let n = set.base_count();
    let originals = &poses[..n];
    let base = if n > GUIDED_POSES.len() {
        scan_cal::calibrate_solve::solve_cbr1_augmented(&set.factory, board, originals, &cfg, &groups[..n])?
    } else {
        solve_cbr1_calibration(&set.factory, board, originals, &cfg)?
    };
    let mut report = scan_cal::calibrate_solve::solve_cbr1_augmented(
        &set.factory, board, &poses, &cfg, &groups,
    )?;
    if legacy_extra {
        report.warnings.push("Zusatzaufnahme aus Altarchiv ohne 1056-Zeitbezug.".into());
    }
    snap.original_holdout = base.holdout_calibrated_metrics;
    snap.spatial = spatial::evaluate(
        &set.factory,
        board,
        &poses,
        groups.iter().copied(),
        n,
    );
    set.populate_review(board, snap, &poses, &groups, report)
}
