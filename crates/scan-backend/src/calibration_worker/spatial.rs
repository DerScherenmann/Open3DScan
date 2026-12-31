//! Advisory coverage only. No observation is removed or reweighted.
use super::*;

#[derive(Clone, Debug, Default)]
pub struct SheetSupport {
    pub position: usize, // one-based guided depth slot
    pub extra: usize,    // zero for the base; otherwise one-based append order
    pub line: usize,     // zero-based plane index
    pub inside: usize,
    pub outside: usize,
    pub unknown: usize,
    /// Extrema of outside observations in unrotated calibration IR1 rows.
    pub rows: Option<[usize; 2]>,
}

impl SheetSupport {
    /// Heuristic only: try the corresponding vertical tilt, not a predicted gain.
    pub fn direction(&self) -> Option<usize> {
        let [lo, hi] = self.rows?;
        (supplemental_target(self.position, 8).is_ok() && self.outside > 0).then_some(if lo + hi < 1200 {
            8
        } else {
            9
        })
    }
}

pub(super) fn summarize(
    position: usize,
    extra: usize,
    samples: impl IntoIterator<Item = (u8, f64, Option<bool>)>,
) -> Vec<SheetSupport> {
    let mut sheets: [SheetSupport; 7] = std::array::from_fn(|line| SheetSupport {
        position,
        extra,
        line,
        ..Default::default()
    });
    for (line, row, hit) in samples {
        let Some(s) = sheets.get_mut(usize::from(line)) else {
            continue;
        };
        match hit {
            None => s.unknown += 1,
            Some(true) => s.inside += 1,
            Some(false) => {
                s.outside += 1;
                if (0.0..1200.0).contains(&row) {
                    let y = row.floor() as usize;
                    let [lo, hi] = s.rows.get_or_insert([y, y]);
                    *lo = (*lo).min(y);
                    *hi = (*hi).max(y);
                }
            }
        }
    }
    sheets.into()
}

pub(super) fn rank(sheets: &mut [SheetSupport]) {
    let fraction = |s: &SheetSupport| s.outside as f64 / (s.inside + s.outside).max(1) as f64;
    sheets.sort_by(|a, b| {
        fraction(b)
            .total_cmp(&fraction(a))
            .then(b.outside.cmp(&a.outside))
    });
}

pub(super) fn evaluate(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    positions: impl Iterator<Item = usize>,
    base_count: usize,
) -> Vec<SheetSupport> {
    use scan_cal::calibrate_solve::coverage;
    let positions: Vec<_> = positions.collect();
    let support = if base_count > GUIDED_POSES.len() {
        coverage::grouped_spatial_support(factory, poses, board, &positions)
    } else {
        coverage::spatial_support(factory, poses, board)
    }.ok();
    let mut result: Vec<SheetSupport> = Vec::new();
    for (i, (pose, position)) in poses.iter().zip(positions).enumerate() {
        let hits = support
            .as_ref()
            .and_then(|v| v.get(i))
            .filter(|v| v.len() == pose.laser_obs.len());
        let samples = pose
            .laser_obs
            .iter()
            .enumerate()
            .map(|(j, o)| (o.plane_index, o.ir1_cal_uv[1], hits.and_then(|v| v[j])));
        let extra = (i + 1).saturating_sub(base_count);
        for sheet in summarize(position, extra, samples) {
            if let Some(total) = result.iter_mut().find(|t| t.position == position
                && t.extra == extra && t.line == sheet.line) {
                total.inside += sheet.inside;
                total.outside += sheet.outside;
                total.unknown += sheet.unknown;
                if let Some([lo, hi]) = sheet.rows {
                    let rows = total.rows.get_or_insert([lo, hi]);
                    rows[0] = rows[0].min(lo);
                    rows[1] = rows[1].max(hi);
                }
            } else {
                result.push(sheet);
            }
        }
    }
    rank(&mut result);
    result
}

#[test]
fn lateral_gap_offers_a_vertical_view_at_same_depth() {
    for pos in [6, 7] {
        let sheets = summarize(pos, 0, [(5, 50., Some(false)), (5, 186., Some(false))]);
        assert_eq!(sheets[5].direction(), Some(8));
        let spec = supplemental_target(pos, 8).unwrap();
        assert_eq!(spec.index, pos - 1);
        assert_eq!(spec.dist_min_mm, GUIDED_POSES[pos - 1].dist_min_mm);
        assert_eq!(spec.target_tilt_axis, GUIDED_POSES[7].target_tilt_axis);
        assert!(supplemental_target(pos, pos).is_err());
    }
}

#[test]
fn spatial_review_ranks_partial_gaps_and_keeps_unknowns() {
    let mut sheets = summarize(
        5,
        0,
        [
            (3, 110., Some(true)),
            (3, 840., Some(false)),
            (3, 900., None),
            (6, 90., None),
        ],
    );
    sheets.extend(summarize(
        1,
        1,
        [
            (1, 200., Some(false)),
            (1, 240., Some(true)),
            (1, 250., Some(true)),
        ],
    ));
    rank(&mut sheets);
    let first = &sheets[0];
    assert_eq!(
        (
            first.position,
            first.line,
            first.inside,
            first.outside,
            first.unknown
        ),
        (5, 3, 1, 1, 1)
    );
    assert_eq!(first.rows, Some([840, 840]));
    assert_eq!(first.direction(), Some(9));
    assert_eq!(sheets[1].extra, 1);
    assert_eq!(sheets[1].direction(), Some(8));
    assert!(
        sheets
            .iter()
            .filter(|s| s.outside == 0)
            .all(|s| s.direction().is_none())
    );
    assert_eq!(sheets.len(), 14);
}
