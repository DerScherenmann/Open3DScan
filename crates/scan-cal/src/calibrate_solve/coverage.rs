//! CBR1 acquisition diagnostics. No fitting, point selection or activation.
use super::{
    CalibrationBoard, CalibrationPoseCapture, ScannerCalibration, validation::stereo_midpoint,
};

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct DepthSupport {
    pub z_mm: f64,
    /// Number of other poses spanning this Z on the same sheet (may have holes).
    pub inside_other_ranges: usize,
    /// Zero-based other pose and absolute Z difference to an actual observation.
    /// Not a correspondence or a measurement uncertainty.
    pub nearest: Option<(usize, f64)>,
}

/// One result per original observation; None means no valid positive stereo Z.
/// Use one fixed calibration for the full series, never different holdout fits.
pub fn depth_support(
    factory: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
) -> Result<Vec<Vec<Option<DepthSupport>>>, String> {
    compare(&depths(factory, poses))
}

/// Leave one entire pose out, using fixed factory geometry and the solver's
/// gated IR1 board hits (not stereo depths or fitted laser intersections).
/// In original observation order: inside/on the same-sheet Y/Z hull, outside,
/// or None for a rejected hit or training points without a 2D hull.
pub fn spatial_support(
    factory: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
    board: &CalibrationBoard,
) -> Result<Vec<Vec<Option<bool>>>, String> {
    let positions: Vec<_> = (0..poses.len()).collect();
    grouped_spatial_support(factory, poses, board, &positions)
}

/// Like [`spatial_support`], but exclude all frames of the position being
/// evaluated. Position IDs need not be contiguous or sorted.
pub fn grouped_spatial_support(
    factory: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
    board: &CalibrationBoard,
    positions: &[usize],
) -> Result<Vec<Vec<Option<bool>>>, String> {
    if positions.len() != poses.len() {
        return Err("Need one position per view".into());
    }
    let groups = positions.iter().copied().collect::<std::collections::BTreeSet<_>>();
    let mut result: Vec<_> = poses
        .iter()
        .map(|p| vec![None; p.laser_obs.len()])
        .collect();
    let mut sheets = [const { Vec::new() }; 7];
    for (i, pose) in poses.iter().enumerate() {
        super::evaluate_with_depth(
            factory,
            board,
            std::slice::from_ref(pose),
            |j, _, _, plane, _, glass| {
                if glass.iter().all(|v| v.is_finite())
                    && !crate::cbr1::unique_glass_sheet(glass, &factory.laser_planes)
                        .is_some_and(|(expected, _)| expected.index != plane.index)
                {
                    sheets[plane.index as usize].push((i, j, [glass[1], glass[2]]));
                }
            },
        );
    }
    for sheet in sheets {
        for &group in &groups {
            let hull = Hull::new(
                sheet
                    .iter()
                    .filter_map(|&(k, _, p)| (positions[k] != group).then_some(p))
                    .collect(),
            );
            for &(k, j, p) in &sheet {
                if positions[k] == group {
                    result[k][j] = hull.contains(p);
                }
            }
        }
    }
    Ok(result)
}

type Yz = [f64; 2];
struct Hull(Vec<Yz>);

fn turn(a: Yz, b: Yz, p: Yz) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}

impl Hull {
    fn new(mut points: Vec<Yz>) -> Self {
        points.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        points.dedup();
        // Andrew's monotone chain, counterclockwise without repeated endpoints.
        let mut vertices = Vec::new();
        for _ in 0..2 {
            let start = vertices.len();
            for &p in &points {
                while vertices.len() >= start + 2 {
                    let n = vertices.len();
                    if turn(vertices[n - 2], vertices[n - 1], p) > 0. {
                        break;
                    }
                    vertices.pop();
                }
                vertices.push(p);
            }
            vertices.pop();
            points.reverse();
        }
        Self(vertices)
    }

    fn contains(&self, p: Yz) -> Option<bool> {
        let v = &self.0;
        if v.len() < 3 {
            return None;
        }
        Some(
            v.iter()
                .enumerate()
                .all(|(i, &a)| turn(a, v[(i + 1) % v.len()], p) >= 0.),
        )
    }
}

type Row = Vec<(u8, Option<f64>)>;
fn depths(factory: &ScannerCalibration, poses: &[CalibrationPoseCapture]) -> Vec<Row> {
    poses
        .iter()
        .map(|p| {
            p.laser_obs
                .iter()
                .map(|o| {
                    let z = stereo_midpoint(factory, o, 0.)
                        .map(|(m, _)| m[2])
                        .filter(|z| *z > 0.);
                    (o.plane_index, z)
                })
                .collect()
        })
        .collect()
}

#[derive(Debug)]
pub struct CandidateGain {
    /// Original zero-based index in the combined array.
    pub index: usize,
    /// Decrease of nearest-sample Z gap, equally weighted by pose-sheet group.
    pub mean_reduction_mm: f64,
    pub improved_samples: usize,
    pub comparable_samples: usize,
}

struct View {
    normal: [f64; 3],
    dots: Vec<[[f64; 2]; 2]>,
}

#[derive(Debug)]
pub struct ViewDifference {
    /// Smallest unsigned angle between board planes, ignoring roll.
    pub nearest_plane_deg: f64,
    /// Directed mean from candidate dots to nearest existing dot per calibrated eye.
    /// Measures sampling novelty, not correspondence error or area coverage.
    pub mean_nearest_dot_px: [f64; 2],
}

impl View {
    fn from_pose(cal: &ScannerCalibration, p: &CalibrationPoseCapture) -> Option<Self> {
        let normal = super::initial_board_pose(p, cal)?.rotation.map(|r| r[2]);
        let dots: Vec<_> = p
            .dots
            .iter()
            .map(|d| [d.ir1_cal_uv, d.ir2_cal_uv])
            .collect();
        if dots.is_empty()
            || !dots
                .iter()
                .flatten()
                .flatten()
                .chain(&normal)
                .all(|x| x.is_finite())
        {
            return None;
        }
        Some(Self { normal, dots })
    }

    fn compare(&self, refs: &[&Self]) -> Option<ViewDifference> {
        let nearest_plane_deg = refs
            .iter()
            .map(|v| {
                let dot = self
                    .normal
                    .iter()
                    .zip(v.normal)
                    .map(|(x, y)| x * y)
                    .sum::<f64>();
                dot.abs().min(1.).acos().to_degrees()
            })
            .reduce(f64::min)?;
        let mean_nearest_dot_px = [0, 1].map(|eye| {
            self.dots
                .iter()
                .map(|d| {
                    refs.iter()
                        .flat_map(|v| &v.dots)
                        .map(|r| (d[eye][0] - r[eye][0]).hypot(d[eye][1] - r[eye][1]))
                        .fold(f64::INFINITY, f64::min)
                })
                .sum::<f64>()
                / self.dots.len() as f64
        });
        Some(ViewDifference {
            nearest_plane_deg,
            mean_nearest_dot_px,
        })
    }
}

/// Separate diagnostics along the greedy depth order. Never mix degrees, pixels and mm.
pub fn view_differences(
    cal: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
    baseline: usize,
    order: &[CandidateGain],
) -> Option<Vec<ViewDifference>> {
    let views = poses
        .iter()
        .map(|p| View::from_pose(cal, p))
        .collect::<Option<Vec<_>>>()?;
    let mut refs: Vec<_> = views.get(..baseline)?.iter().collect();
    order
        .iter()
        .map(|g| {
            let v = views.get(g.index)?;
            let diff = v.compare(&refs)?;
            refs.push(v);
            Some(diff)
        })
        .collect()
}

/// Offline advisory order only. Supply unique views, baseline first. The target
/// observations stay fixed. A zero gain does not imply a redundant orientation.
pub fn rank_extra_views(
    factory: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
    baseline: usize,
) -> Result<Vec<CandidateGain>, String> {
    rank(&depths(factory, poses), baseline)
}

fn rank(rows: &[Row], baseline: usize) -> Result<Vec<CandidateGain>, String> {
    if !(2..=rows.len()).contains(&baseline) {
        return Err("invalid baseline size".into());
    }
    let support = compare(&rows[..baseline])?;
    let mut groups = Vec::new();
    for (row, hits) in rows.iter().zip(support) {
        for sheet in 0..7 {
            let group: Vec<_> = row
                .iter()
                .zip(&hits)
                .filter(|((line, _), _)| *line == sheet)
                .filter_map(|(_, h)| {
                    let hit = (*h)?;
                    Some((hit.z_mm, hit.nearest?.1))
                })
                .collect();
            if !group.is_empty() {
                groups.push((sheet as usize, group));
            }
        }
    }
    if groups.is_empty() {
        return Err("no comparable baseline samples".into());
    }
    let mut pool = Vec::new();
    for (index, row) in rows.iter().enumerate().skip(baseline) {
        let mut sheets = [const { Vec::new() }; 7];
        for &(line, z) in row {
            sheets
                .get_mut(line as usize)
                .ok_or("invalid laser")?
                .extend(z);
        }
        for v in &mut sheets {
            v.sort_unstable_by(f64::total_cmp);
        }
        let gaps: Vec<Vec<_>> = groups
            .iter()
            .map(|(line, group)| {
                let v = &sheets[*line];
                group
                    .iter()
                    .map(|&(z, old)| {
                        let p = v.partition_point(|&x| x < z);
                        v[p.saturating_sub(1)..(p + 1).min(v.len())]
                            .iter()
                            .map(|x| (x - z).abs())
                            .fold(old, f64::min)
                    })
                    .collect()
            })
            .collect();
        pool.push((index, gaps));
    }
    let mut result = Vec::new();
    while !pool.is_empty() {
        let (pos, gain) = pool
            .iter()
            .enumerate()
            .map(|(pos, (index, gaps))| {
                let mut gain = CandidateGain {
                    index: *index,
                    mean_reduction_mm: 0.,
                    improved_samples: 0,
                    comparable_samples: 0,
                };
                for ((_, group), new) in groups.iter().zip(gaps) {
                    let mut sum = 0.;
                    for (&(_, old), &d) in group.iter().zip(new) {
                        gain.comparable_samples += 1;
                        if d < old {
                            gain.improved_samples += 1;
                            sum += old - d;
                        }
                    }
                    gain.mean_reduction_mm += sum / group.len() as f64;
                }
                gain.mean_reduction_mm /= groups.len() as f64;
                (pos, gain)
            })
            .max_by(|(_, a), (_, b)| {
                a.mean_reduction_mm
                    .total_cmp(&b.mean_reduction_mm)
                    .then(b.index.cmp(&a.index))
            })
            .unwrap();
        let (_, gaps) = pool.swap_remove(pos);
        for ((_, group), new) in groups.iter_mut().zip(gaps) {
            for ((_, old), d) in group.iter_mut().zip(new) {
                *old = old.min(d);
            }
        }
        result.push(gain);
    }
    Ok(result)
}

fn compare(rows: &[Vec<(u8, Option<f64>)>]) -> Result<Vec<Vec<Option<DepthSupport>>>, String> {
    compare_positions(rows, &(0..rows.len()).collect::<Vec<_>>())
}

/// Exclude every repeat of the evaluated guided position. Each other view
/// keeps its own interval; do not span gaps between separate captures.
pub fn grouped_depth_support(
    factory: &ScannerCalibration,
    poses: &[CalibrationPoseCapture],
    positions: &[usize],
) -> Result<Vec<Vec<Option<DepthSupport>>>, String> {
    compare_positions(&depths(factory, poses), positions)
}

fn compare_positions(
    rows: &[Row],
    positions: &[usize],
) -> Result<Vec<Vec<Option<DepthSupport>>>, String> {
    if positions.len() != rows.len() {
        return Err("Need one position per view".into());
    }
    let mut groups = vec![[const { Vec::new() }; 7]; rows.len()];
    for (i, pose) in rows.iter().enumerate() {
        for &(line, z) in pose {
            let dest = groups[i]
                .get_mut(line as usize)
                .ok_or_else(|| format!("pose {i}: invalid laser {line}"))?;
            if let Some(depth) = z {
                dest.push(depth);
            }
        }
        for group in &mut groups[i] {
            group.sort_unstable_by(f64::total_cmp);
        }
    }
    let support = |i, line: u8, z: f64| {
        let mut hit = DepthSupport {
            z_mm: z,
            inside_other_ranges: 0,
            nearest: None,
        };
        for (j, pose) in groups.iter().enumerate() {
            let values = &pose[line as usize];
            if positions[i] == positions[j] || values.is_empty() {
                continue;
            }
            if z >= values[0] && z <= values[values.len() - 1] {
                hit.inside_other_ranges += 1;
            }
            let pos = values.partition_point(|&v| v < z);
            for &v in &values[pos.saturating_sub(1)..(pos + 1).min(values.len())] {
                let gap = (v - z).abs();
                if hit.nearest.is_none_or(|(_, d)| gap < d) {
                    hit.nearest = Some((j, gap));
                }
            }
        }
        hit
    };
    Ok(rows
        .iter()
        .enumerate()
        .map(|(i, pose)| {
            pose.iter()
                .map(|&(line, z)| z.map(|v| support(i, line, v)))
                .collect()
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spatial_support_distinguishes_same_z_outside_sloped_edge() {
        let hull = Hull::new(vec![[0., 300.], [10., 300.], [0., 310.], [0., 300.]]);
        assert_eq!(hull.contains([4., 305.]), Some(true));
        assert_eq!(hull.contains([5., 305.]), Some(true));
        assert_eq!(hull.contains([10., 300.]), Some(true));
        assert_eq!(hull.contains([6., 305.]), Some(false));
    }

    #[test]
    fn spatial_support_requires_area() {
        for points in [
            vec![],
            vec![[1., 300.]; 4],
            vec![[1., 300.], [2., 301.], [3., 302.]],
        ] {
            assert_eq!(Hull::new(points).contains([1., 300.]), None);
        }
    }

    #[test]
    fn grouped_support_excludes_repeats_without_joining_disjoint_ranges() {
        let rows = [
            vec![(1, Some(300.)), (2, None)],
            vec![(1, Some(290.))],
            vec![(1, Some(300.))],
            vec![(1, Some(330.))],
        ];
        assert_eq!(
            compare(&rows).unwrap()[0][0].unwrap().inside_other_ranges,
            1
        );
        let hits = compare_positions(&rows, &[5, 6, 5, 6]).unwrap();
        let h = hits[0][0].unwrap();
        assert_eq!(h.inside_other_ranges, 0);
        assert_eq!(h.nearest, Some((1, 10.)));
        assert!(hits[0][1].is_none());
        assert!(compare_positions(&rows, &[5]).is_err());
    }

    #[test]
    fn view_separates_tilt_direction_from_field_displacement() {
        let (s, c) = 30_f64.to_radians().sin_cos();
        let a = View {
            normal: [s, 0., c],
            dots: vec![[[10., 10.], [20., 20.]]],
        };
        let b = View {
            normal: [-s, 0., c],
            dots: vec![[[13., 14.], [20., 20.]]],
        };
        let gain = b.compare(&[&a]).unwrap();
        assert!((gain.nearest_plane_deg - 60.).abs() < 1e-8);
        assert_eq!(gain.mean_nearest_dot_px, [5., 0.]);
        let repeated = b.compare(&[&a, &b]).unwrap();
        assert_eq!(repeated.mean_nearest_dot_px, [0., 0.]);
        assert!(repeated.nearest_plane_deg < 1e-6);
        assert!(a.compare(&[]).is_none());
    }

    #[test]
    fn candidate_gain_is_marginal_and_not_dominated_by_dense_lines() {
        let rows = vec![
            vec![(0, Some(300.)); 100],
            vec![(0, Some(310.)), (1, Some(200.))],
            vec![(1, Some(240.))],
            vec![(0, Some(305.))],
            vec![(1, Some(220.))],
            vec![(1, Some(221.))],
            vec![(2, Some(300.))],
        ];
        let gains = rank(&rows, 3).unwrap();
        assert_eq!(
            gains.iter().map(|g| g.index).collect::<Vec<_>>(),
            [4, 3, 5, 6]
        );
        assert_eq!(gains[0].mean_reduction_mm, 10.);
        assert_eq!(gains[1].mean_reduction_mm, 2.5);
        assert_eq!(gains[2].mean_reduction_mm, 0.25);
        assert_eq!(gains[3].mean_reduction_mm, 0.);
        assert!(rank(&rows, 1).is_err());
    }

    #[test]
    fn same_sheet_other_pose_and_real_samples_only() {
        let z = vec![
            vec![(0, Some(360.)), (0, Some(360.)), (1, Some(360.)), (0, None)],
            vec![(0, Some(350.)), (0, Some(370.)), (1, Some(375.))],
            vec![(0, Some(362.)), (2, Some(360.))],
        ];
        let c = compare(&z).unwrap();
        let a = c[0][0].unwrap();
        assert_eq!(a.inside_other_ranges, 1);
        assert_eq!(a.nearest, Some((2, 2.)));
        assert_eq!(c[0][2].unwrap().nearest, Some((1, 15.)));
        assert_eq!(c[0][3], None);
        assert_eq!(c[2][1].unwrap().nearest, None);
        assert_eq!(c[2][0].unwrap().inside_other_ranges, 1);
    }

    #[test]
    fn invalid_sheet_is_not_a_missing_depth() {
        assert!(compare(&[vec![(7, None)]]).is_err());
    }
}
