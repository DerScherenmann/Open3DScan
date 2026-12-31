//! Offline test of coordinate-dependent stereo bias. Never modify a profile.
use super::*;

type Sample = (usize, [[f64; 2]; 3], f64);

fn predict(rows: &[Sample], held: usize) -> Option<Vec<[f64; 4]>> {
    let mut gram = [[[0.; 6]; 6]; 3];
    let mut rhs = [[0.; 6]; 3];
    let mut sum = 0.;
    let mut count = 0usize;
    let basis = |[x, y]: [f64; 2]| [1., x, y, x * x, x * y, y * y];
    for &(pose, coords, z) in rows {
        if pose == held {
            continue;
        }
        sum += z;
        count += 1;
        for (k, xy) in coords.into_iter().enumerate() {
            let f = basis(xy);
            for (i, &fi) in f.iter().enumerate() {
                rhs[k][i] += fi * z;
                for (j, &fj) in f.iter().enumerate() {
                    gram[k][i][j] += fi * fj;
                }
            }
        }
    }
    let mut beta = [[0.; 6]; 3];
    for (k, b) in beta.iter_mut().enumerate() {
        *b = solve_linear_6(6, &gram[k], &rhs[k])?;
    }
    let mut errors = Vec::new();
    for &(pose, coords, z) in rows {
        if pose != held {
            continue;
        }
        let mut e = [z - sum / count as f64; 4];
        for (k, xy) in coords.into_iter().enumerate() {
            e[k + 1] = z - basis(xy)
                .iter()
                .zip(beta[k])
                .map(|(a, b)| a * b)
                .sum::<f64>();
        }
        if !e.iter().all(|v| v.is_finite()) {
            return None;
        }
        errors.push(e);
    }
    (!errors.is_empty()).then_some(errors)
}

impl LengthFold {
    /// Use the original pose set in its original order. Return signed normal
    /// prediction errors (mm) for [constant, board, IR1, IR2] per test sample.
    /// Use this fold's stereo geometry throughout: other folds saw the test dots.
    /// Missing geometry or singular fits invalidate the comparison, not one row.
    pub fn spatial_errors(&self, poses: &[CalibrationPoseCapture]) -> Option<Vec<[f64; 4]>> {
        let c = &self.trained;
        let mut rows = Vec::new();
        for (index, pose) in poses.iter().enumerate() {
            let xy: Vec<_> = pose.dots.iter().map(|d| d.board_mm).collect();
            let points = pose
                .dots
                .iter()
                .map(|d| measure(c, d))
                .collect::<Option<Vec<_>>>()?;
            let inv = align_planar_board_to_3d(&xy, &points)?.0.inverse();
            for obs in &pose.laser_obs {
                let [u, v] = obs.ir1_cal_uv;
                let a = undistort_pixel(u, v, &c.ir1_intrinsics, &c.ir1_distortion);
                let [u, v] = obs.ir2_cal_uv;
                let b = undistort_pixel(u, v, &c.ir2_intrinsics, &c.ir2_distortion);
                let (mid, _) = triangulate_stereo_rays(a, b, &c.ir1_to_ir2)?;
                let z = inv.transform_point(mid)[2];
                // Board predictors use only the first ray, not the measured depth.
                let n = inv.rotation[2];
                let t = -inv.translation[2] / (n[0] * a[0] + n[1] * a[1] + n[2] * a[2]);
                if !t.is_finite() || t <= 0. {
                    return None;
                }
                let [x, y, _] = inv.transform_point(a.map(|v| v * t));
                rows.push((
                    index,
                    [
                        [(x - 90.) / 90., (y - 75.) / 75.],
                        [a[0], a[1]],
                        [b[0], b[1]],
                    ],
                    z,
                ));
            }
        }
        predict(&rows, self.index)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn held_out_displacement_does_not_enter_spatial_fit() {
        let mut rows = Vec::new();
        for pose in 0..3 {
            for x in [-1., 0., 1.] {
                for y in [-1., 0., 1.] {
                    let z = 0.1 + 0.2 * x * y + 0.3 * x * x + if pose == 1 { 2. } else { 0. };
                    rows.push((pose, [[x, y]; 3], z));
                }
            }
        }
        let errors = predict(&rows, 1).unwrap();
        assert_eq!(errors.len(), 9);
        for [constant, a, b, c] in errors {
            assert!(constant > 1.5);
            for e in [a, b, c] {
                assert!((e - 2.).abs() < 1e-10);
            }
        }
        assert!(predict(&rows[..9], 0).is_none());
        assert!(predict(&[(0, [[0., 0.]; 3], 1.); 10], 1).is_none());
    }
}
