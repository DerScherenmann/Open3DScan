//! Real-time tracking: IMU orientation integrator, 3D marker/3-point Horn alignment,
//! and 6-DoF Gauss-Newton Point-to-Plane ICP.

use crate::math::{
    Pose3, add, cross, dot, exp_so3, norm, normalize, quat_mul, quat_normalize, quat_to_mat3,
    scale, solve_linear, sub,
};

/// Complementary-filter IMU orientation estimator (gyro integration + gravity tilt correction).
#[derive(Debug, Clone)]
pub struct ImuIntegrator {
    /// Orientation quaternion `[w, x, y, z]` mapping IMU frame -> world frame.
    pub orientation: [f64; 4],
    pub accel_alpha: f64,
}

impl Default for ImuIntegrator {
    fn default() -> Self {
        Self {
            orientation: [1.0, 0.0, 0.0, 0.0],
            accel_alpha: 0.02,
        }
    }
}

impl ImuIntegrator {
    pub fn update(&mut self, gyro_rads: [f64; 3], accel_mps2: [f64; 3], dt_secs: f64) {
        if dt_secs <= 0.0 || dt_secs > 0.5 {
            return;
        }
        let dq = [
            1.0,
            0.5 * gyro_rads[0] * dt_secs,
            0.5 * gyro_rads[1] * dt_secs,
            0.5 * gyro_rads[2] * dt_secs,
        ];
        self.orientation = quat_normalize(quat_mul(self.orientation, dq));

        // Gently correct roll/pitch toward gravity vector when near 1g
        let a_norm = norm(accel_mps2);
        if (a_norm - 9.81).abs() < 2.5 {
            let a_unit = scale(accel_mps2, 1.0 / a_norm);
            let r = quat_to_mat3(self.orientation);
            // Expected gravity in body frame = R^T * [0, 0, 1]
            let g_body = [r[2][0], r[2][1], r[2][2]];
            let err = cross(a_unit, g_body);
            let corr = [
                1.0,
                0.5 * self.accel_alpha * err[0],
                0.5 * self.accel_alpha * err[1],
                0.5 * self.accel_alpha * err[2],
            ];
            self.orientation = quat_normalize(quat_mul(self.orientation, corr));
        }
    }

    pub fn rotation_matrix(&self) -> [[f64; 3]; 3] {
        quat_to_mat3(self.orientation)
    }
}

/// Align paired 3D points `src[i] -> dst[i]` (markers or 3-point manual alignment) via
/// iterative Gauss-Newton on SE(3) initialized from centroid translation.
pub fn align_correspondences(src: &[[f64; 3]], dst: &[[f64; 3]]) -> Option<Pose3> {
    if src.len() != dst.len() || src.len() < 3 {
        return None;
    }
    let n = src.len() as f64;
    let mut cs = [0.0; 3];
    let mut cd = [0.0; 3];
    for (p, q) in src.iter().zip(dst.iter()) {
        cs = add(cs, *p);
        cd = add(cd, *q);
    }
    cs = scale(cs, 1.0 / n);
    cd = scale(cd, 1.0 / n);

    let mut pose = Pose3 {
        r: Pose3::identity().r,
        t: sub(cd, cs),
    };

    for _ in 0..25 {
        let mut h = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];
        for (p, q) in src.iter().zip(dst.iter()) {
            let tp = pose.transform_point(*p);
            let r = sub(tp, *q);
            // Jacobian of (R p + t) w.r.t. [wx, wy, wz, tx, ty, tz]:
            // d(tp)/dw = -[tp]_x, d(tp)/dt = I
            let rows = [
                [0.0, tp[2], -tp[1], 1.0, 0.0, 0.0],
                [-tp[2], 0.0, tp[0], 0.0, 1.0, 0.0],
                [tp[1], -tp[0], 0.0, 0.0, 0.0, 1.0],
            ];
            for axis in 0..3 {
                for i in 0..6 {
                    g[i] -= rows[axis][i] * r[axis];
                    for j in 0..6 {
                        h[i][j] += rows[axis][i] * rows[axis][j];
                    }
                }
            }
        }
        for (i, row) in h.iter_mut().enumerate() {
            row[i] += 1e-6;
        }
        let dx = solve_linear(h, g)?;
        let delta = Pose3 {
            r: exp_so3([dx[0], dx[1], dx[2]]),
            t: [dx[3], dx[4], dx[5]],
        };
        pose = delta.compose(&pose);
        let step = dx.iter().map(|v| v * v).sum::<f64>().sqrt();
        if step < 1e-9 {
            break;
        }
    }
    Some(pose)
}

#[derive(Debug, Clone, Copy)]
pub struct IcpConfig {
    pub max_iterations: usize,
    pub max_correspondence_dist_mm: f64,
    pub convergence_eps: f64,
}

impl Default for IcpConfig {
    fn default() -> Self {
        Self {
            max_iterations: 20,
            max_correspondence_dist_mm: 5.0,
            convergence_eps: 1e-5,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct IcpResult {
    pub pose: Pose3,
    pub rms_error_mm: f64,
    pub inliers: usize,
    pub iterations: usize,
}

/// 6-DoF Gauss-Newton Point-to-Plane ICP aligning `src_pts` onto `(dst_pts, dst_normals)`.
pub fn icp_point_to_plane(
    src_pts: &[[f64; 3]],
    dst_pts: &[[f64; 3]],
    dst_normals: &[[f64; 3]],
    initial_pose: Pose3,
    cfg: IcpConfig,
) -> Option<IcpResult> {
    if src_pts.len() < 6 || dst_pts.len() != dst_normals.len() || dst_pts.is_empty() {
        return None;
    }

    let max_d2 = cfg.max_correspondence_dist_mm * cfg.max_correspondence_dist_mm;
    let mut pose = initial_pose;
    let mut last_rms = f64::INFINITY;
    let mut last_inliers = 0usize;
    let mut iters = 0usize;

    for iter in 0..cfg.max_iterations {
        iters = iter + 1;
        let mut h = [[0.0f64; 6]; 6];
        let mut g = [0.0f64; 6];
        let mut err_sq_sum = 0.0f64;
        let mut inliers = 0usize;

        for p in src_pts {
            let tp = pose.transform_point(*p);
            // Nearest neighbor in dst_pts
            let mut best_idx = None;
            let mut best_d2 = max_d2;
            for (j, q) in dst_pts.iter().enumerate() {
                let d = sub(tp, *q);
                let d2 = dot(d, d);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_idx = Some(j);
                }
            }
            let Some(j) = best_idx else { continue };
            let n = normalize(dst_normals[j]);
            if norm(n) < 0.5 {
                continue;
            }
            let diff = sub(tp, dst_pts[j]);
            let res = dot(diff, n);
            let c = cross(tp, n);
            let jac = [c[0], c[1], c[2], n[0], n[1], n[2]];

            for a in 0..6 {
                g[a] -= jac[a] * res;
                for b in 0..6 {
                    h[a][b] += jac[a] * jac[b];
                }
            }
            err_sq_sum += res * res;
            inliers += 1;
        }

        if inliers < 6 {
            return None;
        }
        for (i, row) in h.iter_mut().enumerate() {
            row[i] += 1e-4;
        }
        let dx = solve_linear(h, g)?;
        let delta = Pose3 {
            r: exp_so3([dx[0], dx[1], dx[2]]),
            t: [dx[3], dx[4], dx[5]],
        };
        pose = delta.compose(&pose);

        last_inliers = inliers;
        last_rms = (err_sq_sum / inliers as f64).sqrt();
        let step = dx.iter().map(|v| v * v).sum::<f64>().sqrt();
        if step < cfg.convergence_eps {
            break;
        }
    }

    Some(IcpResult {
        pose,
        rms_error_mm: last_rms,
        inliers: last_inliers,
        iterations: iters,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn marker_correspondence_alignment_recovers_known_pose() {
        let gt = Pose3 {
            r: exp_so3([0.12, -0.08, 0.25]),
            t: [14.5, -8.2, 3.1],
        };
        let src = [
            [0.0, 0.0, 0.0],
            [50.0, 0.0, 10.0],
            [0.0, 60.0, -5.0],
            [40.0, 50.0, 20.0],
            [-20.0, 30.0, 15.0],
        ];
        let dst: Vec<[f64; 3]> = src.iter().map(|p| gt.transform_point(*p)).collect();

        let est = align_correspondences(&src, &dst).expect("alignment converged");
        for i in 0..3 {
            assert!((est.t[i] - gt.t[i]).abs() < 1e-4);
            for j in 0..3 {
                assert!((est.r[i][j] - gt.r[i][j]).abs() < 1e-4);
            }
        }
    }

    #[test]
    fn icp_point_to_plane_recovers_small_rigid_offset() {
        let mut dst = Vec::new();
        let mut nrm = Vec::new();
        // L-shaped corner (3 orthogonal faces) so all 6 DoFs are constrained
        for u in 0..6 {
            for v in 0..6 {
                let a = u as f64 * 10.0;
                let b = v as f64 * 10.0;
                dst.push([a, b, 0.0]);
                nrm.push([0.0, 0.0, 1.0]);
                dst.push([a, 0.0, b]);
                nrm.push([0.0, 1.0, 0.0]);
                dst.push([0.0, a, b]);
                nrm.push([1.0, 0.0, 0.0]);
            }
        }
        let gt = Pose3 {
            r: exp_so3([0.03, -0.02, 0.04]),
            t: [1.2, -0.8, 0.9],
        };
        let inv = gt.inverse();
        let src: Vec<[f64; 3]> = dst.iter().map(|p| inv.transform_point(*p)).collect();

        let res = icp_point_to_plane(&src, &dst, &nrm, Pose3::identity(), IcpConfig::default())
            .expect("ICP converged");
        assert!(res.rms_error_mm < 0.05, "rms={}", res.rms_error_mm);
        for i in 0..3 {
            assert!((res.pose.t[i] - gt.t[i]).abs() < 0.1);
        }
    }
}
