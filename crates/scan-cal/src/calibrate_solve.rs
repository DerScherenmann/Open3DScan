//! Regularized multi-pose CBR1 calibration solver (Schur-complement stereo bundle adjustment +
//! Huber-IRLS 7-plane blue-laser sheet fitting + hold-out validation & hard safety gates).
//!
//! # Safety Design
//! - Never writes scanner SPI flash (pure host-side [`ScannerCalibration`] generation).
//! - Keeps factory Brown-Conrady lens distortion fixed (prevents wide-angle edge overfitting).
//! - Jointly refines stereo extrinsics (`ir1_to_ir2`: 6-DoF `R, t`) and per-pose 3D board poses
//!   (`T_ir1_board[p]`) via Schur-complement Levenberg-Marquardt with Huber robust weighting.
//! - Refits all 7 blue laser sheets (`x = c0*y^2 + py*y + pz*z + pd`) against the solved CMM
//!   glass board planes via Huber-IRLS with strong curvature regularization toward factory `c0`.
//! - Runs leave-one-pose-out / hold-out cross-validation and enforces hard physical sanity gates
//!   so a degenerate or poor capture can never be accepted.

pub mod coverage;
mod holdout;
mod validation;
pub use validation::{LaserView, LengthFold, PairError, validate_cbr1_dual_lengths, validate_cbr1_lengths};
pub use validation::validate_cbr1_overlap_lengths;
pub use validation::validate_cbr1_claim_lengths;
pub use validation::validate_cbr1_curvature_lengths;
pub use validation::validate_cbr1_grouped_lengths;

use crate::board::CalibrationBoard;
use crate::cbr1::{
    CBR1_LARGE_FIDUCIALS_MM, LaserPlaneHealth, align_planar_board_to_3d,
    laser_plane_signed_distance_mm,
};
use crate::geometry::{project_point, undistort_pixel};
use crate::model::{LaserPlane, RigidTransform, ScannerCalibration};
use crate::triangulate::{intersect_ray_plane, triangulate_stereo_rays};

/// Averaged / clean observation of one CMM dot (`0..38`) in both cameras for a single pose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseDotObservation {
    pub dot_index: usize,
    pub board_mm: [f64; 2],
    pub ir1_cal_uv: [f64; 2],
    pub ir2_cal_uv: [f64; 2],
}

/// One stereo-verified blue-laser observation on the glass board for a single pose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseLaserObservation {
    pub plane_index: u8,
    pub ir1_cal_uv: [f64; 2],
    pub ir2_cal_uv: [f64; 2],
}

/// Complete captured calibration pose (dots + laser stripes + optional resting IMU gravity).
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationPoseCapture {
    pub label: String,
    pub dots: Vec<PoseDotObservation>,
    pub laser_obs: Vec<PoseLaserObservation>,
    pub mean_accel_g: Option<[f64; 3]>,
}

/// Configuration knobs and safety gate limits for [`solve_cbr1_calibration`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CalibrationSolveConfig {
    /// Whether to refine stereo extrinsics `ir1_to_ir2` (in addition to the 7 laser planes).
    pub refine_stereo_extrinsics: bool,
    /// Maximum permitted stereo baseline length change vs. factory (mm).
    pub max_baseline_delta_mm: f64,
    /// Maximum permitted stereo rotation change vs. factory (degrees).
    pub max_stereo_rotation_deg: f64,
    /// Maximum acceptable post-calibration 3D CMM RMS error (mm).
    pub max_cmm_rms_mm: f64,
    /// Maximum acceptable post-calibration stereo reprojection RMS (px).
    pub max_reproj_rms_px: f64,
    /// Minimum required depth span (`max_z - min_z`, mm) across captured poses for laser planes.
    pub min_depth_span_mm: f64,
    /// Minimum required laser samples per plane to refit that plane.
    pub min_samples_per_plane: usize,
}

impl Default for CalibrationSolveConfig {
    fn default() -> Self {
        Self {
            refine_stereo_extrinsics: true,
            max_baseline_delta_mm: 2.0,
            max_stereo_rotation_deg: 1.5,
            max_cmm_rms_mm: 0.08,
            max_reproj_rms_px: 0.35,
            min_depth_span_mm: 60.0,
            min_samples_per_plane: 60,
        }
    }
}

/// Aggregate accuracy metrics for a [`ScannerCalibration`] evaluated across a set of poses.
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationMetrics {
    pub pose_count: usize,
    pub total_dot_obs: usize,
    pub cmm_rms_3d_mm: f64,
    pub cmm_max_3d_mm: f64,
    pub mean_scale_error_180mm_mm: f64,
    pub stereo_reproj_rms_px: f64,
    pub model_reproj_rms_px: f64,
    pub depth_span_mm: f64,
    pub laser_sample_count: usize,
    pub laser_offset_rms_mm: f64,
    pub laser_depth_rms_mm: f64,
    pub per_plane: Vec<LaserPlaneHealth>,
}

/// Full result returned by [`solve_cbr1_calibration`]: solved calibration, before/after metrics,
/// hold-out cross-validation metrics, parameter deltas, and safety-gate verdict.
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationSolveReport {
    pub calibrated: ScannerCalibration,
    pub factory_metrics: CalibrationMetrics,
    pub calibrated_metrics: CalibrationMetrics,
    pub holdout_factory_metrics: Option<CalibrationMetrics>,
    pub holdout_calibrated_metrics: Option<CalibrationMetrics>,
    pub baseline_factory_mm: f64,
    pub baseline_calibrated_mm: f64,
    pub baseline_delta_mm: f64,
    pub stereo_rotation_delta_deg: f64,
    pub planes_updated: [bool; 7],
    pub safety_passed: bool,
    pub gate_failures: Vec<String>,
    pub warnings: Vec<String>,
}

// ---------------------------------------------------------------------------
// Small Dense Linear Algebra Helpers (Pure f64, Zero External Dependencies)
// ---------------------------------------------------------------------------

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn mat3_transpose(a: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ]
}

fn mat3_vec(a: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]
}

fn compose_rigid(a: &RigidTransform, b: &RigidTransform) -> RigidTransform {
    RigidTransform {
        rotation: mat3_mul(&a.rotation, &b.rotation),
        translation: a.transform_point(b.translation),
    }
}

/// Rodrigues exponential map `exp([w]×)` for `w ∈ R^3` (radians).
fn so3_exp(w: [f64; 3]) -> [[f64; 3]; 3] {
    let th2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
    let (a, b) = if th2 < 1e-12 {
        (1.0 - th2 / 6.0, 0.5 - th2 / 24.0)
    } else {
        let th = th2.sqrt();
        (th.sin() / th, (1.0 - th.cos()) / th2)
    };
    let wx = w[0];
    let wy = w[1];
    let wz = w[2];
    [
        [1.0 - b * (wy * wy + wz * wz), b * wx * wy - a * wz, b * wx * wz + a * wy],
        [b * wx * wy + a * wz, 1.0 - b * (wx * wx + wz * wz), b * wy * wz - a * wx],
        [b * wx * wz - a * wy, b * wy * wz + a * wx, 1.0 - b * (wx * wx + wy * wy)],
    ]
}

/// Left-apply tangent perturbation `δ = [wx, wy, wz, tx, ty, tz]` to a [`RigidTransform`].
fn perturb_rigid_left(tf: &RigidTransform, delta: &[f64; 6]) -> RigidTransform {
    let dr = so3_exp([delta[0], delta[1], delta[2]]);
    RigidTransform {
        rotation: mat3_mul(&dr, &tf.rotation),
        translation: [
            tf.translation[0] + delta[3],
            tf.translation[1] + delta[4],
            tf.translation[2] + delta[5],
        ],
    }
}

/// Angle (degrees) between two `SO(3)` rotation matrices.
fn rotation_angle_deg(r1: &[[f64; 3]; 3], r2: &[[f64; 3]; 3]) -> f64 {
    // Reject singular/reflected input rather than reporting a plausible angle.
    for r in [r1, r2] {
        let [a, b, c] = *r;
        let det = a[0] * (b[1] * c[2] - b[2] * c[1])
            - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0]);
        if !det.is_finite() || det <= 0. {
            return f64::NAN;
        }
    }
    // Preserve small angles despite common scale roundoff in imported rotations.
    let d = mat3_mul(r1, &mat3_transpose(r2));
    let scale = (d.iter().flatten().map(|x| x * x).sum::<f64>() / 3.).sqrt();
    let skew = (d[2][1] - d[1][2])
        .hypot(d[0][2] - d[2][0])
        .hypot(d[1][0] - d[0][1]);
    let trace = d[0][0] + d[1][1] + d[2][2];
    skew.atan2(trace - scale).to_degrees()
}

/// Solve `N × N` (`N <= 6`) linear system `A * x = b` via Gaussian elimination with partial pivoting.
fn solve_linear_6(n: usize, a_in: &[[f64; 6]; 6], b_in: &[f64; 6]) -> Option<[f64; 6]> {
    let mut a = *a_in;
    let mut b = *b_in;
    for col in 0..n {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for (r, row) in a.iter().enumerate().take(n).skip(col + 1) {
            if row[col].abs() > best {
                best = row[col].abs();
                piv = r;
            }
        }
        if !best.is_finite() || best < 1e-13 {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            b.swap(col, piv);
        }
        let inv_diag = 1.0 / a[col][col];
        for r in (col + 1)..n {
            let f = a[r][col] * inv_diag;
            if f == 0.0 {
                continue;
            }
            for c in col..n {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 6];
    for r in (0..n).rev() {
        let mut acc = b[r];
        for c in (r + 1)..n {
            acc -= a[r][c] * x[c];
        }
        x[r] = acc / a[r][r];
        if !x[r].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Invert a `6 × 6` matrix via Gauss-Jordan with partial pivoting (for Schur complement).
fn invert_6x6(a_in: &[[f64; 6]; 6]) -> Option<[[f64; 6]; 6]> {
    let mut a = *a_in;
    let mut inv = [[0.0f64; 6]; 6];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for col in 0..6 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            if row[col].abs() > best {
                best = row[col].abs();
                piv = r;
            }
        }
        if !best.is_finite() || best < 1e-13 {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            inv.swap(col, piv);
        }
        let inv_d = 1.0 / a[col][col];
        for c in 0..6 {
            a[col][c] *= inv_d;
            inv[col][c] *= inv_d;
        }
        for r in 0..6 {
            if r == col {
                continue;
            }
            let f = a[r][col];
            if f == 0.0 {
                continue;
            }
            for c in 0..6 {
                a[r][c] -= f * a[col][c];
                inv[r][c] -= f * inv[col][c];
            }
        }
    }
    Some(inv)
}

/// Solve a `4 × 4` linear system `A * x = b` via Gaussian elimination with partial pivoting.
fn solve_linear_4(a_in: &[[f64; 4]; 4], b_in: &[f64; 4]) -> Option<[f64; 4]> {
    let mut a = *a_in;
    let mut b = *b_in;
    for col in 0..4 {
        let mut piv = col;
        let mut best = a[col][col].abs();
        for (r, row) in a.iter().enumerate().skip(col + 1) {
            if row[col].abs() > best {
                best = row[col].abs();
                piv = r;
            }
        }
        if !best.is_finite() || best < 1e-13 {
            return None;
        }
        if piv != col {
            a.swap(col, piv);
            b.swap(col, piv);
        }
        let inv_d = 1.0 / a[col][col];
        for r in (col + 1)..4 {
            let f = a[r][col] * inv_d;
            for c in col..4 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 4];
    for r in (0..4).rev() {
        let mut acc = b[r];
        for c in (r + 1)..4 {
            acc -= a[r][c] * x[c];
        }
        x[r] = acc / a[r][r];
        if !x[r].is_finite() {
            return None;
        }
    }
    Some(x)
}

#[inline]
fn huber_weight(abs_err: f64, delta: f64) -> f64 {
    if abs_err <= delta {
        1.0
    } else {
        delta / abs_err
    }
}

// ---------------------------------------------------------------------------
// Stage A: Schur-Complement Stereo Bundle Adjustment (`ir1_to_ir2` + Poses)
// ---------------------------------------------------------------------------

/// Compute initial 3D board pose `T_ir1_board` for one pose via stereo triangulation + planar Kabsch.
fn initial_board_pose(pose: &CalibrationPoseCapture, cal: &ScannerCalibration) -> Option<RigidTransform> {
    let mut b_xy = Vec::with_capacity(pose.dots.len());
    let mut p_3d = Vec::with_capacity(pose.dots.len());
    for d in &pose.dots {
        let r1 = undistort_pixel(
            d.ir1_cal_uv[0],
            d.ir1_cal_uv[1],
            &cal.ir1_intrinsics,
            &cal.ir1_distortion,
        );
        let r2 = undistort_pixel(
            d.ir2_cal_uv[0],
            d.ir2_cal_uv[1],
            &cal.ir2_intrinsics,
            &cal.ir2_distortion,
        );
        if let Some((pt, _)) = triangulate_stereo_rays(r1, r2, &cal.ir1_to_ir2)
            && (70.0..=850.0).contains(&pt[2])
        {
            b_xy.push(d.board_mm);
            p_3d.push(pt);
        }
    }
    align_planar_board_to_3d(&b_xy, &p_3d).map(|(tf, _)| tf)
}

/// Numerical `2 × 3` Jacobian of `project_point(p, k, d)` with respect to 3D point `p` (central diff).
fn project_jacobian_3d(
    p: [f64; 3],
    k: &crate::CameraIntrinsics,
    d: &crate::BrownDistortion,
) -> Option<[[f64; 3]; 2]> {
    let eps = 1e-4;
    let mut j = [[0.0f64; 3]; 2];
    for axis in 0..3 {
        let mut p_hi = p;
        let mut p_lo = p;
        p_hi[axis] += eps;
        p_lo[axis] -= eps;
        let (u_hi, v_hi) = project_point(p_hi, k, d)?;
        let (u_lo, v_lo) = project_point(p_lo, k, d)?;
        let inv = 0.5 / eps;
        j[0][axis] = (u_hi - u_lo) * inv;
        j[1][axis] = (v_hi - v_lo) * inv;
    }
    Some(j)
}

/// Evaluate Huber-weighted stereo bundle-adjustment cost (squared pixel residuals).
fn stereo_ba_cost(
    poses: &[CalibrationPoseCapture],
    board_poses: &[RigidTransform],
    stereo_tf: &RigidTransform,
    cal: &ScannerCalibration,
) -> f64 {
    const HUBER_PX: f64 = 1.5;
    // Compare candidates on identical observations. A point behind either
    // camera is an invalid step, not a zero-cost residual.
    if poses.len() != board_poses.len() {
        return f64::INFINITY;
    }
    let mut cost = 0.0f64;
    for (pose, bp) in poses.iter().zip(board_poses) {
        for d in &pose.dots {
            let p1 = bp.transform_point([d.board_mm[0], d.board_mm[1], 0.0]);
            let p2 = stereo_tf.transform_point(p1);
            for (p, k, distortion, uv) in [
                (p1, &cal.ir1_intrinsics, &cal.ir1_distortion, d.ir1_cal_uv),
                (p2, &cal.ir2_intrinsics, &cal.ir2_distortion, d.ir2_cal_uv),
            ] {
                let Some((u, v)) = project_point(p, k, distortion) else {
                    return f64::INFINITY;
                };
                let e = (u - uv[0]).hypot(v - uv[1]);
                if !e.is_finite() || !p[2].is_finite() {
                    return f64::INFINITY;
                }
                cost += if e <= HUBER_PX {
                    0.5 * e * e
                } else {
                    HUBER_PX * (e - 0.5 * HUBER_PX)
                };
            }
        }
    }
    cost
}

/// Jointly optimize `ir1_to_ir2` (optional) and per-pose `board_to_ir1[p]` via Schur-complement LM.
fn optimize_stereo_bundle(
    poses: &[CalibrationPoseCapture],
    cal: &ScannerCalibration,
    refine_stereo: bool,
) -> Option<(RigidTransform, Vec<RigidTransform>)> {
    let m = poses.len();
    if m == 0 {
        return None;
    }
    let mut stereo_tf = cal.ir1_to_ir2;
    let mut board_poses = Vec::with_capacity(m);
    for pose in poses {
        board_poses.push(initial_board_pose(pose, cal)?);
    }

    const HUBER_PX: f64 = 1.5;
    let mut lambda = 1e-3f64;
    let mut cur_cost = stereo_ba_cost(poses, &board_poses, &stereo_tf, cal);
    if !cur_cost.is_finite() {
        return None;
    }

    for _iter in 0..25 {
        let mut h_ss = [[0.0f64; 6]; 6];
        let mut g_s = [0.0f64; 6];
        let mut h_pp_list = vec![[[0.0f64; 6]; 6]; m];
        let mut h_sp_list = vec![[[0.0f64; 6]; 6]; m];
        let mut g_p_list = vec![[0.0f64; 6]; m];

        for (pi, (pose, bp)) in poses.iter().zip(board_poses.iter()).enumerate() {
            let r_st = &stereo_tf.rotation;
            for d in &pose.dots {
                let p_rot = mat3_vec(&bp.rotation, [d.board_mm[0], d.board_mm[1], 0.0]);
                let p1 = [
                    p_rot[0] + bp.translation[0],
                    p_rot[1] + bp.translation[1],
                    p_rot[2] + bp.translation[2],
                ];
                // `∂p1 / ∂δ_pose`: left perturbation `δ_p = [ω, δt]` gives `δp1 = ω × p_rot + δt = -[p_rot]× ω + δt`.
                let dp1_ddp = [
                    [0.0, p_rot[2], -p_rot[1], 1.0, 0.0, 0.0],
                    [-p_rot[2], 0.0, p_rot[0], 0.0, 1.0, 0.0],
                    [p_rot[1], -p_rot[0], 0.0, 0.0, 0.0, 1.0],
                ];

                // IR1 residual
                if let Some((u1, v1)) = project_point(p1, &cal.ir1_intrinsics, &cal.ir1_distortion)
                    && let Some(j_proj1) =
                        project_jacobian_3d(p1, &cal.ir1_intrinsics, &cal.ir1_distortion)
                {
                    let r1 = [d.ir1_cal_uv[0] - u1, d.ir1_cal_uv[1] - v1];
                    let w = huber_weight(r1[0].hypot(r1[1]), HUBER_PX);
                    let mut jp1 = [[0.0f64; 6]; 2];
                    for row in 0..2 {
                        for col in 0..6 {
                            jp1[row][col] = j_proj1[row][0] * dp1_ddp[0][col]
                                + j_proj1[row][1] * dp1_ddp[1][col]
                                + j_proj1[row][2] * dp1_ddp[2][col];
                        }
                    }
                    for row in 0..2 {
                        for i in 0..6 {
                            g_p_list[pi][i] += w * jp1[row][i] * r1[row];
                            for j in 0..6 {
                                h_pp_list[pi][i][j] += w * jp1[row][i] * jp1[row][j];
                            }
                        }
                    }
                } else {
                    return None;
                }

                // IR2 residual (`p2 = R_s * p1 + t_s`)
                let p2_rot = mat3_vec(r_st, p1);
                let p2 = [
                    p2_rot[0] + stereo_tf.translation[0],
                    p2_rot[1] + stereo_tf.translation[1],
                    p2_rot[2] + stereo_tf.translation[2],
                ];
                if let Some((u2, v2)) = project_point(p2, &cal.ir2_intrinsics, &cal.ir2_distortion)
                    && let Some(j_proj2) =
                        project_jacobian_3d(p2, &cal.ir2_intrinsics, &cal.ir2_distortion)
                {
                    let r2 = [d.ir2_cal_uv[0] - u2, d.ir2_cal_uv[1] - v2];
                    let w = huber_weight(r2[0].hypot(r2[1]), HUBER_PX);

                    // `∂p2 / ∂δ_pose = R_s * (∂p1 / ∂δ_pose)`
                    let mut dp2_ddp = [[0.0f64; 6]; 3];
                    for r in 0..3 {
                        for c in 0..6 {
                            dp2_ddp[r][c] = r_st[r][0] * dp1_ddp[0][c]
                                + r_st[r][1] * dp1_ddp[1][c]
                                + r_st[r][2] * dp1_ddp[2][c];
                        }
                    }
                    let mut jp2 = [[0.0f64; 6]; 2];
                    for row in 0..2 {
                        for col in 0..6 {
                            jp2[row][col] = j_proj2[row][0] * dp2_ddp[0][col]
                                + j_proj2[row][1] * dp2_ddp[1][col]
                                + j_proj2[row][2] * dp2_ddp[2][col];
                        }
                    }
                    for row in 0..2 {
                        for i in 0..6 {
                            g_p_list[pi][i] += w * jp2[row][i] * r2[row];
                            for j in 0..6 {
                                h_pp_list[pi][i][j] += w * jp2[row][i] * jp2[row][j];
                            }
                        }
                    }

                    if refine_stereo {
                        // `∂p2 / ∂δ_stereo`: left perturbation `δ_s = [ω_s, δt_s]` gives `-[p2_rot]× ω_s + δt_s`.
                        let dp2_dds = [
                            [0.0, p2_rot[2], -p2_rot[1], 1.0, 0.0, 0.0],
                            [-p2_rot[2], 0.0, p2_rot[0], 0.0, 1.0, 0.0],
                            [p2_rot[1], -p2_rot[0], 0.0, 0.0, 0.0, 1.0],
                        ];
                        let mut js2 = [[0.0f64; 6]; 2];
                        for row in 0..2 {
                            for col in 0..6 {
                                js2[row][col] = j_proj2[row][0] * dp2_dds[0][col]
                                    + j_proj2[row][1] * dp2_dds[1][col]
                                    + j_proj2[row][2] * dp2_dds[2][col];
                            }
                        }
                        for row in 0..2 {
                            for i in 0..6 {
                                g_s[i] += w * js2[row][i] * r2[row];
                                for j in 0..6 {
                                    h_ss[i][j] += w * js2[row][i] * js2[row][j];
                                    h_sp_list[pi][i][j] += w * js2[row][i] * jp2[row][j];
                                }
                            }
                        }
                    }
                } else {
                    return None;
                }
            }
        }

        // Apply LM damping to diagonals.
        for pi in 0..m {
            for k in 0..6 {
                h_pp_list[pi][k][k] += lambda * h_pp_list[pi][k][k].max(1.0);
            }
        }
        if refine_stereo {
            for k in 0..6 {
                h_ss[k][k] += lambda * h_ss[k][k].max(1.0);
            }
        }

        // Schur complement reduction: eliminate `M` independent `6 × 6` pose blocks into `6 × 6` stereo system.
        let mut h_pp_inv_list = Vec::with_capacity(m);
        let mut ok_inv = true;
        for h_pp in &h_pp_list {
            if let Some(inv) = invert_6x6(h_pp) {
                h_pp_inv_list.push(inv);
            } else {
                ok_inv = false;
                break;
            }
        }
        if !ok_inv {
            lambda *= 10.0;
            continue;
        }

        let delta_s = if refine_stereo {
            let mut schur_h = h_ss;
            let mut schur_g = g_s;
            for pi in 0..m {
                let h_sp = &h_sp_list[pi];
                let h_inv = &h_pp_inv_list[pi];
                let g_p = &g_p_list[pi];
                // `tmp = H_sp * H_pp^{-1}` (6×6)
                let mut tmp = [[0.0f64; 6]; 6];
                for i in 0..6 {
                    for j in 0..6 {
                        let mut acc = 0.0;
                        for k in 0..6 {
                            acc += h_sp[i][k] * h_inv[k][j];
                        }
                        tmp[i][j] = acc;
                    }
                }
                for i in 0..6 {
                    for k in 0..6 {
                        schur_g[i] -= tmp[i][k] * g_p[k];
                    }
                    for j in 0..6 {
                        let mut acc = 0.0;
                        for k in 0..6 {
                            acc += tmp[i][k] * h_sp[j][k];
                        }
                        schur_h[i][j] -= acc;
                    }
                }
            }
            match solve_linear_6(6, &schur_h, &schur_g) {
                Some(ds) => ds,
                None => {
                    lambda *= 10.0;
                    continue;
                }
            }
        } else {
            [0.0; 6]
        };

        // Back-substitute each pose update: `δp_i = H_pp^{-1} * (g_p - H_sp^T * δs)`.
        let mut cand_poses = Vec::with_capacity(m);
        let mut max_step = delta_s.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        for pi in 0..m {
            let mut rhs = g_p_list[pi];
            if refine_stereo {
                for j in 0..6 {
                    for (i, &ds_i) in delta_s.iter().enumerate() {
                        rhs[j] -= h_sp_list[pi][i][j] * ds_i;
                    }
                }
            }
            let mut dp = [0.0f64; 6];
            for i in 0..6 {
                let mut acc = 0.0;
                for j in 0..6 {
                    acc += h_pp_inv_list[pi][i][j] * rhs[j];
                }
                dp[i] = acc;
                max_step = max_step.max(acc.abs());
            }
            cand_poses.push(perturb_rigid_left(&board_poses[pi], &dp));
        }

        let cand_stereo = if refine_stereo {
            perturb_rigid_left(&stereo_tf, &delta_s)
        } else {
            stereo_tf
        };
        let cand_cost = stereo_ba_cost(poses, &cand_poses, &cand_stereo, cal);

        if cand_cost < cur_cost {
            let rel_impr = (cur_cost - cand_cost) / cur_cost.max(1e-12);
            stereo_tf = cand_stereo;
            board_poses = cand_poses;
            cur_cost = cand_cost;
            lambda = (lambda * 0.3).max(1e-7);
            if max_step < 1e-7 || rel_impr < 1e-9 {
                break;
            }
        } else {
            lambda = (lambda * 5.0).min(1e6);
        }
    }

    let _ = compose_rigid; // keep helper available for future IMU / RGB extensions
    Some((stereo_tf, board_poses))
}

// ---------------------------------------------------------------------------
// Stage B: Huber-IRLS 7 Blue-Laser Sheet Fitting (`x = c0*y^2 + py*y + pz*z + pd`)
// ---------------------------------------------------------------------------

/// First failing check, in evaluation order. Dot index refers to the small
/// CMM dots followed by the four large fiducials. No substitute measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BoardMiss {
    Parallel,
    Depth,
    Window { xy_mm: [f64; 2] },
    Dot { index: usize, distance_mm: f64 },
    Projection,
    Stereo { distance_px: f64 },
    OtherPrimary,
}

fn board_gate(xy_mm: [f64; 2], dots: &[[f64; 2]]) -> Result<(), BoardMiss> {
    let [x, y] = xy_mm;
    if !(-8.0..=188.0).contains(&x) || !(-8.0..=158.0).contains(&y) {
        return Err(BoardMiss::Window { xy_mm });
    }
    for (index, d) in dots.iter().enumerate() {
        let d2 = (x - d[0]).powi(2) + (y - d[1]).powi(2);
        if d2 < 7.5_f64 * 7.5_f64 {
            return Err(BoardMiss::Dot {
                index,
                distance_mm: d2.sqrt(),
            });
        }
    }
    Ok(())
}

fn primary_glass_hit(
    obs: &PoseLaserObservation,
    board_to_ir1: &RigidTransform,
    cal: &ScannerCalibration,
) -> Result<[f64; 3], BoardMiss> {
    let ray1 = undistort_pixel(
        obs.ir1_cal_uv[0],
        obs.ir1_cal_uv[1],
        &cal.ir1_intrinsics,
        &cal.ir1_distortion,
    );
    let o_b = board_to_ir1.translation;
    let n_b = [
        board_to_ir1.rotation[0][2],
        board_to_ir1.rotation[1][2],
        board_to_ir1.rotation[2][2],
    ];
    let n_dot_o = n_b[0] * o_b[0] + n_b[1] * o_b[1] + n_b[2] * o_b[2];
    let denom = n_b[0] * ray1[0] + n_b[1] * ray1[1] + n_b[2] * ray1[2];
    if denom.abs() < 1e-6 {
        return Err(BoardMiss::Parallel);
    }
    let t = n_dot_o / denom;
    if !(70.0..=850.0).contains(&t) {
        return Err(BoardMiss::Depth);
    }
    Ok([t * ray1[0], t * ray1[1], t * ray1[2]])
}

/// Intersect an undistorted IR1 laser ray with a solved 3D board plane, verify board clearance
/// and stereo IR2 consistency under `cal`, returning `[x, y, z]` in `IR1` camera frame (mm).
fn project_laser_obs_to_board_plane(
    obs: &PoseLaserObservation,
    board_to_ir1: &RigidTransform,
    cal: &ScannerCalibration,
    all_dot_xy: &[[f64; 2]],
) -> Result<[f64; 3], BoardMiss> {
    let p_glass = primary_glass_hit(obs, board_to_ir1, cal)?;
    let p_board = board_to_ir1.inverse().transform_point(p_glass);
    board_gate([p_board[0], p_board[1]], all_dot_xy)?;
    let (u2_p, v2_p) = project_point(
        cal.ir1_to_ir2.transform_point(p_glass),
        &cal.ir2_intrinsics,
        &cal.ir2_distortion,
    )
    .ok_or(BoardMiss::Projection)?;
    let distance_px = (u2_p - obs.ir2_cal_uv[0]).hypot(v2_p - obs.ir2_cal_uv[1]);
    if !distance_px.is_finite() || distance_px > 3.2 {
        return Err(BoardMiss::Stereo { distance_px });
    }
    Ok(p_glass)
}

#[cfg(test)]
#[test]
fn curvature_control_recovers_known_bow_without_changing_default() {
    let plane = LaserPlane::with_curvature(0, 1., 0., 0., -50., 0.);
    let mut pts = vec![];
    for z in [200., 300., 400.] {
        for i in -30..=30 {
            let y = f64::from(i);
            pts.push([50. + 0.0002 * y * y, y, z]);
        }
    }
    let fit = |mode| fit_laser_plane_irls(0, &plane, &pts, mode).unwrap().0.cy2;
    assert!(fit(SheetFit::Primary).abs() < 1e-9);
    assert!((fit(SheetFit::Curvature) + 0.0002).abs() < 1e-6);
}

#[derive(Clone, Copy, PartialEq)]
enum SheetFit {
    Primary,
    Dual,
    Curvature,
}

/// Fit one Raptor curved laser sheet `x = c0*y^2 + py*y + pz*z + pd` from 3D glass points via
/// Huber-IRLS with ridge regularization on `c0` toward the factory value.
fn fit_laser_plane_irls(
    plane_index: u8,
    factory_plane: &LaserPlane,
    pts_ir1: &[[f64; 3]],
    mode: SheetFit,
) -> Option<(LaserPlane, [f64; 2])> {
    if pts_ir1.len() < 40 {
        return None;
    }
    let (mut z_min, mut z_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut y_min, mut y_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in pts_ir1 {
        y_min = y_min.min(p[1]);
        y_max = y_max.max(p[1]);
        z_min = z_min.min(p[2]);
        z_max = z_max.max(p[2]);
    }
    if z_max - z_min < 35.0 {
        return None;
    }

    // Keep factory quadratic curvature `c0` fixed (only fit linear sheet tilt & offset `py, pz, pd`):
    // fitting unconstrained `c0` on noisy handheld glass captures can bend outer laser planes by
    // > 2 mm at the top/bottom sensor edges (`y = ±100 mm`).
    let a_f = if factory_plane.a.abs() > 1e-6 {
        factory_plane.a
    } else {
        1.0
    };
    let c0_fac = -factory_plane.cy2 / a_f;
    let fit_curvature = mode == SheetFit::Curvature;

    // Solve `x = c0*(y^2) + py*y + pz*z + pd` in centered coordinates for numerical conditioning.
    let y_mid = 0.5 * (y_min + y_max);
    let z_mid = 0.5 * (z_min + z_max);
    let y_scale = (0.5 * (y_max - y_min)).max(1.0);
    let z_scale = (0.5 * (z_max - z_min)).max(1.0);

    // Initialize weights uniformly, then run 8 Huber-IRLS passes (`delta = 0.08 mm`).
    let mut weights = vec![1.0f64; pts_ir1.len()];
    let mut coeff = [c0_fac, -factory_plane.b / a_f, -factory_plane.c / a_f, -factory_plane.d / a_f];
    const HUBER_MM: f64 = 0.08;

    for _ in 0..8 {
        let mut ata = [[0.0f64; 4]; 4];
        let mut atb = [0.0f64; 4];
        for (p, &w) in pts_ir1.iter().zip(weights.iter()) {
            let yn = (p[1] - y_mid) / y_scale;
            let zn = (p[2] - z_mid) / z_scale;
            let phi = [yn * yn, yn, zn, 1.0];
            let x = p[0];
            for i in 0..4 {
                atb[i] += w * phi[i] * x;
                for j in 0..4 {
                    ata[i][j] += w * phi[i] * phi[j];
                }
            }
        }
        // Gentle ridge on normalized quadratic term toward factory curvature (strong lock outside the offline curvature control).
        let c0_norm_fac = c0_fac * y_scale * y_scale;
        let ridge = if fit_curvature { 1e-2 } else { 1e8 };
        ata[0][0] += ridge;
        atb[0] += ridge * c0_norm_fac;

        let sol = solve_linear_4(&ata, &atb)?;
        // Convert centered `[a2, a1, az, a0]` back to `x = c0*y^2 + py*y + pz*z + pd`.
        let inv_ys = 1.0 / y_scale;
        let inv_zs = 1.0 / z_scale;
        let c0 = sol[0] * inv_ys * inv_ys;
        let py = sol[1] * inv_ys - 2.0 * c0 * y_mid;
        let pz = sol[2] * inv_zs;
        let pd = sol[3] - sol[1] * y_mid * inv_ys + c0 * y_mid * y_mid - sol[2] * z_mid * inv_zs;
        coeff = [c0, py, pz, pd];

        for (p, w_slot) in pts_ir1.iter().zip(weights.iter_mut()) {
            let pred_x = c0 * p[1] * p[1] + py * p[1] + pz * p[2] + pd;
            let err = (p[0] - pred_x).abs();
            *w_slot = huber_weight(err, HUBER_MM);
        }
    }

    let [c0, py, pz, pd] = coeff;
    if !c0.is_finite() || !py.is_finite() || !pz.is_finite() || !pd.is_finite() {
        return None;
    }
    Some((
        LaserPlane::with_curvature(plane_index, 1.0, -py, -pz, -pd, -c0),
        [z_min, z_max],
    ))
}

// ---------------------------------------------------------------------------
// Metrics Evaluation & Top-Level Multi-Pose Solver with Hold-Out Safety Gates
// ---------------------------------------------------------------------------

/// Evaluate a [`ScannerCalibration`] across a set of captured CBR1 poses (both stereo CMM dots
/// and all 7 blue laser sheets).
pub fn evaluate_calibration_on_poses(
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
) -> CalibrationMetrics {
    evaluate_with_depth(cal, board, poses, |_, _, _, _, _, _| {})
}

fn evaluate_with_depth(
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    depth: impl FnMut(usize, f64, &RigidTransform, &LaserPlane, [f64; 3], [f64; 3]),
) -> CalibrationMetrics {
    evaluate_with_misses(cal, board, poses, depth, |_, _| {})
}

fn evaluate_with_misses(
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    mut depth: impl FnMut(usize, f64, &RigidTransform, &LaserPlane, [f64; 3], [f64; 3]),
    mut miss: impl FnMut(usize, BoardMiss),
) -> CalibrationMetrics {
    let mut all_dot_xy: Vec<[f64; 2]> = Vec::with_capacity(42);
    all_dot_xy.extend_from_slice(&board.points_mm);
    all_dot_xy.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);

    let mut total_dot_obs = 0usize;
    let mut sum_cmm2 = 0.0f64;
    let mut max_cmm = 0.0f64;
    let mut scale_err_sum = 0.0f64;
    let mut scale_cnt = 0usize;
    let mut sum_stereo_reproj2 = 0.0f64;
    let mut sum_model_reproj2 = 0.0f64;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;

    let mut plane_cnt = [0usize; 7];
    let mut plane_off_sum = [0.0f64; 7];
    let mut plane_off2_sum = [0.0f64; 7];
    let mut plane_dz_sum = [0.0f64; 7];
    let mut plane_dz2_sum = [0.0f64; 7];

    let mut next_sample = 0;
    for pose in poses {
        // Flatten original observation indices before any geometry checks.
        let base = next_sample;
        next_sample += pose.laser_obs.len();
        let mut b_xy = Vec::with_capacity(pose.dots.len());
        let mut p_3d = Vec::with_capacity(pose.dots.len());
        let mut valid_dots = Vec::with_capacity(pose.dots.len());

        for d in &pose.dots {
            let r1 = undistort_pixel(
                d.ir1_cal_uv[0],
                d.ir1_cal_uv[1],
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            let r2 = undistort_pixel(
                d.ir2_cal_uv[0],
                d.ir2_cal_uv[1],
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            );
            if let Some((pt, _)) = triangulate_stereo_rays(r1, r2, &cal.ir1_to_ir2)
                && (70.0..=850.0).contains(&pt[2])
            {
                b_xy.push(d.board_mm);
                p_3d.push(pt);
                valid_dots.push((d, pt));
            }
        }
        let Some((bp, scale)) = align_planar_board_to_3d(&b_xy, &p_3d) else {
            continue;
        };
        scale_err_sum += (scale - 1.0) * 180.0;
        scale_cnt += 1;

        let mut z_mean = 0.0;
        for (d, pt) in &valid_dots {
            total_dot_obs += 1;
            z_mean += cal.scanner_forward_distance_mm(*pt);
            let model_p = bp.transform_point([d.board_mm[0], d.board_mm[1], 0.0]);
            let err3 = ((pt[0] - model_p[0]).powi(2)
                + (pt[1] - model_p[1]).powi(2)
                + (pt[2] - model_p[2]).powi(2))
            .sqrt();
            sum_cmm2 += err3 * err3;
            max_cmm = max_cmm.max(err3);

            if let Some((u1, v1)) = project_point(*pt, &cal.ir1_intrinsics, &cal.ir1_distortion) {
                sum_stereo_reproj2 +=
                    (u1 - d.ir1_cal_uv[0]).powi(2) + (v1 - d.ir1_cal_uv[1]).powi(2);
            }
            if let Some((u2, v2)) = project_point(
                cal.ir1_to_ir2.transform_point(*pt),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            ) {
                sum_stereo_reproj2 +=
                    (u2 - d.ir2_cal_uv[0]).powi(2) + (v2 - d.ir2_cal_uv[1]).powi(2);
            }
            if let Some((u1, v1)) =
                project_point(model_p, &cal.ir1_intrinsics, &cal.ir1_distortion)
            {
                sum_model_reproj2 +=
                    (u1 - d.ir1_cal_uv[0]).powi(2) + (v1 - d.ir1_cal_uv[1]).powi(2);
            }
            if let Some((u2, v2)) = project_point(
                cal.ir1_to_ir2.transform_point(model_p),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            ) {
                sum_model_reproj2 +=
                    (u2 - d.ir2_cal_uv[0]).powi(2) + (v2 - d.ir2_cal_uv[1]).powi(2);
            }
        }
        if !valid_dots.is_empty() {
            let zm = z_mean / valid_dots.len() as f64;
            z_min = z_min.min(zm);
            z_max = z_max.max(zm);
        }

        // Laser observations evaluated against the exact CMM glass plane `bp`.
        for (sample, lo) in pose.laser_obs.iter().enumerate() {
            let pidx = lo.plane_index as usize;
            let Some(plane) = cal.laser_planes.iter().find(|p| p.index == lo.plane_index) else {
                continue;
            };
            if pidx >= 7 {
                continue;
            }
            let p_glass = match project_laser_obs_to_board_plane(lo, &bp, cal, &all_dot_xy) {
                Ok(hit) => hit,
                Err(reason) => {
                    miss(base + sample, reason);
                    continue;
                }
            };
            let ray1 = undistort_pixel(
                lo.ir1_cal_uv[0],
                lo.ir1_cal_uv[1],
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            let Some(p_tri) = intersect_ray_plane(ray1, plane) else {
                continue;
            };
            let off = laser_plane_signed_distance_mm(p_glass, plane);
            let dz = p_tri[2] - p_glass[2];
            depth(base + sample, dz, &bp, plane, p_tri, p_glass);
            plane_cnt[pidx] += 1;
            plane_off_sum[pidx] += off;
            plane_off2_sum[pidx] += off * off;
            plane_dz_sum[pidx] += dz;
            plane_dz2_sum[pidx] += dz * dz;
        }
    }

    let n_d = total_dot_obs.max(1) as f64;
    let cmm_rms_3d_mm = if total_dot_obs > 0 {
        (sum_cmm2 / n_d).sqrt()
    } else {
        f64::INFINITY
    };
    let stereo_reproj_rms_px = if total_dot_obs > 0 {
        (sum_stereo_reproj2 / (2.0 * n_d)).sqrt()
    } else {
        f64::INFINITY
    };
    let model_reproj_rms_px = if total_dot_obs > 0 {
        (sum_model_reproj2 / (2.0 * n_d)).sqrt()
    } else {
        f64::INFINITY
    };
    let mean_scale_error_180mm_mm = if scale_cnt > 0 {
        scale_err_sum / scale_cnt as f64
    } else {
        f64::NAN
    };
    let depth_span_mm = if z_min.is_finite() && z_max.is_finite() {
        (z_max - z_min).max(0.0)
    } else {
        0.0
    };

    let mut per_plane = Vec::with_capacity(cal.laser_planes.len());
    let mut total_laser = 0usize;
    let mut total_off2 = 0.0f64;
    let mut total_dz2 = 0.0f64;
    for plane in &cal.laser_planes {
        let p = plane.index as usize;
        if p < 7 && plane_cnt[p] > 0 {
            let c = plane_cnt[p];
            let cf = c as f64;
            total_laser += c;
            total_off2 += plane_off2_sum[p];
            total_dz2 += plane_dz2_sum[p];
            per_plane.push(LaserPlaneHealth {
                plane_index: plane.index,
                sample_count: c,
                mean_signed_offset_mm: plane_off_sum[p] / cf,
                rms_offset_mm: (plane_off2_sum[p] / cf).sqrt(),
                mean_depth_error_mm: plane_dz_sum[p] / cf,
                rms_depth_error_mm: (plane_dz2_sum[p] / cf).sqrt(),
            });
        } else {
            per_plane.push(LaserPlaneHealth {
                plane_index: plane.index,
                ..Default::default()
            });
        }
    }

    let (laser_offset_rms_mm, laser_depth_rms_mm) = if total_laser > 0 {
        let n = total_laser as f64;
        ((total_off2 / n).sqrt(), (total_dz2 / n).sqrt())
    } else {
        (f64::NAN, f64::NAN)
    };

    CalibrationMetrics {
        pose_count: poses.len(),
        total_dot_obs,
        cmm_rms_3d_mm,
        cmm_max_3d_mm: max_cmm,
        mean_scale_error_180mm_mm,
        stereo_reproj_rms_px,
        model_reproj_rms_px,
        depth_span_mm,
        laser_sample_count: total_laser,
        laser_offset_rms_mm,
        laser_depth_rms_mm,
        per_plane,
    }
}

/// Core internal solver used for both full-dataset solve and leave-one-pose-out cross-validation.
fn solve_core(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<(ScannerCalibration, [bool; 7]), String> {
    solve_rays(factory, board, poses, cfg, SheetFit::Primary, &mut TrainingAudit::default())
}

#[derive(Default)]
struct TrainingAudit {
    counts: [[usize; 2]; 7],
    fitted_z_mm: [Option<[f64; 2]>; 7],
}

fn solve_rays(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    mode: SheetFit,
    audit: &mut TrainingAudit,
) -> Result<(ScannerCalibration, [bool; 7]), String> {
    let (solved_stereo, solved_board_poses) =
        optimize_stereo_bundle(poses, factory, cfg.refine_stereo_extrinsics)
            .ok_or_else(|| "Stereo bundle adjustment failed: check initial poses and projections in both cameras".to_string())?;

    let mut calibrated = factory.clone();
    calibrated.ir1_to_ir2 = solved_stereo;

    let mut all_dot_xy: Vec<[f64; 2]> = Vec::with_capacity(42);
    all_dot_xy.extend_from_slice(&board.points_mm);
    all_dot_xy.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);

    // Collect exact 3D glass points per laser plane across all poses using the solved board poses.
    let mut pts_per_plane: [Vec<[f64; 3]>; 7] = Default::default();
    for (pose, bp) in poses.iter().zip(solved_board_poses.iter()) {
        for (sample, lo) in pose.laser_obs.iter().enumerate() {
            let pidx = lo.plane_index as usize;
            if pidx >= 7 || !factory.laser_planes.iter().any(|p| p.index == lo.plane_index)
                || !lo.ir1_cal_uv.iter().chain(&lo.ir2_cal_uv).all(|x| x.is_finite())
            {
                return Err(format!("CBR1 {}: invalid stereo sample {sample} (sheet {pidx})", pose.label));
            }
            if let Ok(p_glass) =
                project_laser_obs_to_board_plane(lo, bp, &calibrated, &all_dot_xy)
            {
                // Recheck the stored label against the solved pose before fitting any sheet.
                // A conflict invalidates the solve, not the original measurement.
                if let Some((expected, _)) = crate::cbr1::unique_glass_sheet(p_glass, &factory.laser_planes)
                    && expected.index != lo.plane_index
                {
                    return Err(format!(
                        "CBR1 {}: sample {sample} tagged sheet {pidx}, glass indicates sheet {}",
                        pose.label, expected.index
                    ));
                }
                pts_per_plane[pidx].push(p_glass);
                audit.counts[pidx][0] += 1;
                if mode == SheetFit::Dual && let Some(q) = validation::second_glass(lo, bp, &calibrated, &all_dot_xy) {
                    pts_per_plane[pidx].push(q);
                    audit.counts[pidx][1] += 1;
                }
            }
        }
    }

    let mut planes_updated = [false; 7];
    for plane in &mut calibrated.laser_planes {
        let pidx = plane.index as usize;
        if pidx < 7
            && audit.counts[pidx][0] >= cfg.min_samples_per_plane.max(40)
            && let Some((fitted, span)) =
                fit_laser_plane_irls(plane.index, plane, &pts_per_plane[pidx], mode)
        {
            *plane = fitted;
            planes_updated[pidx] = true;
            audit.fitted_z_mm[pidx] = Some(span);
        }
    }

    Ok((calibrated, planes_updated))
}

/// Solve a safe, regularized multi-pose CBR1 calibration (stereo extrinsics + 7 blue laser sheets)
/// with hold-out validation and hard physical sanity gates.
pub fn solve_cbr1_calibration(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
) -> Result<CalibrationSolveReport, String> {
    solve_with_groups(factory, board, poses, cfg, CaptureSet::Individual)
}

/// Fit all views, but validate on the same two originals as the nine-view wizard.
/// Repeats of either test position must not enter the validation fit.
pub fn solve_cbr1_augmented(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    groups: &[usize],
) -> Result<CalibrationSolveReport, String> {
    solve_with_groups(factory, board, poses, cfg, CaptureSet::Augmented(groups))
}

/// Fit every frame with its own board pose. Unlike supplemental views, all frames
/// of held positions 4 and 9 are scored, and none enter the validation fit.
/// Supply one-based slots 1..=9 first, then one block of 15 repeats per
/// multi-frame slot. Single-frame retakes have no appended block.
pub fn solve_cbr1_bursts(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    groups: &[usize],
) -> Result<CalibrationSolveReport, String> {
    solve_with_groups(factory, board, poses, cfg, CaptureSet::Bursts(groups))
}

#[derive(Clone, Copy)]
enum CaptureSet<'a> {
    Individual,
    Augmented(&'a [usize]),
    Bursts(&'a [usize]),
}

fn solve_with_groups(
    factory: &ScannerCalibration,
    board: &CalibrationBoard,
    poses: &[CalibrationPoseCapture],
    cfg: &CalibrationSolveConfig,
    captures: CaptureSet<'_>,
) -> Result<CalibrationSolveReport, String> {
    let groups = match captures {
        CaptureSet::Individual => None,
        CaptureSet::Augmented(ids) | CaptureSet::Bursts(ids) => {
            if ids.len() != poses.len()
                || !ids.starts_with(&[1, 2, 3, 4, 5, 6, 7, 8, 9])
                || ids.iter().any(|g| !(1..=9).contains(g))
            {
                return Err("Expected nine ordered CBR1 positions followed by labeled repeats".into());
            }
            if matches!(captures, CaptureSet::Bursts(_)) {
                let mut seen = [false; 9];
                for block in ids[9..].chunks(15) {
                    let slot = block[0] - 1;
                    if seen[slot] || block.len() != 15 || block.iter().any(|&id| id != block[0]) {
                        return Err("Expected one frame or a complete 16-frame burst per CBR1 position".into());
                    }
                    seen[slot] = true;
                }
            }
            Some(ids)
        }
    };
    if poses.len() < 3 {
        return Err(format!(
            "At least 3 distinct poses are required for safe calibration (got {})",
            poses.len()
        ));
    }

    let factory_metrics = evaluate_calibration_on_poses(factory, board, poses);
    let (calibrated, planes_updated) = solve_core(factory, board, poses, cfg)?;
    let calibrated_metrics = evaluate_calibration_on_poses(&calibrated, board, poses);

    // Choose the hold-out indices from the original sequence, not appended views.
    let mut paired = holdout::PairedDepth::default();
    let mut ray_details = Vec::new();
    let (holdout_factory_metrics, holdout_calibrated_metrics) = if poses.len() >= 5 {
        let originals = if groups.is_some() { 9 } else { poses.len() };
        let h1 = originals / 3;
        let h2 = originals - 1;
        let mut train = Vec::with_capacity(poses.len() - 2);
        let mut test = Vec::new();
        let mut test_indices = Vec::new();
        for (i, p) in poses.iter().enumerate() {
            let original = i == h1 || i == h2;
            if original || groups.is_some_and(|g| g[i] == g[h1] || g[i] == g[h2]) {
                if original || matches!(captures, CaptureSet::Bursts(_)) {
                    test_indices.push(i);
                    test.push(p.clone());
                }
            } else {
                train.push(p.clone());
            }
        }
        if let Ok((ho_cal, fitted)) = solve_core(factory, board, &train, cfg) {
            let mut rays = vec![[None; 2]; test.iter().map(|p| p.laser_obs.len()).sum()];
            let mut misses = vec![[None; 2]; rays.len()];
            let [reference, candidate] = [0, 1].map(|j| {
                evaluate_with_misses(
                    [factory, &ho_cal][j],
                    board,
                    &test,
                    |i, dz, _, _, _, _| rays[i][j] = Some(dz),
                    |i, reason| misses[i][j] = Some(reason),
                )
            });
            let indexed = test.iter().zip(test_indices).flat_map(|(p, index)| {
                p.laser_obs.iter().enumerate().map(move |(sample, obs)| (index + 1, sample, obs))
            });
            for (k, ((position, sample, obs), errors)) in indexed.zip(rays).enumerate() {
                let i = obs.plane_index as usize;
                if i < 7 && fitted[i] && planes_updated[i] {
                    paired.observe(i, errors);
                    if ray_details.len() < 16 {
                        let j = match errors.map(|e| e.is_some_and(f64::is_finite)) {
                            [true, false] => 1,
                            [false, true] => 0,
                            _ => continue,
                        };
                        let side = ["factory", "candidate"][j];
                        let reason = misses[k][j].map_or_else(|| "unclassified".into(), |r| format!("{r:?}"));
                        ray_details.push(format!(
                            "Hold-out input={position} sample={sample} plane={i} missing={side}: {reason}"
                        ));
                    }
                }
            }
            (Some(reference), Some(candidate))
        } else {
            (None, None)
        }
    } else {
        (None, None)
    };

    let vec_norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let baseline_factory_mm = vec_norm(factory.ir1_to_ir2.translation);
    let baseline_calibrated_mm = vec_norm(calibrated.ir1_to_ir2.translation);
    let baseline_delta_mm = baseline_calibrated_mm - baseline_factory_mm;
    let stereo_rotation_delta_deg =
        rotation_angle_deg(&factory.ir1_to_ir2.rotation, &calibrated.ir1_to_ir2.rotation);

    // Hard safety gates: protect user from ever activating a bad or overfitted calibration.
    let mut gate_failures = Vec::new();
    let mut warnings = Vec::new();

    if calibrated_metrics.depth_span_mm < cfg.min_depth_span_mm {
        gate_failures.push(format!(
            "Insufficient depth span across poses: {:.1} mm (minimum {:.0} mm required for laser plane geometry)",
            calibrated_metrics.depth_span_mm, cfg.min_depth_span_mm
        ));
    }
    if baseline_delta_mm.abs() > cfg.max_baseline_delta_mm {
        gate_failures.push(format!(
            "Stereo baseline shifted by {:+.3} mm (limit ±{:.1} mm)",
            baseline_delta_mm, cfg.max_baseline_delta_mm
        ));
    }
    if !stereo_rotation_delta_deg.is_finite() || !cfg.max_stereo_rotation_deg.is_finite() {
        gate_failures.push("Invalid stereo rotation or rotation limit".to_string());
    } else if stereo_rotation_delta_deg > cfg.max_stereo_rotation_deg {
        gate_failures.push(format!(
            "Stereo rotation shifted by {:.3}° (limit {:.1}°)",
            stereo_rotation_delta_deg, cfg.max_stereo_rotation_deg
        ));
    }
    if cfg.refine_stereo_extrinsics {
        if !calibrated_metrics.cmm_rms_3d_mm.is_finite()
            || calibrated_metrics.cmm_rms_3d_mm
                > cfg.max_cmm_rms_mm.max(factory_metrics.cmm_rms_3d_mm + 0.005)
        {
            gate_failures.push(format!(
                "Post-calibration 3D CMM RMS {:.4} mm exceeds {:.3} mm limit",
                calibrated_metrics.cmm_rms_3d_mm,
                cfg.max_cmm_rms_mm.max(factory_metrics.cmm_rms_3d_mm + 0.005)
            ));
        }
        if !calibrated_metrics.stereo_reproj_rms_px.is_finite()
            || calibrated_metrics.stereo_reproj_rms_px > cfg.max_reproj_rms_px
        {
            gate_failures.push(format!(
                "Post-calibration stereo reprojection RMS {:.3} px exceeds {:.2} px limit",
                calibrated_metrics.stereo_reproj_rms_px, cfg.max_reproj_rms_px
            ));
        }
    } else if !calibrated_metrics.cmm_rms_3d_mm.is_finite()
        || calibrated_metrics.cmm_rms_3d_mm > 0.20
    {
        gate_failures.push(format!(
            "Board tracking 3D CMM RMS {:.4} mm is too noisy (> 0.20 mm) for reliable laser fitting",
            calibrated_metrics.cmm_rms_3d_mm
        ));
    }
    if factory_metrics.laser_depth_rms_mm.is_finite()
        && calibrated_metrics.laser_depth_rms_mm.is_finite()
        && calibrated_metrics.laser_depth_rms_mm > factory_metrics.laser_depth_rms_mm + 0.015
    {
        gate_failures.push(format!(
            "Calibrated laser depth RMS ({:.4} mm) is worse than factory ({:.4} mm)",
            calibrated_metrics.laser_depth_rms_mm, factory_metrics.laser_depth_rms_mm
        ));
    }
    // Factory fallback in a training fold is not evidence for a fitted laser sheet.
    if poses.len() >= 5 && planes_updated.iter().any(|&v| v) {
        if let Some([a, b]) = paired.rms() {
            if !a.is_finite() || !b.is_finite() || b > a + 0.025 {
                gate_failures.push(format!(
                    "Hold-out laser paired depth RMS: {b:.4} mm vs factory {a:.4} mm"
                ));
            }
        }
        if paired.unpaired != [0, 0] {
            warnings.push(format!(
                "Hold-out laser rays: {} paired, {} factory only, {} calibration only",
                paired.counts.iter().sum::<usize>(), paired.unpaired[0], paired.unpaired[1]
            ));
            warnings.extend(ray_details);
        }
        let missing: Vec<_> = (0..7)
            .filter(|&i| planes_updated[i] && paired.counts[i] == 0)
            .collect();
        if !missing.is_empty() {
            let message = format!(
                "Hold-out laser: no training fit or depth comparison for plane indices {missing:?}"
            );
            if missing.len() == planes_updated.iter().filter(|&&v| v).count() {
                gate_failures.push(message);
            } else {
                warnings.push(message);
            }
        }
    }
    if let (Some(hf), Some(hc)) = (&holdout_factory_metrics, &holdout_calibrated_metrics) {
        if cfg.refine_stereo_extrinsics && hc.cmm_rms_3d_mm > hf.cmm_rms_3d_mm + 0.025 {
            gate_failures.push(format!(
                "Hold-out 3D CMM RMS {:.4} mm degraded vs factory {:.4} mm (overfitting)",
                hc.cmm_rms_3d_mm, hf.cmm_rms_3d_mm
            ));
        }
        if hf.laser_depth_rms_mm.is_finite()
            && hc.laser_depth_rms_mm.is_finite()
            && hc.laser_depth_rms_mm > hf.laser_depth_rms_mm + 0.025
        {
            gate_failures.push(format!(
                "Hold-out laser depth RMS ({:.4} mm) degraded vs factory ({:.4} mm)",
                hc.laser_depth_rms_mm, hf.laser_depth_rms_mm
            ));
        }
    }

    let updated_count = planes_updated.iter().filter(|&&u| u).count();
    if updated_count < calibrated.laser_planes.len() {
        warnings.push(format!(
            "Only {updated_count}/{} laser planes had sufficient samples (remaining kept at factory)",
            calibrated.laser_planes.len()
        ));
    }

    let safety_passed = gate_failures.is_empty();
    Ok(CalibrationSolveReport {
        calibrated,
        factory_metrics,
        calibrated_metrics,
        holdout_factory_metrics,
        holdout_calibrated_metrics,
        baseline_factory_mm,
        baseline_calibrated_mm,
        baseline_delta_mm,
        stereo_rotation_delta_deg,
        planes_updated,
        safety_passed,
        gate_failures,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BrownDistortion, CameraIntrinsics, ImuCalibration, StereoFrameMapping};

    const REAL_USER_CBR1_QR: &str = "0.0015 -0.0011 29.8583 0.3203 59.6918 0.3515 90.0870 0.1911 \
        120.1413 0.3471 149.8853 0.2848 180.0549 -0.0017 -0.0506 30.1062 29.7969 30.0952 59.9041 \
        30.5351 89.7480 30.4603 119.7527 30.4803 149.9556 30.4469 179.8885 30.3298 -0.2573 60.0984 \
        29.8822 60.0929 59.7539 60.4967 149.8162 60.3173 179.8034 60.3293 -0.2294 90.0607 29.7838 \
        90.1085 89.5797 90.3570 149.7637 90.3964 179.6860 90.2114 -0.4932 120.2895 29.8295 120.2266 \
        59.5046 120.3382 89.5017 120.4663 119.5456 120.4237 149.6536 120.3937 179.8851 120.3313 \
        -0.4020 150.3630 29.6200 150.4515 59.5837 150.5426 89.5495 150.4883 119.6548 150.4133 \
        149.6897 150.4757 179.6788 150.3292 -138.3585 -138.3946 -138.4095 -138.3802 BCDH741002Y";

    fn ground_truth_raptor_cal() -> ScannerCalibration {
        let k1 = CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2095.0,
            fy: 2095.0,
            cx: 972.0,
            cy: 608.0,
        };
        let k2 = CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2092.0,
            fy: 2092.0,
            cx: 952.0,
            cy: 598.0,
        };
        let d = BrownDistortion {
            k1: -0.075,
            k2: 0.032,
            p1: 0.0003,
            p2: -0.0002,
            ..Default::default()
        };
        let th = 18.0_f64.to_radians();
        let (s, c) = th.sin_cos();
        let half = 9.0_f64.to_radians();
        let o2 = [131.27 * half.cos(), 0.0, 131.27 * half.sin()];
        let r = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]];
        let t = [
            -(r[0][0] * o2[0] + r[0][2] * o2[2]),
            0.0,
            -(r[2][0] * o2[0] + r[2][2] * o2[2]),
        ];
        let laser_planes: Vec<LaserPlane> = (0..7u8)
            .map(|p| {
                let pz = -0.34 + (p as f64) * 0.065;
                LaserPlane::with_curvature(p, 1.0, -0.004, -pz, -66.5, -1.2e-5)
            })
            .collect();
        ScannerCalibration {
            ir1_intrinsics: k1,
            ir1_distortion: d,
            ir2_intrinsics: k2,
            ir2_distortion: d,
            rgb_intrinsics: k1,
            rgb_distortion: BrownDistortion::default(),
            ir1_to_ir2: RigidTransform {
                rotation: r,
                translation: t,
            },
            ir1_to_rgb: RigidTransform::default(),
            laser_planes,
            imu: ImuCalibration::default(),
            frame_mapping: StereoFrameMapping {
                swap_cameras: true,
                flip_x: true,
            },
        }
    }

    #[test]
    fn rotation_gate_sees_small_and_borderline_changes() {
        let base = centered_pose(9., 7., 4., 300.).rotation;
        for angle in [0.001, 1.5001, 179.999] {
            let delta = centered_pose(0., 0., angle, 300.).rotation;
            let changed = mat3_mul(&delta, &base).map(|row| row.map(|x| x * 1.000001));
            let measured = rotation_angle_deg(&base, &changed);
            assert!((measured - angle).abs() < 1e-9, "{angle} -> {measured}");
        }
        assert!(!rotation_angle_deg(&base, &[[0.; 3]; 3]).is_finite());
    }

    fn centered_pose(rx_deg: f64, ry_deg: f64, rz_deg: f64, z_mm: f64) -> RigidTransform {
        let (sx, cx) = rx_deg.to_radians().sin_cos();
        let (sy, cy) = ry_deg.to_radians().sin_cos();
        let (sz, cz) = rz_deg.to_radians().sin_cos();
        let rx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
        let ry = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];
        let rz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];
        let r = mat3_mul(&rz, &mat3_mul(&ry, &rx));
        let c_rot = mat3_vec(&r, [90.0, 75.0, 0.0]);
        RigidTransform {
            rotation: r,
            translation: [55.0 - c_rot[0], -c_rot[1], z_mm - c_rot[2]],
        }
    }

    fn synthesize_pose(
        label: &str,
        true_cal: &ScannerCalibration,
        board: &CalibrationBoard,
        bp: &RigidTransform,
        seed: u64,
    ) -> CalibrationPoseCapture {
        // Deterministic tiny LCG noise (~0.03 px) simulating sub-pixel centroid jitter.
        let mut rng = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let mut jitter = || -> f64 {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u = ((rng >> 33) as f64) / (u32::MAX as f64) - 0.5;
            u * 0.06
        };

        let mut dots = Vec::new();
        for (idx, &xy) in board.points_mm.iter().enumerate() {
            let p1 = bp.transform_point([xy[0], xy[1], 0.0]);
            let Some((u1, v1)) =
                project_point(p1, &true_cal.ir1_intrinsics, &true_cal.ir1_distortion)
            else {
                continue;
            };
            let Some((u2, v2)) = project_point(
                true_cal.ir1_to_ir2.transform_point(p1),
                &true_cal.ir2_intrinsics,
                &true_cal.ir2_distortion,
            ) else {
                continue;
            };
            if (10.0..1910.0).contains(&u1)
                && (10.0..1190.0).contains(&v1)
                && (10.0..1910.0).contains(&u2)
                && (10.0..1190.0).contains(&v2)
            {
                dots.push(PoseDotObservation {
                    dot_index: idx,
                    board_mm: xy,
                    ir1_cal_uv: [u1 + jitter(), v1 + jitter()],
                    ir2_cal_uv: [u2 + jitter(), v2 + jitter()],
                });
            }
        }

        let mut all_dot_xy: Vec<[f64; 2]> = Vec::with_capacity(42);
        all_dot_xy.extend_from_slice(&board.points_mm);
        all_dot_xy.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);

        // Synthesize 7 laser lines intersecting the true glass plane across Y = 5..145 mm.
        let mut laser_obs = Vec::new();
        let rx = [bp.rotation[0][0], bp.rotation[1][0], bp.rotation[2][0]];
        for sy in 0..36 {
            let yb = 6.0 + (sy as f64) * 4.0;
            let p0 = bp.transform_point([0.0, yb, 0.0]);
            for plane in &true_cal.laser_planes {
                let mut xb = 90.0;
                let mut ok = true;
                for _ in 0..5 {
                    let p = [
                        p0[0] + xb * rx[0],
                        p0[1] + xb * rx[1],
                        p0[2] + xb * rx[2],
                    ];
                    let f = laser_plane_signed_distance_mm(p, plane);
                    let df = plane.a * rx[0]
                        + (plane.b + 2.0 * plane.cy2 * p[1]) * rx[1]
                        + plane.c * rx[2];
                    if df.abs() < 1e-8 {
                        ok = false;
                        break;
                    }
                    xb -= f / df;
                }
                if !ok || !(0.0..=180.0).contains(&xb) {
                    continue;
                }
                if all_dot_xy
                    .iter()
                    .any(|d| (xb - d[0]).powi(2) + (yb - d[1]).powi(2) < 8.0 * 8.0)
                {
                    continue;
                }
                let p_ir1 = [
                    p0[0] + xb * rx[0],
                    p0[1] + xb * rx[1],
                    p0[2] + xb * rx[2],
                ];
                if let Some((u1, v1)) =
                    project_point(p_ir1, &true_cal.ir1_intrinsics, &true_cal.ir1_distortion)
                    && let Some((u2, v2)) = project_point(
                        true_cal.ir1_to_ir2.transform_point(p_ir1),
                        &true_cal.ir2_intrinsics,
                        &true_cal.ir2_distortion,
                    )
                    && (10.0..1910.0).contains(&u1)
                    && (10.0..1190.0).contains(&v1)
                    && (10.0..1910.0).contains(&u2)
                    && (10.0..1190.0).contains(&v2)
                {
                    laser_obs.push(PoseLaserObservation {
                        plane_index: plane.index,
                        ir1_cal_uv: [u1 + jitter(), v1 + jitter()],
                        ir2_cal_uv: [u2 + jitter(), v2 + jitter()],
                    });
                }
            }
        }

        CalibrationPoseCapture {
            label: label.to_string(),
            dots,
            laser_obs,
            mean_accel_g: None,
        }
    }

    #[test]
    fn depth_response_includes_changing_disparity_correction() {
        let mut c = ground_truth_raptor_cal();
        c.ir1_distortion = BrownDistortion::default();
        c.ir2_distortion = BrownDistortion::default();
        c.ir1_to_ir2 = RigidTransform::default();
        c.ir1_to_ir2.translation = [-100., 0., 0.];
        let z = 300.;
        let obs = PoseLaserObservation {
            plane_index: 0,
            ir1_cal_uv: [c.ir1_intrinsics.cx, c.ir1_intrinsics.cy],
            ir2_cal_uv: [c.ir2_intrinsics.cx - 100. * c.ir2_intrinsics.fx / z, c.ir2_intrinsics.cy],
        };
        // Rectified: corrected depth Z²/(Z+k), k = scale/(B*f2).
        let k = 30.;
        let scale = k * 100. * c.ir2_intrinsics.fx;
        let factor = z * (z + 2. * k) / (z + k).powi(2);
        for swap in [false, true] {
            for flip in [false, true] {
                c.frame_mapping.swap_cameras = swap;
                c.frame_mapping.flip_x = flip;
                let a = validation::column_response(&c, [0., 0., 1.], &obs).unwrap();
                let b = validation::depth_response(&c, [0., 0., 1.], &obs, scale, 1e-4).unwrap();
                for i in 0..2 {
                    assert!((b[i][1] - factor * a[i][1]).abs() < 1e-6);
                }
            }
        }
        assert!(validation::depth_response(&c, [0., 0., 1.], &obs, scale, 0.).is_none());
    }

    #[test]
    fn stereo_column_sensitivity_matches_rectified_depth_and_raw_mapping() {
        let mut c = ground_truth_raptor_cal();
        c.ir1_distortion = BrownDistortion::default();
        c.ir2_distortion = BrownDistortion::default();
        c.ir1_to_ir2 = RigidTransform::default();
        c.ir1_to_ir2.translation = [-100., 0., 0.];
        for depth in [200., 400.] {
            let mut obs = PoseLaserObservation {
                plane_index: 0,
                ir1_cal_uv: [c.ir1_intrinsics.cx, c.ir1_intrinsics.cy],
                ir2_cal_uv: [c.ir2_intrinsics.cx - 100. * c.ir2_intrinsics.fx / depth, c.ir2_intrinsics.cy],
            };
            for swap in [false, true] {
                for flip in [false, true] {
                    c.frame_mapping.swap_cameras = swap;
                    c.frame_mapping.flip_x = flip;
                    let mut expected = [-1. / c.ir1_intrinsics.fx, 1. / c.ir2_intrinsics.fx];
                    if swap { expected.swap(0, 1); }
                    let j = validation::column_response(&c, [0., 0., -1.], &obs).unwrap();
                    for ([z, normal], slope) in j.into_iter().zip(expected) {
                        let dz = slope * depth * depth / 100. * if flip { -1. } else { 1. };
                        assert!((z - dz).abs() < 1e-6 && (normal + dz).abs() < 1e-6);
                    }
                }
            }
            obs.ir2_cal_uv[0] = c.ir2_intrinsics.cx;
            assert!(validation::column_response(&c, [0., 0., 1.], &obs).is_none());
        }
    }

    #[test]
    fn offset_stereo_recovers_depth_without_using_the_laser_sheet() {
        let mut c = ground_truth_raptor_cal();
        c.laser_planes.clear();
        let p = [10., 13., 300.];
        let (x, y) = project_point(p, &c.ir1_intrinsics, &c.ir1_distortion).unwrap();
        let (u, v) = project_point(
            c.ir1_to_ir2.transform_point(p),
            &c.ir2_intrinsics,
            &c.ir2_distortion,
        )
        .unwrap();
        let obs = PoseLaserObservation {
            plane_index: 0,
            ir1_cal_uv: [x, y],
            ir2_cal_uv: [u + 0.4, v],
        };
        let (mid, gap) = validation::stereo_midpoint(&c, &obs, 0.4).unwrap();
        assert!((mid[2] - 300.).abs() < 1e-5 && gap < 1e-6);
        assert!((validation::stereo_midpoint(&c, &obs, 0.).unwrap().0[2] - 300.).abs() > 0.01);
        assert!(validation::stereo_midpoint(&c, &obs, f64::NAN).is_none());
    }

    #[test]
    fn epipolar_segment_recovers_fractional_row_without_extrapolation() {
        let c = ground_truth_raptor_cal();
        let p = [10., 13., 300.];
        let (x, y) = project_point(p, &c.ir1_intrinsics, &c.ir1_distortion).unwrap();
        let (u, v) = project_point(
            c.ir1_to_ir2.transform_point(p), &c.ir2_intrinsics, &c.ir2_distortion,
        ).unwrap();
        let stripe = |dy: f64| [u + 0.3 * dy, v + dy];
        let hit = |a, b| validation::epipolar_segment(&c, [x, y], stripe(a), stripe(b));
        for (a, b) in [(-0.25, 0.75), (0.75, -0.25)] {
            let (mid, skew) = hit(a, b).unwrap();
            assert!((mid[2] - p[2]).abs() < 1e-5 && skew < 1e-6);
        }
        assert!(hit(0.25, 1.25).is_none());
        assert!(hit(0., 0.).is_none());
        assert!(hit(f64::NAN, 1.).is_none());
    }

    #[test]
    fn spatial_support_uses_gated_glass_hits_from_other_poses_on_same_sheet() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let make = |z| synthesize_pose("view", &cal, &board, &centered_pose(0., 0., 0., z), 1);
        let mut target = make(300.);
        let mut skipped = target.clone();
        skipped.dots.clear();
        let mut near = make(270.);
        let mut far = make(330.);
        for p in [&mut near, &mut far] {
            p.laser_obs.retain(|o| o.plane_index == 3);
        }
        let mut miss = near.laser_obs[0];
        miss.ir2_cal_uv[0] += 12.;
        target.laser_obs.insert(0, miss);
        let poses = [near, skipped, target, far];
        let rows = coverage::spatial_support(&cal, &poses, &board).unwrap();
        assert_eq!(rows.len(), poses.len());
        for (row, pose) in rows.iter().zip(&poses) {
            assert_eq!(row.len(), pose.laser_obs.len());
        }
        assert!(rows[1].iter().all(Option::is_none));
        assert_eq!(rows[2][0], None);
        assert!(rows[2].contains(&Some(true)));
        assert!(rows[0].contains(&Some(false)));
        for (hit, obs) in rows[2].iter().zip(&poses[2].laser_obs) {
            if obs.plane_index != 3 {
                assert_eq!(*hit, None);
            }
        }
    }

    #[test]
    fn laser_holdout_reports_stereo_miss_at_original_index() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let mut pose = synthesize_pose("test", &cal, &board, &centered_pose(0., -9., 0., 280.), 1);
        let mut ids = Vec::new();
        evaluate_with_depth(&cal, &board, std::slice::from_ref(&pose), |i, _, _, _, _, _| ids.push(i));
        let id = ids[0];
        let target = pose.laser_obs.len() + id;
        let original = pose.clone();
        pose.laser_obs[id].ir2_cal_uv[0] += 12.;
        let mut misses = Vec::new();
        evaluate_with_misses(
            &cal, &board, &[original, pose],
            |i, _, _, _, _, _| assert_ne!(i, target),
            |i, reason| misses.push((i, reason)),
        );
        assert!(!misses.iter().any(|&(i, _)| i == id));
        assert!(misses.iter().any(|&(i, reason)| i == target
            && matches!(reason, BoardMiss::Stereo { distance_px } if distance_px > 8.)));
    }

    #[test]
    fn laser_holdout_preserves_indices_across_skipped_views() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let pose = synthesize_pose("test", &cal, &board, &centered_pose(0., -9., 0., 280.), 1);
        let n = pose.laser_obs.len();
        let mut skipped = pose.clone();
        skipped.dots.clear();
        let mut ids = Vec::new();
        let m = evaluate_with_depth(&cal, &board, &[pose.clone(), skipped, pose],
            |i, _, _, _, _, _| ids.push(i));
        assert_eq!(ids.len(), m.laser_sample_count);
        assert!(!ids.is_empty());
        let (first, last) = ids.split_at(ids.len() / 2);
        assert!(first.iter().zip(last).all(|(&a, &b)| b == a + 2 * n));
    }

    #[test]
    fn training_does_not_silently_fit_wrong_laser_ids_or_missing_stereo() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let mut poses: Vec<_> = [200., 230., 260., 290., 320., 350.]
            .into_iter()
            .enumerate()
            .map(|(i, z)| {
                synthesize_pose(
                    "test",
                    &cal,
                    &board,
                    &centered_pose(0., -9., 0., z),
                    i as u64,
                )
            })
            .collect();
        let solve = |p: &[CalibrationPoseCapture]| {
            solve_core(&cal, &board, p, &CalibrationSolveConfig::default())
        };
        assert!(solve(&poses).is_ok());
        let id = poses[0].laser_obs[0].plane_index;
        poses[0].laser_obs[0].plane_index = (id + 1) % 7;
        assert!(solve(&poses).is_err(), "mislabeled sheet entered fit");
        poses[0].laser_obs[0].plane_index = id;
        poses[0].laser_obs[0].ir2_cal_uv[0] = f64::NAN;
        assert!(solve(&poses).is_err(), "missing stereo entered fit");
    }

    fn burst_poses(
        groups: &[usize],
        cal: &ScannerCalibration,
        board: &CalibrationBoard,
    ) -> Vec<CalibrationPoseCapture> {
        groups.iter().enumerate().map(|(i, &slot)| {
            let pose = centered_pose(0., -9., 0., 184. + 16. * slot as f64);
            synthesize_pose("burst", cal, board, &pose, i as u64)
        }).collect()
    }

    #[test]
    fn bursts_fit_all_frames_but_validate_entire_unseen_positions() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let cfg = CalibrationSolveConfig::default();
        let groups: Vec<_> = (1..=9)
            .chain((1..=9).flat_map(|slot| std::iter::repeat_n(slot, 15)))
            .collect();
        let poses = burst_poses(&groups, &cal, &board);
        let mut held = Vec::new();
        let mut train = Vec::new();
        for (pose, &slot) in poses.iter().zip(&groups) {
            if matches!(slot, 4 | 9) {
                held.push(pose.clone());
            } else {
                train.push(pose.clone());
            }
        }
        let fit = solve_cbr1_bursts(&cal, &board, &poses, &cfg, &groups).unwrap();
        assert_eq!(fit.calibrated_metrics.pose_count, 144);
        assert_eq!(fit.holdout_calibrated_metrics.as_ref().unwrap().pose_count, 32);
        assert_eq!(train.len(), 112);
        let (independent, _) = solve_core(&cal, &board, &train, &cfg).unwrap();
        assert_eq!(fit.holdout_factory_metrics.unwrap(), evaluate_calibration_on_poses(&cal, &board, &held));
        assert_eq!(fit.holdout_calibrated_metrics.unwrap(), evaluate_calibration_on_poses(&independent, &board, &held));
        assert_eq!(fit.calibrated, solve_core(&cal, &board, &poses, &cfg).unwrap().0);
    }

    #[test]
    fn bursts_allow_single_frame_retakes_but_reject_partial_or_misgrouped_slots() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let cfg = CalibrationSolveConfig { min_depth_span_mm: 500., ..Default::default() };
        let mut groups: Vec<_> = (1..=9).chain([4; 15]).chain([6; 15]).collect();
        let poses = burst_poses(&groups, &cal, &board);
        let fit = solve_cbr1_bursts(&cal, &board, &poses, &cfg, &groups).unwrap();
        assert_eq!(fit.holdout_calibrated_metrics.unwrap().pose_count, 17);
        assert!(!fit.safety_passed);
        assert!(fit.gate_failures.iter().any(|g| g.contains("depth span")));
        assert!(solve_cbr1_bursts(&cal, &board, &poses[..38], &cfg, &groups[..38]).is_err());
        groups.swap(9, 24);
        assert!(solve_cbr1_bursts(&cal, &board, &poses, &cfg, &groups).is_err());
    }

    #[test]
    fn bursts_pair_laser_rays_even_if_only_last_held_frame_has_samples() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let cfg = CalibrationSolveConfig::default();
        let groups: Vec<_> = (1..=9).chain([9; 15]).collect();
        let mut poses = burst_poses(&groups, &cal, &board);
        for i in [3].into_iter().chain(8..23) {
            poses[i].laser_obs.clear();
        }
        let fit = solve_cbr1_bursts(&cal, &board, &poses, &cfg, &groups).unwrap();
        assert!(fit.planes_updated.iter().any(|&v| v));
        assert!(fit.safety_passed, "{:?}", fit.gate_failures);
        poses.last_mut().unwrap().laser_obs.clear();
        let empty = solve_cbr1_bursts(&cal, &board, &poses, &cfg, &groups).unwrap();
        assert!(!empty.safety_passed);
        assert!(empty.gate_failures.iter().any(|g| g.contains("Hold-out laser")));
    }

    #[test]
    fn grouped_spatial_support_excludes_nonadjacent_repeats() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let mut poses = burst_poses(&[1, 4, 8], &cal, &board);
        let baseline = coverage::spatial_support(&cal, &poses, &board).unwrap();
        assert!(baseline[0].contains(&Some(false)));
        poses.push(poses[0].clone());
        let grouped = |ids: &[usize]| coverage::grouped_spatial_support(&cal, &poses, &board, ids);
        let rows = grouped(&[1, 4, 8, 1]).unwrap();
        assert_eq!(&rows[..3], baseline);
        assert_eq!(rows[3], baseline[0]);
        assert!(grouped(&[1, 4, 8]).is_err());
    }

    #[test]
    fn augmented_validation_excludes_repeats_of_both_test_positions() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let cfg = CalibrationSolveConfig::default();
        let poses: Vec<_> = (0..11)
            .map(|i| {
                let pose = centered_pose(0., -9., 0., 200. + 16. * i as f64);
                synthesize_pose("test", &cal, &board, &pose, i)
            })
            .collect();
        let base = solve_cbr1_calibration(&cal, &board, &poses[..9], &cfg).unwrap();
        let groups = [1, 2, 3, 4, 5, 6, 7, 8, 9, 4, 9];
        let fit = solve_cbr1_augmented(&cal, &board, &poses, &cfg, &groups).unwrap();
        assert!(base.holdout_calibrated_metrics.is_some());
        assert_eq!(fit.holdout_calibrated_metrics, base.holdout_calibrated_metrics);
        assert_eq!(fit.calibrated_metrics.pose_count, 11);
        assert_ne!(fit.calibrated, base.calibrated);
        assert!(solve_cbr1_augmented(&cal, &board, &poses, &cfg, &groups[..9]).is_err());
    }

    #[test]
    fn laser_holdout_needs_fitted_planes_and_test_measurements() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let poses: Vec<_> = [200., 230., 260., 290., 320., 350.]
            .into_iter()
            .enumerate()
            .map(|(i, z)| {
                synthesize_pose("test", &cal, &board, &centered_pose(0., -9., 0., z), i as u64)
            })
            .collect();
        let solve = |p: &[CalibrationPoseCapture]| {
            solve_cbr1_calibration(&cal, &board, p, &CalibrationSolveConfig::default()).unwrap()
        };
        let control = solve(&poses);
        assert!(control.safety_passed, "{:?}", control.gate_failures);
        let mut partial = poses.clone();
        for i in [2, 5] {
            partial[i].laser_obs.retain(|d| d.plane_index != 3);
        }
        let partial = solve(&partial);
        assert!(partial.safety_passed && partial.planes_updated[3]);
        assert!(partial.warnings.iter().any(|w| w.contains("indices [3]")));
        for remove_test in [true, false] {
            let mut incomplete = poses.clone();
            for (i, pose) in incomplete.iter_mut().enumerate() {
                if matches!(i, 2 | 5) == remove_test {
                    pose.laser_obs.clear();
                }
            }
            let report = solve(&incomplete);
            assert!(report.planes_updated.iter().any(|&v| v));
            assert!(!report.safety_passed, "missing test data: {remove_test}");
            assert!(report.gate_failures.iter().any(|s| s.contains("Hold-out laser")));
        }
    }

    #[test]
    fn bundle_requires_both_projections_for_every_observation() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = ground_truth_raptor_cal();
        let bp = centered_pose(1., -9., 3., 280.);
        let mut poses = [synthesize_pose("test", &cal, &board, &bp, 17)];
        let tf = cal.ir1_to_ir2;
        let valid = stereo_ba_cost(&poses, &[bp], &tf, &cal);
        assert!(valid.is_finite() && valid > 0.);
        let mut behind = bp;
        behind.translation[2] = -280.;
        let mut wrong = tf;
        wrong.translation[2] = -600.;
        let both = stereo_ba_cost(&poses, &[behind], &tf, &cal);
        let second = stereo_ba_cost(&poses, &[bp], &wrong, &cal);
        assert!(both.is_infinite() && second.is_infinite(), "{valid} {both} {second}");
        assert!(stereo_ba_cost(&poses, &[], &tf, &cal).is_infinite());
        poses[0].dots[0].ir2_cal_uv[1] = f64::NAN;
        assert!(optimize_stereo_bundle(&poses, &cal, true).is_none());
    }

    #[test]
    fn recovers_perturbed_stereo_and_all_7_laser_planes_with_holdout_validation() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let true_cal = ground_truth_raptor_cal();

        // Build 9 realistic calibration poses (5 distances + 4 tilted).
        let specs = [
            ("Flat 190", 2.0, -9.0, 1.0, 195.0),
            ("Flat 235", -1.0, -8.0, -2.0, 235.0),
            ("Flat 280", 1.0, -9.0, 3.0, 280.0),
            ("Flat 330", -2.0, -10.0, 0.0, 330.0),
            ("Flat 385", 1.0, -9.0, -1.0, 385.0),
            ("Tilt Left", 0.0, -26.0, 2.0, 285.0),
            ("Tilt Right", 0.0, 10.0, -2.0, 285.0),
            ("Tilt Up", 18.0, -9.0, 1.0, 290.0),
            ("Tilt Down", -18.0, -9.0, -1.0, 290.0),
        ];
        let poses: Vec<CalibrationPoseCapture> = specs
            .iter()
            .enumerate()
            .map(|(i, &(lbl, rx, ry, rz, z))| {
                synthesize_pose(
                    lbl,
                    &true_cal,
                    &board,
                    &centered_pose(rx, ry, rz, z),
                    i as u64 + 17,
                )
            })
            .collect();

        // Corrupt factory calibration: +0.65 mm baseline error, 0.35° stereo rotation error,
        // and systematic 0.40 mm fan drift across all 7 blue laser sheets!
        let mut drifted_factory = true_cal.clone();
        drifted_factory.ir1_to_ir2 = perturb_rigid_left(
            &true_cal.ir1_to_ir2,
            &[
                0.20_f64.to_radians(),
                -0.25_f64.to_radians(),
                0.15_f64.to_radians(),
                -0.65,
                0.18,
                -0.22,
            ],
        );
        for (p, plane) in drifted_factory.laser_planes.iter_mut().enumerate() {
            let drift_mm = -0.14 + (p as f64) * 0.045;
            plane.d += drift_mm;
            plane.c += 0.0005 * ((p as f64) - 3.0);
        }

        let folds = validate_cbr1_lengths(
            &drifted_factory,
            &board,
            &poses,
            &CalibrationSolveConfig::default(),
        )
        .unwrap();
        assert_eq!(folds.len(), poses.len());
        let mut repeated = poses.clone();
        let mut retake = poses[0].clone();
        for obs in &mut retake.laser_obs {
            obs.ir1_cal_uv[0] += 0.125;
        }
        repeated.push(retake);
        let mut ids: Vec<_> = (0..poses.len()).collect();
        let grouped = |groups: &[usize]| {
            validate_cbr1_grouped_lengths(
                &drifted_factory,
                &board,
                &repeated,
                &CalibrationSolveConfig::default(),
                groups,
            )
        };
        assert!(grouped(&ids).is_err());
        assert!(grouped(&vec![0; repeated.len()]).is_err());
        ids.push(0);
        let audit = grouped(&ids).unwrap();
        assert_eq!(audit.len(), repeated.len());
        assert_eq!(audit[0].depth_errors, folds[0].depth_errors);
        assert_eq!(audit[0].training_rays, audit.last().unwrap().training_rays);
        assert_ne!(audit[0].depth_errors, audit.last().unwrap().depth_errors);
        // An artificial shift on the held-out pose must not enter its estimate.
        let mut shifted = poses.clone();
        for (i, pose) in shifted.iter_mut().enumerate() {
            for obs in &mut pose.laser_obs {
                obs.ir2_cal_uv[0] += if i == 0 { -0.5 } else { 0.25 };
            }
        }
        let shifted = validate_cbr1_lengths(
            &drifted_factory, &board, &shifted, &CalibrationSolveConfig::default(),
        ).unwrap();
        let delta = shifted[0].secondary_bias_px.unwrap() - folds[0].secondary_bias_px.unwrap();
        assert!((delta - 0.25).abs() < 1e-6, "training shift {delta}");
        let mut poisoned = poses.clone();
        for obs in &mut poisoned[0].laser_obs {
            obs.ir2_cal_uv[0] += 0.6;
        }
        let check = validate_cbr1_lengths(
            &drifted_factory, &board, &poisoned, &CalibrationSolveConfig::default(),
        ).unwrap();
        let scale = folds[0].secondary_scale_px_mm2.unwrap();
        assert_eq!(check[0].secondary_scale_px_mm2, Some(scale));
        assert_ne!(shifted[0].secondary_scale_px_mm2, Some(scale));
        let obs = &poses[0].laser_obs[0];
        let [_, _, z, offset] = folds[0].depth_stereo_control(obs).unwrap();
        assert!((offset * z * z - scale).abs() < 1e-8);
        let dual = validate_cbr1_dual_lengths(
            &drifted_factory, &board, &poses, &CalibrationSolveConfig::default(),
        ).unwrap();
        for (one, two) in folds.iter().zip(&dual) {
            assert_eq!(one.stereo_control, two.stereo_control);
            assert_eq!(one.stereo_control.len(), poses[one.index].laser_obs.len());
            assert!(one.stereo_control.iter().flatten().any(|[z, gap]| {
                z.abs() < 0.05 && (0.0..0.05).contains(gap)
            }));
            assert_eq!(one.rms_mm, two.rms_mm);
            assert!(two.training_rays.iter().all(|&[a,b]| b > 0 && b <= a));
            assert!(two.laser_planes_updated.iter().all(|&v| v));
            assert_ne!(one.depth_errors, two.depth_errors);
            assert!(two.laser_depth_mm[1].unwrap() < 0.05);
        }
        for (i, f) in folds.iter().enumerate() {
            assert_eq!(f.index, i);
            for span in f.fitted_z_mm {
                let [lo, hi] = span.unwrap();
                assert!(lo < hi);
                if i == 0 {
                    assert!(lo > 210., "nearest pose leaked into training: {lo}");
                } else if i == 4 {
                    assert!(hi < 360., "farthest pose leaked into training: {hi}");
                }
            }
            let n = poses[i].dots.len();
            assert_eq!(f.pairs.len(), n * (n - 1) / 2);
            assert!(f.rms_mm[1] < f.rms_mm[0]);
            assert_eq!(f.depth_errors.len(), poses[i].laser_obs.len());
            let frozen = f.frozen_depth_errors(&board, &poses[i]);
            assert_eq!(frozen, f.depth_errors.iter().map(|d| d[1]).collect::<Vec<_>>());
            let mut probe = poses[i].clone();
            let k = frozen.iter().position(Option::is_some).unwrap();
            probe.laser_obs[k].ir1_cal_uv[0] += 0.1;
            let changed = f.frozen_depth_errors(&board, &probe);
            assert_ne!(changed[k], frozen[k]);
            assert_eq!(f.frozen_depth_errors(&board, &poses[i]), frozen);
            assert_eq!(f.secondary_mm.len(), f.depth_errors.len());
            assert_eq!(f.primary_mm.len(), f.depth_errors.len());
            assert_eq!(f.joint_mm.len(), f.depth_errors.len());
            for (k, obs) in poses[i].laser_obs.iter().enumerate() {
                assert_eq!(f.primary_mm[k].is_some(), f.depth_errors[k][1].is_some());
                assert_eq!(f.view[k].is_some(), f.primary_mm[k].is_some());
                if let Some(view) = f.view[k] {
                    let [du, dv] = view.secondary_delta_px;
                    assert!(du.hypot(dv) <= 3.2);
                    let shift = view.sheet_minus_board_px.unwrap();
                    assert!(shift.iter().all(|v| v.is_finite()));
                    assert!(shift[0].hypot(shift[1]) < 3.2);
                    assert!((70.0..=850.0).contains(&view.z_mm));
                    assert!((0.0..=90.0).contains(&view.tilt_deg));
                }
                if obs.ir1_cal_uv[1].fract() != 0.0 {
                    assert!(f.joint_mm[k].is_none(), "never round an observed row");
                }
            }
            for (dz, secondary) in f.depth_errors.iter().zip(&f.secondary_mm) {
                if dz[1].is_none() {
                    assert!(secondary.is_none());
                }
            }
            assert!(f.secondary_mm.iter().flatten().any(|e| e.abs() < 0.1));
            let [a, b] = f.pairs[0].dots;
            let groups = f.endpoint_rms([a, b]);
            assert_eq!(groups.map(|x| x.unwrap().0), [n - 2, n - 2, (n - 2) * (n - 3) / 2]);
            assert_eq!(f.endpoint_rms([b, a]), [groups[1], groups[0], groups[2]]);
            for j in 0..2 {
                let values: Vec<_> = f.depth_errors.iter().filter_map(|v| v[j]).collect();
                assert_eq!(values.len(), f.laser_counts[j]);
                let rms = (values.iter().map(|x| x * x).sum::<f64>() / values.len() as f64).sqrt();
                assert!((rms - f.laser_depth_mm[j].unwrap()).abs() < 1e-10);
            }
        }
        let mut bad = poses.clone();
        bad[0].dots[0].board_mm[0] += 1.;
        assert!(
            validate_cbr1_lengths(
                &drifted_factory,
                &board,
                &bad,
                &CalibrationSolveConfig::default()
            )
            .is_err()
        );
        let report = solve_cbr1_calibration(
            &drifted_factory,
            &board,
            &poses,
            &CalibrationSolveConfig::default(),
        )
        .expect("solver should succeed");

        assert!(
            report.safety_passed,
            "safety gates failed unexpectedly: {:?}",
            report.gate_failures
        );
        assert!(
            report.factory_metrics.cmm_rms_3d_mm > 0.20,
            "factory should start significantly drifted, got {:.4} mm",
            report.factory_metrics.cmm_rms_3d_mm
        );
        assert!(
            report.calibrated_metrics.cmm_rms_3d_mm < 0.015,
            "calibrated 3D CMM RMS should drop < 15 µm, got {:.4} mm",
            report.calibrated_metrics.cmm_rms_3d_mm
        );
        assert!(
            report.calibrated_metrics.mean_scale_error_180mm_mm.abs() < 0.03,
            "calibrated 180 mm scale error should drop < 0.03 mm, got {:.4} mm",
            report.calibrated_metrics.mean_scale_error_180mm_mm
        );
        assert!(
            report.calibrated_metrics.laser_depth_rms_mm < 0.025,
            "calibrated 7-plane laser depth RMS should drop < 25 µm, got {:.4} mm",
            report.calibrated_metrics.laser_depth_rms_mm
        );
        let ho_cal = report
            .holdout_calibrated_metrics
            .expect("hold-out validation should run on 9 poses");
        assert!(
            ho_cal.cmm_rms_3d_mm < 0.02 && ho_cal.laser_depth_rms_mm < 0.03,
            "hold-out metrics should prove zero overfitting: cmm={:.4} laser_z={:.4}",
            ho_cal.cmm_rms_3d_mm,
            ho_cal.laser_depth_rms_mm
        );
        assert!(report.planes_updated.iter().all(|&u| u));
    }

    #[test]
    fn safety_gate_rejects_degenerate_single_depth_capture() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let true_cal = ground_truth_raptor_cal();
        // All 4 poses at nearly identical depth (~280 mm, span < 10 mm) -> must fail safety gate!
        let poses: Vec<CalibrationPoseCapture> = [278.0, 280.0, 282.0, 284.0]
            .iter()
            .enumerate()
            .map(|(i, &z)| {
                synthesize_pose(
                    "Flat",
                    &true_cal,
                    &board,
                    &centered_pose(0.0, -9.0, 0.0, z),
                    i as u64 + 1,
                )
            })
            .collect();

        let report = solve_cbr1_calibration(
            &true_cal,
            &board,
            &poses,
            &CalibrationSolveConfig::default(),
        )
        .expect("report should still be produced");

        assert!(
            !report.safety_passed,
            "single-depth capture MUST be rejected by safety gate"
        );
        assert!(
            report
                .gate_failures
                .iter()
                .any(|f| f.contains("Insufficient depth span")),
            "expected depth span failure, got {:?}",
            report.gate_failures
        );
    }
}
