//! 6-DoF extrinsic refinement with locked intrinsics (Levenberg–Marquardt).
//!
//! Clean-room reference: CrealityScan `CalibMe.dll` ships dedicated "FixIntrinsics"
//! solver variants (`doCalibMeWithUrUrProFrontEndForFixIntrinsicsAndExtrinsicTool`,
//! RVA 0x54140) that keep camera intrinsics fixed and solve only the extrinsic pose
//! from board observations. Same contract here: given known intrinsics + distortion
//! and 2D–3D board correspondences, refine `R | t` by minimizing pixel reprojection
//! error. Used by board calibration flows where factory intrinsics are trusted and
//! only the stereo/laser extrinsics need refreshing.

use crate::geometry::project_point;
use crate::model::{BrownDistortion, CameraIntrinsics, RigidTransform};

/// One board observation: a known 3D point in the object (board) frame (mm) and its
/// detected pixel in the distorted camera image.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExtrinsicObservation {
    pub point_3d: [f64; 3],
    pub pixel_2d: [f64; 2],
}

/// Refined extrinsic pose plus fit quality metrics.
#[derive(Debug, Clone, PartialEq)]
pub struct ExtrinsicRefinement {
    /// Refined object → camera transform.
    pub pose: RigidTransform,
    /// RMS pixel reprojection error over all residual components.
    pub reprojection_rms_px: f64,
    /// Levenberg–Marquardt iterations executed.
    pub iterations: usize,
    /// Observations that projected in front of the camera (the ones actually used).
    pub used_observations: usize,
}

/// Minimum observations for a well-posed 6-DoF fit.
const MIN_OBSERVATIONS: usize = 4;
const MAX_ITERATIONS: usize = 64;
/// Pixel-error convergence threshold.
const RMS_TOL_PX: f64 = 1e-9;

/// Refine `init` so that projecting every observation through `(k, d, pose)` matches
/// `pixel_2d`. Intrinsics and distortion are held constant; only `R | t` moves.
///
/// Returns [`ExtrinsicRefinement`] on success, or an error when the observation set
/// is too small, fully degenerate, or the error cannot be reduced.
pub fn refine_extrinsics_fixed_intrinsics(
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    init: &RigidTransform,
    obs: &[ExtrinsicObservation],
) -> Result<ExtrinsicRefinement, String> {
    if obs.len() < MIN_OBSERVATIONS {
        return Err(format!(
            "need at least {MIN_OBSERVATIONS} observations for 6-DoF extrinsics, got {}",
            obs.len()
        ));
    }

    // Pre-filter: observations that never project in front of the camera from the
    // initial pose are dropped once and stay dropped (stable residual set).
    let used: Vec<&ExtrinsicObservation> = obs
        .iter()
        .filter(|o| transform_point(&init.rotation, &init.translation, o.point_3d)[2] > 1e-6)
        .collect();
    if used.len() < MIN_OBSERVATIONS {
        return Err(format!(
            "only {} of {} observations are in front of the camera at the initial pose",
            used.len(),
            obs.len()
        ));
    }

    let mut pose = *init;
    let mut rms = eval_rms(&pose, k, d, &used)?;
    let mut lambda = 1e-3_f64;
    let mut iterations = 0;

    for iter in 0..MAX_ITERATIONS {
        iterations = iter + 1;
        if rms <= RMS_TOL_PX {
            break;
        }
        let j = jacobian(&pose, k, d, &used);
        let Some(r) = residual(&pose, k, d, &used) else {
            break;
        };
        let (a, b) = normal_equations(&j, &r);
        let mut step = None;
        for _ in 0..12 {
            let damped: [[f64; 6]; 6] = std::array::from_fn(|row| {
                let mut vals = a[row];
                vals[row] += lambda;
                vals
            });
            if let Some(delta) = solve6(&damped, &b) {
                let candidate = apply_step(&pose, &delta);
                if all_in_front(&candidate, k, d, &used) {
                    match eval_rms(&candidate, k, d, &used) {
                        Ok(next) if next < rms => {
                            pose = candidate;
                            rms = next;
                            lambda = (lambda / 3.0).max(1e-12);
                            step = Some(delta);
                            break;
                        }
                        Ok(_) | Err(_) => {}
                    }
                }
            }
            lambda *= 4.0;
            if lambda > 1e12 {
                return Err("extrinsic refinement failed to reduce reprojection error".into());
            }
        }
        let Some(delta) = step else {
            // No improving step found this round; keep last accepted pose.
            break;
        };
        let rot_norm = delta[0].abs().max(delta[1].abs()).max(delta[2].abs());
        let tra_norm = delta[3].abs().max(delta[4].abs()).max(delta[5].abs());
        if rot_norm < 1e-12 && tra_norm < 1e-12 {
            break;
        }
    }

    Ok(ExtrinsicRefinement {
        pose,
        reprojection_rms_px: rms,
        iterations,
        used_observations: used.len(),
    })
}

/// Project all observations; `None` when any point lands behind the camera.
fn residual(pose: &RigidTransform, k: &CameraIntrinsics, d: &BrownDistortion, obs: &[&ExtrinsicObservation]) -> Option<Vec<f64>> {
    let mut r = Vec::with_capacity(obs.len() * 2);
    for o in obs {
        let p = transform_point(&pose.rotation, &pose.translation, o.point_3d);
        let (u, v) = project_point(p, k, d)?;
        r.push(o.pixel_2d[0] - u);
        r.push(o.pixel_2d[1] - v);
    }
    Some(r)
}

fn eval_rms(pose: &RigidTransform, k: &CameraIntrinsics, d: &BrownDistortion, obs: &[&ExtrinsicObservation]) -> Result<f64, String> {
    let r = residual(pose, k, d, obs).ok_or("point behind camera at current pose")?;
    let sum: f64 = r.iter().map(|x| x * x).sum();
    Ok((sum / r.len() as f64).sqrt())
}

fn all_in_front(pose: &RigidTransform, k: &CameraIntrinsics, d: &BrownDistortion, obs: &[&ExtrinsicObservation]) -> bool {
    residual(pose, k, d, obs).is_some()
}

/// 2N x 6 Jacobian by forward differences. Rotation columns perturb the pose as
/// `Exp(eps * e_i) * R` (camera-frame angular perturbation), matching [`apply_step`].
fn jacobian(pose: &RigidTransform, k: &CameraIntrinsics, d: &BrownDistortion, obs: &[&ExtrinsicObservation]) -> Vec<[f64; 6]> {
    let base = residual(pose, k, d, obs).expect("caller guarantees in-front pose");
    let mut j = vec![[0.0_f64; 6]; base.len()];
    let eps_rot = 1e-7;
    let eps_tra = 1e-5;
    for axis in 0..3 {
        let mut delta = [0.0_f64; 6];
        delta[axis] = eps_rot;
        let perturbed = apply_step(pose, &delta);
        if let Some(rp) = residual(&perturbed, k, d, obs) {
            for row in 0..base.len() {
                j[row][axis] = (rp[row] - base[row]) / eps_rot;
            }
        }
    }
    for axis in 0..3 {
        let mut delta = [0.0_f64; 6];
        delta[axis + 3] = eps_tra;
        let perturbed = apply_step(pose, &delta);
        if let Some(rp) = residual(&perturbed, k, d, obs) {
            for row in 0..base.len() {
                j[row][axis + 3] = (rp[row] - base[row]) / eps_tra;
            }
        }
    }
    j
}

/// `A = J^T J`, `b = -J^T r` so that `(A + λI) δ = b` is the Gauss-Newton descent
/// direction for `r = observed - projected` (`J = ∂r/∂params`).
fn normal_equations(j: &[[f64; 6]], r: &[f64]) -> ([[f64; 6]; 6], [f64; 6]) {
    let mut a = [[0.0_f64; 6]; 6];
    for row in j {
        for i in 0..6 {
            for k in 0..6 {
                a[i][k] += row[i] * row[k];
            }
        }
    }
    let mut b = [0.0_f64; 6];
    for (row, &rv) in j.iter().zip(r) {
        for i in 0..6 {
            b[i] -= row[i] * rv;
        }
    }
    (a, b)
}

/// Gaussian elimination with partial pivoting. `None` when the system is degenerate.
fn solve6(a: &[[f64; 6]; 6], b: &[f64; 6]) -> Option<[f64; 6]> {
    let mut m = *a;
    let mut rhs = *b;
    for col in 0..6 {
        let mut pivot = col;
        for row in col + 1..6 {
            if m[row][col].abs() > m[pivot][col].abs() {
                pivot = row;
            }
        }
        if m[pivot][col].abs() < 1e-14 {
            return None;
        }
        m.swap(col, pivot);
        rhs.swap(col, pivot);
        let inv = 1.0 / m[col][col];
        for row in col + 1..6 {
            let f = m[row][col] * inv;
            if f == 0.0 {
                continue;
            }
            for k in col..6 {
                m[row][k] -= f * m[col][k];
            }
            rhs[row] -= f * rhs[col];
        }
    }
    let mut x = [0.0_f64; 6];
    for row in (0..6).rev() {
        let mut acc = rhs[row];
        for k in row + 1..6 {
            acc -= m[row][k] * x[k];
        }
        x[row] = acc / m[row][row];
    }
    Some(x)
}

/// Apply a 6-step: camera-frame rotation `Exp(dw)` pre-multiplied, translation added.
fn apply_step(pose: &RigidTransform, delta: &[f64; 6]) -> RigidTransform {
    let e = rodrigues_exp([delta[0], delta[1], delta[2]]);
    RigidTransform {
        rotation: mat3_mul(&e, &pose.rotation),
        translation: [
            pose.translation[0] + delta[3],
            pose.translation[1] + delta[4],
            pose.translation[2] + delta[5],
        ],
    }
}

fn transform_point(r: &[[f64; 3]; 3], t: &[f64; 3], p: [f64; 3]) -> [f64; 3] {
    [
        r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + t[0],
        r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + t[1],
        r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + t[2],
    ]
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

/// Rodrigues exponential of a rotation vector (radians).
fn rodrigues_exp(w: [f64; 3]) -> [[f64; 3]; 3] {
    let th = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    if th < 1e-12 {
        return [
            [1.0, -w[2], w[1]],
            [w[2], 1.0, -w[0]],
            [-w[1], w[0], 1.0],
        ];
    }
    let (s, c) = th.sin_cos();
    let k = [w[0] / th, w[1] / th, w[2] / th];
    let t = 1.0 - c;
    [
        [
            c + k[0] * k[0] * t,
            k[0] * k[1] * t - k[2] * s,
            k[0] * k[2] * t + k[1] * s,
        ],
        [
            k[1] * k[0] * t + k[2] * s,
            c + k[1] * k[1] * t,
            k[1] * k[2] * t - k[0] * s,
        ],
        [
            k[2] * k[0] * t - k[1] * s,
            k[2] * k[1] * t + k[0] * s,
            c + k[2] * k[2] * t,
        ],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn intrinsics() -> CameraIntrinsics {
        CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2100.0,
            fy: 2100.0,
            cx: 960.0,
            cy: 600.0,
        }
    }

    fn distortion() -> BrownDistortion {
        BrownDistortion {
            k1: -0.28,
            k2: 0.11,
            k3: -0.015,
            p1: 0.0009,
            p2: 0.0007,
            ..Default::default()
        }
    }

    fn rot(axis: usize, deg: f64) -> [[f64; 3]; 3] {
        let (s, c) = deg.to_radians().sin_cos();
        match axis {
            0 => [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
            1 => [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
            _ => [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    fn mul3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
        mat3_mul(a, b)
    }

    fn ground_truth() -> RigidTransform {
        RigidTransform {
            rotation: mul3(&mul3(&rot(2, 3.0), &rot(1, 15.0)), &rot(0, -7.0)),
            translation: [-131.26, 2.5, 0.75],
        }
    }

    fn board_points() -> Vec<[f64; 3]> {
        let mut pts = Vec::new();
        for &x in [-90.0, -30.0, 30.0, 90.0].iter() {
            for &y in [-60.0, 0.0, 60.0].iter() {
                pts.push([x, y, 420.0]);
            }
        }
        pts
    }

    fn observe(gt: &RigidTransform, k: &CameraIntrinsics, d: &BrownDistortion, noise_px: f64) -> Vec<ExtrinsicObservation> {
        let pts = board_points();
        let n = pts.len() as f64;
        // Deterministic jitter, centered per axis so the pattern cannot bias the fit.
        let jitter_u: Vec<f64> = (0..pts.len())
            .map(|i| noise_px * (12.9898 * i as f64 + 4.1).sin())
            .collect();
        let jitter_v: Vec<f64> = (0..pts.len())
            .map(|i| noise_px * (12.9898 * i as f64 + 7.7).sin())
            .collect();
        let mu_u: f64 = jitter_u.iter().sum::<f64>() / n;
        let mu_v: f64 = jitter_v.iter().sum::<f64>() / n;
        pts.iter()
            .enumerate()
            .map(|(i, p)| {
                let cam = transform_point(&gt.rotation, &gt.translation, *p);
                let (u, v) = project_point(cam, k, d).expect("board in front");
                ExtrinsicObservation {
                    point_3d: *p,
                    pixel_2d: [u + jitter_u[i] - mu_u, v + jitter_v[i] - mu_v],
                }
            })
            .collect()
    }

    fn rotation_angle_deg(r: &[[f64; 3]; 3]) -> f64 {
        let tr = r[0][0] + r[1][1] + r[2][2];
        ((tr - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees()
    }

    fn rel_rotation_deg(a: &RigidTransform, b: &RigidTransform) -> f64 {
        // transpose(a) * b rotation angle
        let at = [
            [a.rotation[0][0], a.rotation[1][0], a.rotation[2][0]],
            [a.rotation[0][1], a.rotation[1][1], a.rotation[2][1]],
            [a.rotation[0][2], a.rotation[1][2], a.rotation[2][2]],
        ];
        rotation_angle_deg(&mat3_mul(&at, &b.rotation))
    }

    #[test]
    fn recovers_perturbed_pose_from_noisy_observations() {
        let (k, d, gt) = (intrinsics(), distortion(), ground_truth());
        let obs = observe(&gt, &k, &d, 0.01);
        // Perturbed start: 4 deg extra yaw about Z, few-mm translation offset.
        let init = RigidTransform {
            rotation: mul3(&rot(2, 4.0), &gt.rotation),
            translation: [gt.translation[0] + 6.0, gt.translation[1] + 4.0, gt.translation[2] - 3.0],
        };
        let res = refine_extrinsics_fixed_intrinsics(&k, &d, &init, &obs).unwrap();
        assert_eq!(res.used_observations, 12);
        assert!(res.iterations < 30, "iterations={}", res.iterations);
        assert!(
            rel_rotation_deg(&res.pose, &gt) < 0.05,
            "rotation error {} deg",
            rel_rotation_deg(&res.pose, &gt)
        );
        let dt = [
            res.pose.translation[0] - gt.translation[0],
            res.pose.translation[1] - gt.translation[1],
            res.pose.translation[2] - gt.translation[2],
        ];
        let t_err = dt.iter().map(|x| x * x).sum::<f64>().sqrt();
        assert!(t_err < 0.05, "translation error {t_err} mm");
        assert!(res.reprojection_rms_px < 0.02, "rms={} px", res.reprojection_rms_px);
        // Least-squares invariant: the fit cannot be worse than the truth on its own residuals.
        let rms_at_truth = eval_rms(&gt, &k, &d, &obs.iter().collect::<Vec<_>>()).unwrap();
        assert!(res.reprojection_rms_px <= rms_at_truth + 1e-12);
    }

    #[test]
    fn noiseless_fit_converges_to_machine_precision() {
        let (k, d, gt) = (intrinsics(), distortion(), ground_truth());
        let obs = observe(&gt, &k, &d, 0.0);
        let init = RigidTransform {
            rotation: mul3(&rot(2, 0.5), &gt.rotation),
            translation: [gt.translation[0] + 1.0, gt.translation[1], gt.translation[2]],
        };
        let res = refine_extrinsics_fixed_intrinsics(&k, &d, &init, &obs).unwrap();
        assert!(rel_rotation_deg(&res.pose, &gt) < 1e-5, "rot err {}", rel_rotation_deg(&res.pose, &gt));
        let t_err = (res.pose.translation[0] - gt.translation[0]).abs()
            + (res.pose.translation[1] - gt.translation[1]).abs()
            + (res.pose.translation[2] - gt.translation[2]).abs();
        assert!(t_err < 1e-5, "t err {t_err:e}");
        assert!(res.reprojection_rms_px < 1e-7);
    }

    #[test]
    fn too_few_observations_is_rejected() {
        let (k, d, gt) = (intrinsics(), distortion(), ground_truth());
        let obs: Vec<ExtrinsicObservation> = board_points()
            .into_iter()
            .take(3)
            .map(|p| {
                let cam = transform_point(&gt.rotation, &gt.translation, p);
                let (u, v) = project_point(cam, &k, &d).unwrap();
                ExtrinsicObservation { point_3d: p, pixel_2d: [u, v] }
            })
            .collect();
        assert!(refine_extrinsics_fixed_intrinsics(&k, &d, &gt, &obs).is_err());
    }

    #[test]
    fn behind_camera_observations_are_dropped() {
        let (k, d, gt) = (intrinsics(), distortion(), ground_truth());
        let mut obs = observe(&gt, &k, &d, 0.0);
        // Two points behind the camera at the initial pose.
        obs.push(ExtrinsicObservation { point_3d: [0.0, 0.0, -100.0], pixel_2d: [100.0, 100.0] });
        obs.push(ExtrinsicObservation { point_3d: [50.0, 0.0, -80.0], pixel_2d: [200.0, 150.0] });
        let res = refine_extrinsics_fixed_intrinsics(&k, &d, &gt, &obs).unwrap();
        assert_eq!(res.used_observations, 12);
        assert!(res.reprojection_rms_px < 1e-7);
    }

    #[test]
    fn all_behind_camera_is_rejected() {
        let k = intrinsics();
        let d = distortion();
        let obs: Vec<ExtrinsicObservation> = (0..6)
            .map(|i| ExtrinsicObservation {
                point_3d: [i as f64, 0.0, -100.0],
                pixel_2d: [0.0, 0.0],
            })
            .collect();
        assert!(refine_extrinsics_fixed_intrinsics(&k, &d, &RigidTransform::default(), &obs).is_err());
    }
}