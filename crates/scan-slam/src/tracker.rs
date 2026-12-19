//! Real-time tracking: IMU orientation integrator, 3D marker/3-point Horn alignment,
//! and 6-DoF Gauss-Newton Point-to-Plane ICP.

use crate::math::{
    Pose3, add, cross, dot, exp_so3, norm, normalize, quat_mul, quat_normalize, quat_to_mat3,
    scale, solve_linear, sub,
};

/// Complementary-filter IMU orientation estimator (gyro integration + gravity tilt correction
/// + online stationary gyro bias calibration).
#[derive(Debug, Clone)]
pub struct ImuIntegrator {
    /// Orientation quaternion `[w, x, y, z]` mapping IMU frame -> world frame.
    pub orientation: [f64; 4],
    pub accel_alpha: f64,
    accel_lpf: Option<[f64; 3]>,
    /// Learned stationary gyroscope DC bias (rad/s) subtracted before integration.
    gyro_bias: [f64; 3],
    gyro_bias_seeded: bool,
    prev_gyro: Option<[f64; 3]>,
    still_secs: f64,
}

impl Default for ImuIntegrator {
    fn default() -> Self {
        Self {
            orientation: [1.0, 0.0, 0.0, 0.0],
            accel_alpha: 0.02,
            accel_lpf: None,
            gyro_bias: [0.0; 3],
            gyro_bias_seeded: false,
            prev_gyro: None,
            still_secs: 0.0,
        }
    }
}

impl ImuIntegrator {
    pub fn update(&mut self, gyro_rads: [f64; 3], accel_mps2: [f64; 3], dt_secs: f64) {
        if dt_secs <= 0.0 || dt_secs > 0.5 {
            return;
        }
        let a_norm = norm(accel_mps2);

        // Online stationary gyro bias estimation: when gyro readings are steady and accel is ~1g,
        // track the MEMS DC offset so holding the scanner still never drifts in yaw.
        let is_steady = self
            .prev_gyro
            .is_some_and(|pg| norm(sub(gyro_rads, pg)) < 0.04)
            && (a_norm - 9.81).abs() < 0.6
            && norm(gyro_rads) < 0.35;
        self.prev_gyro = Some(gyro_rads);
        if is_steady {
            self.still_secs += dt_secs;
            if self.still_secs >= 0.12 {
                if !self.gyro_bias_seeded {
                    self.gyro_bias = gyro_rads;
                    self.gyro_bias_seeded = true;
                } else {
                    let alpha = (dt_secs / 0.4).clamp(0.005, 0.10);
                    for i in 0..3 {
                        self.gyro_bias[i] += (gyro_rads[i] - self.gyro_bias[i]) * alpha;
                    }
                }
            }
        } else {
            self.still_secs = 0.0;
        }

        // Subtract learned DC bias and apply stationary deadband (~1.0 deg/s)
        let g_corr = sub(gyro_rads, self.gyro_bias);
        let gyro_mag = norm(g_corr);
        if gyro_mag >= 0.018 && self.still_secs < 0.25 {
            let dq = [
                1.0,
                0.5 * g_corr[0] * dt_secs,
                0.5 * g_corr[1] * dt_secs,
                0.5 * g_corr[2] * dt_secs,
            ];
            self.orientation = quat_normalize(quat_mul(self.orientation, dq));
        }

        // Low-pass filter accelerometer to reject cooling-fan vibration before gravity correction
        if (a_norm - 9.81).abs() < 2.5 {
            let lpf_beta = (dt_secs / 0.25).clamp(0.005, 0.15);
            let filt = match self.accel_lpf {
                Some(prev) => [
                    prev[0] + (accel_mps2[0] - prev[0]) * lpf_beta,
                    prev[1] + (accel_mps2[1] - prev[1]) * lpf_beta,
                    prev[2] + (accel_mps2[2] - prev[2]) * lpf_beta,
                ],
                None => {
                    // Snap initial orientation to measured gravity on the first 1g sample
                    // so there is zero transient creep/jitter when arming a tilted scanner.
                    let a_unit = scale(accel_mps2, 1.0 / a_norm);
                    let g_body = [0.0, 0.0, 1.0];
                    let c = dot(a_unit, g_body).clamp(-1.0, 1.0);
                    let ax = cross(a_unit, g_body);
                    let ax_n = norm(ax);
                    if ax_n > 1e-6 {
                        let half = 0.5 * c.acos();
                        let s = half.sin() / ax_n;
                        self.orientation =
                            quat_normalize([half.cos(), ax[0] * s, ax[1] * s, ax[2] * s]);
                    } else if c < 0.0 {
                        self.orientation = [0.0, 1.0, 0.0, 0.0];
                    }
                    accel_mps2
                }
            };
            self.accel_lpf = Some(filt);
            let f_norm = norm(filt);
            if f_norm > 1.0 {
                let a_unit = scale(filt, 1.0 / f_norm);
                let r = quat_to_mat3(self.orientation);
                // Expected gravity in body frame = R^T * [0, 0, 1]
                let g_body = [r[2][0], r[2][1], r[2][2]];
                let err = cross(a_unit, g_body);
                // Deadband small tilt residuals (< ~1.1 deg) and scale gain by dt so a
                // stationary scanner never jitters under accelerometer noise.
                if norm(err) >= 0.02 {
                    let gain = (self.accel_alpha * dt_secs * 10.0).clamp(0.0, 0.025);
                    let corr = [
                        1.0,
                        0.5 * gain * err[0],
                        0.5 * gain * err[1],
                        0.5 * gain * err[2],
                    ];
                    self.orientation = quat_normalize(quat_mul(self.orientation, corr));
                }
            }
        }
    }

    pub fn is_initialized(&self) -> bool {
        self.accel_lpf.is_some()
    }

    pub fn rotation_matrix(&self) -> [[f64; 3]; 3] {
        quat_to_mat3(self.orientation)
    }
}

/// Compute the minimal 3×3 rotation matrix that aligns a measured "up" vector `up_vec`
/// (e.g. accelerometer proper acceleration in CAD local coords) with CAD world `+Y = [0, 1, 0]`.
pub fn rotation_align_to_plus_y(up_vec: [f64; 3]) -> [[f64; 3]; 3] {
    let u = normalize(up_vec);
    if norm(u) < 0.5 {
        return Pose3::identity().r;
    }
    let target = [0.0, 1.0, 0.0];
    let c = dot(u, target).clamp(-1.0, 1.0);
    if c > 0.9999 {
        return Pose3::identity().r;
    }
    if c < -0.9999 {
        // 180° flip around X axis
        return [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]];
    }
    let axis = normalize(cross(u, target));
    let angle = c.acos();
    exp_so3([axis[0] * angle, axis[1] * angle, axis[2] * angle])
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

    // Closed-form initial rotation from the largest-area correspondence triangle so
    // Gauss-Newton converges globally even at 90°–180° rotations without local minima.
    let init_r = initial_rotation_from_triangle(src, dst).unwrap_or(Pose3::identity().r);
    let r_cs = [
        init_r[0][0] * cs[0] + init_r[0][1] * cs[1] + init_r[0][2] * cs[2],
        init_r[1][0] * cs[0] + init_r[1][1] * cs[1] + init_r[1][2] * cs[2],
        init_r[2][0] * cs[0] + init_r[2][1] * cs[1] + init_r[2][2] * cs[2],
    ];
    let mut pose = Pose3 {
        r: init_r,
        t: sub(cd, r_cs),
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

/// Exact right-handed rotation `R = B_dst * B_src^T` from the largest-area non-collinear
/// correspondence triangle `(src[i], src[j], src[k]) -> (dst[i], dst[j], dst[k])`.
fn initial_rotation_from_triangle(src: &[[f64; 3]], dst: &[[f64; 3]]) -> Option<[[f64; 3]; 3]> {
    let m = src.len().min(dst.len()).min(12);
    if m < 3 {
        return None;
    }
    let mut best_area = 1e-6;
    let mut best_tri = None;
    for i in 0..m {
        for j in (i + 1)..m {
            let e1 = sub(src[j], src[i]);
            for k in (j + 1)..m {
                let area = norm(cross(e1, sub(src[k], src[i])));
                if area > best_area {
                    best_area = area;
                    best_tri = Some((i, j, k));
                }
            }
        }
    }
    let (i, j, k) = best_tri?;
    let basis = |p0: [f64; 3], p1: [f64; 3], p2: [f64; 3]| -> Option<[[f64; 3]; 3]> {
        let e1 = sub(p1, p0);
        let l1 = norm(e1);
        if l1 < 1e-9 {
            return None;
        }
        let u = scale(e1, 1.0 / l1);
        let c = cross(u, sub(p2, p0));
        let lc = norm(c);
        if lc < 1e-9 {
            return None;
        }
        let w = scale(c, 1.0 / lc);
        let v = cross(w, u);
        Some([u, v, w])
    };
    let bs = basis(src[i], src[j], src[k])?;
    let bd = basis(dst[i], dst[j], dst[k])?;
    // Columns of B are [u, v, w]; R = B_dst * B_src^T => R[r][c] = sum_a bd[a][r] * bs[a][c]
    let mut r = [[0.0f64; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            r[row][col] =
                bd[0][row] * bs[0][col] + bd[1][row] * bs[1][col] + bd[2][row] * bs[2][col];
        }
    }
    Some(r)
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

/// Reusable 3D spatial hash for exact nearest-neighbor queries within `cell_size_mm`.
pub struct SpatialPointGrid {
    inv_cell: f64,
    grid: rustc_hash::FxHashMap<(i32, i32, i32), Vec<usize>>,
}

impl SpatialPointGrid {
    pub fn build(pts: &[[f64; 3]], cell_size_mm: f64) -> Self {
        let inv_cell = 1.0 / cell_size_mm.max(1e-3);
        let mut grid: rustc_hash::FxHashMap<(i32, i32, i32), Vec<usize>> =
            rustc_hash::FxHashMap::with_capacity_and_hasher(pts.len(), Default::default());
        for (j, q) in pts.iter().enumerate() {
            let key = (
                (q[0] * inv_cell).floor() as i32,
                (q[1] * inv_cell).floor() as i32,
                (q[2] * inv_cell).floor() as i32,
            );
            grid.entry(key).or_default().push(j);
        }
        Self { inv_cell, grid }
    }

    #[inline]
    pub fn nearest_within(
        &self,
        pts: &[[f64; 3]],
        query: [f64; 3],
        max_d2: f64,
    ) -> Option<(usize, f64)> {
        let gx = (query[0] * self.inv_cell).floor() as i32;
        let gy = (query[1] * self.inv_cell).floor() as i32;
        let gz = (query[2] * self.inv_cell).floor() as i32;
        let mut best_idx = None;
        let mut best_d2 = max_d2;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = self.grid.get(&(gx + dx, gy + dy, gz + dz)) {
                        for &j in bucket {
                            let d = sub(query, pts[j]);
                            let d2 = dot(d, d);
                            if d2 < best_d2 {
                                best_d2 = d2;
                                best_idx = Some(j);
                            }
                        }
                    }
                }
            }
        }
        best_idx.map(|j| (j, best_d2))
    }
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
    let grid = SpatialPointGrid::build(dst_pts, cfg.max_correspondence_dist_mm);
    icp_point_to_plane_with_grid(src_pts, dst_pts, dst_normals, &grid, initial_pose, cfg)
}

/// 6-DoF Gauss-Newton Point-to-Plane ICP reusing a prebuilt [`SpatialPointGrid`] for `dst_pts`.
pub fn icp_point_to_plane_with_grid(
    src_pts: &[[f64; 3]],
    dst_pts: &[[f64; 3]],
    dst_normals: &[[f64; 3]],
    grid: &SpatialPointGrid,
    initial_pose: Pose3,
    cfg: IcpConfig,
) -> Option<IcpResult> {
    icp_point_to_plane_oriented(
        src_pts,
        None,
        dst_pts,
        dst_normals,
        grid,
        initial_pose,
        cfg,
        -1.0,
    )
}

/// 6-DoF Gauss-Newton Point-to-Plane ICP with optional source-normal compatibility gating
/// (`dot(R * n_src, n_dst) >= min_normal_dot`) so opposing faces and sharp folds cannot
/// produce false correspondences.
#[allow(clippy::too_many_arguments)]
pub fn icp_point_to_plane_oriented(
    src_pts: &[[f64; 3]],
    src_normals: Option<&[[f64; 3]]>,
    dst_pts: &[[f64; 3]],
    dst_normals: &[[f64; 3]],
    grid: &SpatialPointGrid,
    initial_pose: Pose3,
    cfg: IcpConfig,
    min_normal_dot: f64,
) -> Option<IcpResult> {
    if src_pts.len() < 6 || dst_pts.len() != dst_normals.len() || dst_pts.is_empty() {
        return None;
    }
    let use_src_normals = src_normals.filter(|sn| sn.len() == src_pts.len());

    let max_d = cfg.max_correspondence_dist_mm.max(1e-3);
    let max_d2 = max_d * max_d;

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

        for (i, p) in src_pts.iter().enumerate() {
            let tp = pose.transform_point(*p);
            let Some((j, _)) = grid.nearest_within(dst_pts, tp, max_d2) else {
                continue;
            };
            let n = normalize(dst_normals[j]);
            if norm(n) < 0.5 {
                continue;
            }
            if let Some(sn) = use_src_normals {
                let ns = normalize(pose.transform_normal(sn[i]));
                if norm(ns) < 0.5 || dot(ns, n) < min_normal_dot {
                    continue;
                }
            }
            let diff = sub(tp, dst_pts[j]);
            let res = dot(diff, n);
            // Cauchy robust weight (sigma = 1.5 mm) prevents isolated NIR depth spikes from
            // pulling the 6-DoF pose off-track while keeping clean surface points at weight ~1.
            let r_norm = res / 1.5;
            let w = 1.0 / (1.0 + r_norm * r_norm);
            let c = cross(tp, n);
            let jac = [c[0], c[1], c[2], n[0], n[1], n[2]];

            for a in 0..6 {
                g[a] -= w * jac[a] * res;
                for b in 0..6 {
                    h[a][b] += w * jac[a] * jac[b];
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

/// Check whether the matched point-to-plane correspondences at `pose` constrain all 6 DoF
/// (rejecting flat/featureless or specular-corrupted views before fusing a sliding pose).
#[allow(clippy::too_many_arguments)]
pub fn is_correspondence_hessian_constrained(
    src_pts: &[[f64; 3]],
    src_normals: Option<&[[f64; 3]]>,
    dst_pts: &[[f64; 3]],
    dst_normals: &[[f64; 3]],
    grid: &SpatialPointGrid,
    pose: Pose3,
    max_dist_mm: f64,
    min_normal_dot: f64,
) -> bool {
    let use_src_normals = src_normals.filter(|sn| sn.len() == src_pts.len());
    let max_d2 = max_dist_mm * max_dist_mm;
    let mut matched: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(src_pts.len());
    let mut center = [0.0f64; 3];

    for (i, p) in src_pts.iter().enumerate() {
        let tp = pose.transform_point(*p);
        let Some((j, _)) = grid.nearest_within(dst_pts, tp, max_d2) else {
            continue;
        };
        let n = normalize(dst_normals[j]);
        if norm(n) < 0.5 {
            continue;
        }
        if let Some(sn) = use_src_normals {
            let ns = normalize(pose.transform_normal(sn[i]));
            if norm(ns) < 0.5 || dot(ns, n) < min_normal_dot {
                continue;
            }
        }
        for a in 0..3 {
            center[a] += tp[a];
        }
        matched.push((tp, n));
    }
    if matched.len() < 12 {
        return false;
    }
    let inv_n = 1.0 / matched.len() as f64;
    for c in &mut center {
        *c *= inv_n;
    }
    let radius = (matched
        .iter()
        .map(|(p, _)| {
            let d = sub(*p, center);
            dot(d, d)
        })
        .sum::<f64>()
        * inv_n)
        .sqrt()
        .max(1.0);

    let mut info = [[0.0f64; 6]; 6];
    for (p, n) in &matched {
        let d = sub(*p, center);
        let c = cross([d[0] / radius, d[1] / radius, d[2] / radius], *n);
        let jac = [c[0], c[1], c[2], n[0], n[1], n[2]];
        for a in 0..6 {
            for b in 0..6 {
                info[a][b] += jac[a] * jac[b] * inv_n;
            }
        }
    }
    for col in 0..6 {
        let pivot = (col..6)
            .max_by(|&a, &b| info[a][col].abs().total_cmp(&info[b][col].abs()))
            .unwrap();
        info.swap(col, pivot);
        if !info[col][col].is_finite() || info[col][col].abs() < 1e-5 {
            return false;
        }
        for row in col + 1..6 {
            let ratio = info[row][col] / info[col][col];
            for j in col..6 {
                info[row][j] -= ratio * info[col][j];
            }
        }
    }
    true
}

/// Reason why real-time tracking dropped on a frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingLossReason {
    InsufficientMarkers { seen: usize, required: usize },
    UnknownMarkerConstellation { visible: usize, matched: usize },
    InsufficientPoints { count: usize, required: usize },
    HighRmsError { rms_mm: f64, limit_mm: f64 },
    OutOfWorkingRange,
    ExcessiveMotion { delta_mm: f64 },
}

impl std::fmt::Display for TrackingLossReason {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Self::InsufficientMarkers { seen, required } => {
                write!(f, "too few markers ({seen}/{required})")
            }
            Self::UnknownMarkerConstellation { visible, matched } => {
                write!(
                    f,
                    "unknown markers ({visible} visible, only {matched} match scanned map) — return to previously scanned markers"
                )
            }
            Self::InsufficientPoints { count, required } => {
                write!(f, "too few surface points ({count}/{required})")
            }
            Self::HighRmsError { rms_mm, limit_mm } => {
                write!(f, "ICP residual too high ({rms_mm:.2} > {limit_mm:.2} mm)")
            }
            Self::OutOfWorkingRange => write!(
                f,
                "target outside {}-{} mm working range",
                crate::distance::OPTIMAL_MIN_MM,
                crate::distance::OPTIMAL_MAX_MM
            ),
            Self::ExcessiveMotion { delta_mm } => {
                write!(f, "scanner moved too fast ({delta_mm:.1} mm/frame)")
            }
        }
    }
}

/// Live tracking health state (mirrors `raptor_api::TrackingHealth`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingState {
    Idle,
    Locked,
    Degraded(TrackingLossReason),
    Lost(TrackingLossReason),
}

/// Timestamped state-transition trace entry for diagnostics and post-scan review.
#[derive(Debug, Clone)]
pub struct TrackingEvent {
    pub frame_index: u64,
    pub timestamp_secs: f64,
    pub from: TrackingState,
    pub to: TrackingState,
    pub message: String,
}

/// Per-frame tracking quality observation fed into `TrackingMonitor`.
#[derive(Debug, Clone, Copy)]
pub struct FrameTrackingObs {
    pub valid_points: usize,
    pub markers_seen: usize,
    /// When `Some(n)`, indicates how many visible 3D markers rigidly matched the known
    /// `GlobalMarkerMap`. Prevents false relocalization on unrelated markers at another location.
    pub matched_known_markers: Option<usize>,
    pub in_working_range: bool,
    pub icp_rms_mm: Option<f64>,
    pub motion_delta_mm: Option<f64>,
}

/// Configuration thresholds for tracking-loss detection and automatic relocalization.
#[derive(Debug, Clone, Copy)]
pub struct TrackingMonitorConfig {
    pub require_markers: bool,
    pub min_markers: usize,
    pub min_points: usize,
    pub max_icp_rms_mm: f64,
    pub max_motion_mm: f64,
    pub lost_after_bad_frames: u32,
    pub relocalize_after_good_frames: u32,
}

impl Default for TrackingMonitorConfig {
    fn default() -> Self {
        Self {
            require_markers: false,
            min_markers: 3,
            min_points: 10,
            max_icp_rms_mm: 2.0,
            max_motion_mm: 40.0,
            lost_after_bad_frames: 8,
            relocalize_after_good_frames: 2,
        }
    }
}

/// Stateful tracking-health monitor and event tracer.
///
/// Never aborts a scan on tracking loss: instead it transitions to `TrackingState::Lost`,
/// freezes point integration (`update_frame` returns `false`), records a `TrackingEvent`,
/// and automatically relocalizes once good frames return.
#[derive(Debug, Clone)]
pub struct TrackingMonitor {
    cfg: TrackingMonitorConfig,
    state: TrackingState,
    consecutive_bad: u32,
    consecutive_good: u32,
    pub lost_count: u32,
    pub relocalized_count: u32,
    pub dropped_frames: u64,
    pub trace: Vec<TrackingEvent>,
}

impl TrackingMonitor {
    pub fn new(cfg: TrackingMonitorConfig) -> Self {
        Self {
            cfg,
            state: TrackingState::Idle,
            consecutive_bad: 0,
            consecutive_good: 0,
            lost_count: 0,
            relocalized_count: 0,
            dropped_frames: 0,
            trace: Vec::new(),
        }
    }

    pub fn state(&self) -> TrackingState {
        self.state
    }

    pub fn is_lost(&self) -> bool {
        matches!(self.state, TrackingState::Lost(_))
    }

    pub fn reset(&mut self) {
        self.state = TrackingState::Idle;
        self.consecutive_bad = 0;
        self.consecutive_good = 0;
    }

    fn evaluate_failure(&self, obs: &FrameTrackingObs) -> Option<TrackingLossReason> {
        if let Some(delta) = obs.motion_delta_mm
            && delta > self.cfg.max_motion_mm
        {
            return Some(TrackingLossReason::ExcessiveMotion { delta_mm: delta });
        }
        if let Some(rms) = obs.icp_rms_mm
            && rms > self.cfg.max_icp_rms_mm
        {
            return Some(TrackingLossReason::HighRmsError {
                rms_mm: rms,
                limit_mm: self.cfg.max_icp_rms_mm,
            });
        }
        if self.cfg.require_markers {
            if let Some(matched) = obs.matched_known_markers {
                if matched < self.cfg.min_markers {
                    if obs.markers_seen >= self.cfg.min_markers {
                        return Some(TrackingLossReason::UnknownMarkerConstellation {
                            visible: obs.markers_seen,
                            matched,
                        });
                    }
                    return Some(TrackingLossReason::InsufficientMarkers {
                        seen: obs.markers_seen,
                        required: self.cfg.min_markers,
                    });
                }
            } else if obs.markers_seen < self.cfg.min_markers {
                return Some(TrackingLossReason::InsufficientMarkers {
                    seen: obs.markers_seen,
                    required: self.cfg.min_markers,
                });
            }
        }
        // In marker-locked mode, valid markers keep pose locked even if a laser frame has few points
        if !self.cfg.require_markers && obs.valid_points < self.cfg.min_points {
            return Some(TrackingLossReason::InsufficientPoints {
                count: obs.valid_points,
                required: self.cfg.min_points,
            });
        }
        if !obs.in_working_range && obs.valid_points == 0 && obs.markers_seen < self.cfg.min_markers
        {
            return Some(TrackingLossReason::OutOfWorkingRange);
        }
        None
    }

    fn record_transition(
        &mut self,
        frame_index: u64,
        timestamp_secs: f64,
        next: TrackingState,
        message: String,
    ) {
        if self.state != next {
            self.trace.push(TrackingEvent {
                frame_index,
                timestamp_secs,
                from: self.state,
                to: next,
                message,
            });
            self.state = next;
        }
    }

    /// Update monitor with latest frame observations.
    /// Returns `true` if the frame is tracked and safe to integrate into the point cloud/TSDF;
    /// returns `false` when tracking is lost so corrupted frames are frozen out without stopping the scan.
    pub fn update_frame(
        &mut self,
        frame_index: u64,
        timestamp_secs: f64,
        obs: FrameTrackingObs,
    ) -> bool {
        if let Some(reason) = self.evaluate_failure(&obs) {
            self.consecutive_good = 0;
            self.consecutive_bad = self.consecutive_bad.saturating_add(1);
            if self.consecutive_bad >= self.cfg.lost_after_bad_frames {
                if !self.is_lost() {
                    self.lost_count += 1;
                }
                self.dropped_frames += 1;
                self.record_transition(
                    frame_index,
                    timestamp_secs,
                    TrackingState::Lost(reason),
                    format!("TRACKING LOST: {reason}"),
                );
                return false;
            }
            self.record_transition(
                frame_index,
                timestamp_secs,
                TrackingState::Degraded(reason),
                format!("Tracking degraded: {reason}"),
            );
            // Allow cautious integration only if we were already locked (not while recovering from Lost)
            return !matches!(self.state, TrackingState::Lost(_));
        }

        self.consecutive_bad = 0;
        self.consecutive_good = self.consecutive_good.saturating_add(1);
        match self.state {
            TrackingState::Lost(_) => {
                if self.consecutive_good >= self.cfg.relocalize_after_good_frames {
                    self.relocalized_count += 1;
                    self.record_transition(
                        frame_index,
                        timestamp_secs,
                        TrackingState::Locked,
                        "Tracking relocalized — resuming fusion".to_string(),
                    );
                    true
                } else {
                    self.dropped_frames += 1;
                    false
                }
            }
            TrackingState::Idle | TrackingState::Degraded(_) => {
                self.record_transition(
                    frame_index,
                    timestamp_secs,
                    TrackingState::Locked,
                    "Tracking locked".to_string(),
                );
                true
            }
            TrackingState::Locked => true,
        }
    }
}

/// Result of matching a camera-space 3D marker constellation against `GlobalMarkerMap`.
#[derive(Debug, Clone)]
pub struct MarkerMapMatch {
    /// Rigid transform mapping camera-space 3D points -> global scan world frame.
    pub pose: Pose3,
    pub matched_known: usize,
    pub newly_added: usize,
    pub rms_mm: f64,
    /// Indices into `GlobalMarkerMap::markers_world` observed in this frame (matched + newly added).
    pub matched_indices: Vec<usize>,
}

#[derive(Debug, Clone)]
struct PendingMarker {
    pos_sum: [f64; 3],
    diam_mm: f64,
    count: u32,
    misses: u32,
}

impl PendingMarker {
    fn mean_pos(&self) -> [f64; 3] {
        scale(self.pos_sum, 1.0 / self.count.max(1) as f64)
    }
}

#[derive(Debug, Clone)]
struct MarkerKeyframe {
    pose: Pose3,
    /// `(marker_world_idx, observed_camera_point_mm)`
    obs: Vec<(usize, [f64; 3])>,
}

/// Persistent 3D world-space marker map ("Global Markers") for drift-free 6-DoF tracking,
/// safe relocalization, and saving/loading static scan setups to disk.
#[derive(Debug, Clone, Default)]
pub struct GlobalMarkerMap {
    pub markers_world: Vec<[f64; 3]>,
    pub normals_world: Vec<[f64; 3]>,
    /// Immutable unit viewing rays (marker -> camera at confirmation), used for
    /// relocalization front-hemisphere filtering and outward surface-normal orientation.
    pub view_dirs_world: Vec<[f64; 3]>,
    /// Classified physical inner reflective diameter in mm (`3.0` or `6.0`).
    pub diameters_world: Vec<f64>,
    /// Confirmation observations at insertion; coordinates remain fixed thereafter.
    /// Loaded markers use `u32::MAX`.
    pub obs_counts: Vec<u32>,
    pending: Vec<PendingMarker>,
    bundle_keyframes: Vec<MarkerKeyframe>,
}

impl GlobalMarkerMap {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.markers_world.clear();
        self.normals_world.clear();
        self.view_dirs_world.clear();
        self.diameters_world.clear();
        self.obs_counts.clear();
        self.pending.clear();
        self.bundle_keyframes.clear();
    }

    /// Record a marker keyframe for global bundle adjustment (spaced by `>= 30 mm` or `>= 15°`,
    /// or whenever new markers are admitted; capped at 128 keyframes).
    pub fn record_bundle_keyframe(
        &mut self,
        pose: Pose3,
        obs: Vec<(usize, [f64; 3])>,
        force: bool,
    ) {
        if obs.len() < 3 || self.bundle_keyframes.len() >= 128 {
            return;
        }
        if !force && let Some(last) = self.bundle_keyframes.last() {
            let dt = norm(sub(pose.t, last.pose.t));
            let tr = (0..3)
                .map(|r| {
                    pose.r[r][0] * last.pose.r[r][0]
                        + pose.r[r][1] * last.pose.r[r][1]
                        + pose.r[r][2] * last.pose.r[r][2]
                })
                .sum::<f64>();
            let cos_ang = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0);
            if dt < 30.0 && cos_ang > 15.0_f64.to_radians().cos() {
                return;
            }
        }
        self.bundle_keyframes.push(MarkerKeyframe { pose, obs });
    }

    /// Jointly optimize all recorded keyframe poses and non-frozen 3D marker coordinates via
    /// alternating SE(3) pose refinement + landmark averaging (global marker bundle adjustment).
    /// Returns the final RMS landmark residual in mm.
    pub fn optimize_bundle(&mut self, iterations: usize) -> f64 {
        if self.bundle_keyframes.len() < 2 || self.markers_world.len() < 3 {
            return 0.0;
        }
        let n_markers = self.markers_world.len();
        let has_frozen = self.obs_counts.contains(&u32::MAX);

        for _ in 0..iterations.max(1) {
            // Step 1: Refine each keyframe pose against current world landmarks (anchor kf[0]
            // unless frozen markers already fix the world gauge).
            let start_kf = usize::from(!has_frozen);
            for kf in &mut self.bundle_keyframes[start_kf..] {
                let mut src = Vec::with_capacity(kf.obs.len());
                let mut dst = Vec::with_capacity(kf.obs.len());
                for &(idx, p_cam) in &kf.obs {
                    if idx < n_markers {
                        src.push(p_cam);
                        dst.push(self.markers_world[idx]);
                    }
                }
                if src.len() >= 3
                    && let Some(refined) = align_correspondences(&src, &dst)
                {
                    kf.pose = refined;
                }
            }

            // Step 2: Update every non-frozen landmark to the mean of its reprojected observations.
            let mut sums = vec![[0.0f64; 3]; n_markers];
            let mut counts = vec![0u32; n_markers];
            for kf in &self.bundle_keyframes {
                for &(idx, p_cam) in &kf.obs {
                    if idx < n_markers && self.obs_counts.get(idx).copied().unwrap_or(0) != u32::MAX
                    {
                        let pw = kf.pose.transform_point(p_cam);
                        for a in 0..3 {
                            sums[idx][a] += pw[a];
                        }
                        counts[idx] += 1;
                    }
                }
            }
            for idx in 0..n_markers {
                if counts[idx] >= 2 {
                    let inv = 1.0 / f64::from(counts[idx]);
                    self.markers_world[idx] =
                        [sums[idx][0] * inv, sums[idx][1] * inv, sums[idx][2] * inv];
                }
            }
        }

        // Compute final RMS residual across all observations.
        let mut sq_sum = 0.0f64;
        let mut total = 0usize;
        for kf in &self.bundle_keyframes {
            for &(idx, p_cam) in &kf.obs {
                if idx < n_markers {
                    let d = sub(kf.pose.transform_point(p_cam), self.markers_world[idx]);
                    sq_sum += dot(d, d);
                    total += 1;
                }
            }
        }
        if total == 0 {
            0.0
        } else {
            (sq_sum / total as f64).sqrt()
        }
    }

    pub fn len(&self) -> usize {
        self.markers_world.len()
    }

    pub fn is_empty(&self) -> bool {
        self.markers_world.is_empty()
    }

    pub fn clear_pending(&mut self) {
        self.pending.clear();
    }

    /// Save Global Markers to a portable ASCII file (`# RAPTOR_GLOBAL_MARKERS v1`, `x y z nx ny nz` in mm).
    pub fn save_to_file(&self, path: &std::path::Path) -> std::io::Result<()> {
        use std::io::Write;
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)?;
        }
        let mut f = std::fs::File::create(path)?;
        writeln!(f, "# RAPTOR_GLOBAL_MARKERS v1")?;
        for (i, m) in self.markers_world.iter().enumerate() {
            let n = self
                .normals_world
                .get(i)
                .copied()
                .unwrap_or([0.0, 0.0, -1.0]);
            let d = self.diameters_world.get(i).copied().unwrap_or(6.0);
            writeln!(
                f,
                "{:.4} {:.4} {:.4} {:.6} {:.6} {:.6} {:.2}",
                m[0], m[1], m[2], n[0], n[1], n[2], d
            )?;
        }
        f.flush()
    }

    /// Load a saved Global Markers file; all loaded markers are frozen (`obs_count = u32::MAX`)
    /// so static setups lock immediately with zero drift.
    pub fn load_from_file(path: &std::path::Path) -> std::io::Result<Self> {
        let text = std::fs::read_to_string(path)?;
        let mut map = Self::new();
        for line in text.lines() {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            let vals: Vec<f64> = trimmed
                .split_whitespace()
                .filter_map(|t| t.parse::<f64>().ok())
                .collect();
            if vals.len() >= 3 {
                map.markers_world.push([vals[0], vals[1], vals[2]]);
                let n = if vals.len() >= 6 {
                    normalize([vals[3], vals[4], vals[5]])
                } else {
                    [0.0, 0.0, -1.0]
                };
                let d = vals.get(6).copied().filter(|v| *v > 0.5).unwrap_or(6.0);
                map.normals_world.push(n);
                map.view_dirs_world.push(n);
                map.diameters_world.push(d);
                map.obs_counts.push(u32::MAX);
            }
        }
        if map.is_empty() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "no valid markers found in file",
            ));
        }
        Ok(map)
    }

    /// Fast O(N*M) tracking from `prev_pose`, falling back to bounded global triangle
    /// relocalization only when `prev_pose` is `None` or fails to match.
    ///
    /// Known marker positions remain fixed. New markers require five consecutive
    /// consistent observations under a pose supported by most visible markers.
    #[allow(clippy::too_many_arguments)]
    pub fn track_or_relocalize(
        &mut self,
        obs_cam: &[[f64; 3]],
        prev_pose: Option<Pose3>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
    ) -> Option<MarkerMapMatch> {
        self.track_or_relocalize_with_diameters(
            obs_cam,
            None,
            prev_pose,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
            merge_radius_mm,
        )
    }

    /// Read-only localization against an already-seeded marker map (never mutates map or pending state).
    #[allow(clippy::too_many_arguments)]
    pub fn localize_with_diameters(
        &self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
    ) -> Option<MarkerMapMatch> {
        self.localize_with_prior(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            None,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
        )
    }

    /// Read-only localization with an optional IMU gravity-up prior
    /// `(cam_up_opt, world_up_opt, min_cos_angle)` applied during global hypothesis search.
    #[allow(clippy::too_many_arguments)]
    pub fn localize_with_prior(
        &self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
    ) -> Option<MarkerMapMatch> {
        let required = min_inliers.max(3);
        if self.markers_world.is_empty()
            || obs_cam.len() < required
            || obs_cam.iter().flatten().any(|v| !v.is_finite())
        {
            return None;
        }
        let (pose, matched_indices, rms_mm, _) = self.localize_pose(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            gravity_prior,
            edge_tol_mm,
            inlier_tol_mm,
            required,
            true,
        )?;
        let matched_known = matched_indices.len();
        Some(MarkerMapMatch {
            pose,
            matched_known,
            newly_added: 0,
            rms_mm,
            matched_indices,
        })
    }

    /// Read-only verification of a candidate relocalization pose against `obs_cam`.
    /// Unlike local tracking, this enforces the same strict global-relocalization consensus,
    /// front-hemisphere visibility, and tight RMS limits so confirmation frames cannot
    /// downgrade into loose 3-marker local locks on a wrong hypothesis.
    #[allow(clippy::too_many_arguments)]
    pub fn verify_relocalize_with_diameters(
        &self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        candidate_pose: Pose3,
        inlier_tol_mm: f64,
        min_inliers: usize,
    ) -> Option<MarkerMapMatch> {
        let required = min_inliers.max(3);
        if self.markers_world.is_empty()
            || obs_cam.len() < required
            || obs_cam.iter().flatten().any(|v| !v.is_finite())
        {
            return None;
        }
        let reloc_tol = inlier_tol_mm.min(1.0);
        let search_radius = (reloc_tol * 25.0).max(45.0);
        let coarse =
            self.unique_pairs_typed(obs_cam, obs_diameters_mm, &candidate_pose, search_radius);
        let min_global = if obs_cam.len() >= 4 {
            required.max(4)
        } else {
            required
        };
        let consensus = if obs_cam.len() >= 5 {
            min_global.max((obs_cam.len() * 2).div_ceil(3))
        } else {
            min_global.max((obs_cam.len() * 3).div_ceil(5))
        };
        if coarse.len() < consensus {
            return None;
        }
        let src: Vec<_> = coarse.iter().map(|&(i, _)| obs_cam[i]).collect();
        let dst: Vec<_> = coarse.iter().map(|&(_, j)| self.markers_world[j]).collect();
        let pose = align_correspondences(&src, &dst)?;
        let pairs = self.unique_pairs_typed(obs_cam, obs_diameters_mm, &pose, reloc_tol);
        if pairs.len() < consensus {
            return None;
        }
        let src: Vec<_> = pairs.iter().map(|&(i, _)| obs_cam[i]).collect();
        let dst: Vec<_> = pairs.iter().map(|&(_, j)| self.markers_world[j]).collect();
        let pose = align_correspondences(&src, &dst)?;
        let pairs = self.unique_pairs_typed(obs_cam, obs_diameters_mm, &pose, reloc_tol);
        if pairs.len() < consensus {
            return None;
        }
        let cam_back = [-pose.r[0][2], -pose.r[1][2], -pose.r[2][2]];
        let front_ok = pairs.iter().all(|&(_, j)| {
            self.view_dirs_world
                .get(j)
                .or_else(|| self.normals_world.get(j))
                .is_none_or(|&vd| dot(cam_back, vd) > 0.10)
        });
        if !front_ok {
            return None;
        }
        let rms_mm = (pairs
            .iter()
            .map(|&(i, j)| {
                let d = sub(pose.transform_point(obs_cam[i]), self.markers_world[j]);
                dot(d, d)
            })
            .sum::<f64>()
            / pairs.len() as f64)
            .sqrt();
        let rms_limit = match pairs.len() {
            0..=3 => reloc_tol.min(0.40),
            4 => reloc_tol.min(0.60),
            5..=6 => reloc_tol.min(0.85),
            _ => reloc_tol.min(1.05),
        };
        if rms_mm > rms_limit {
            return None;
        }
        let matched_indices: Vec<usize> = pairs.iter().map(|&(_, j)| j).collect();
        let matched_known = matched_indices.len();
        Some(MarkerMapMatch {
            pose,
            matched_known,
            newly_added: 0,
            rms_mm,
            matched_indices,
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn localize_pose(
        &self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        required: usize,
        allow_global: bool,
    ) -> Option<(Pose3, Vec<usize>, f64, bool)> {
        let mut pose = None;
        let mut tracked_locally = false;
        if let Some(previous) = prev_pose {
            // Keep local search radius tight enough that a stutter on a regular 20 mm
            // calibration board cannot silently snap onto an adjacent grid column.
            let search_radius = (inlier_tol_mm * 14.0).max(35.0);
            let pairs =
                self.unique_pairs_typed(obs_cam, obs_diameters_mm, &previous, search_radius);
            // Fit independent triples across well-spread pairs so an outlier in `pairs[0]`
            // cannot poison every hypothesis when > 9 markers are visible.
            let mut best: Vec<(usize, usize)> = Vec::new();
            let mut best_rms = f64::INFINITY;
            if pairs.len() >= required {
                let seed_n = pairs.len().min(9);
                let seed_idx: Vec<usize> =
                    (0..seed_n).map(|idx| idx * pairs.len() / seed_n).collect();
                for si in 0..seed_n {
                    let i = seed_idx[si];
                    for sj in (si + 1)..seed_n {
                        let j = seed_idx[sj];
                        for &k in &seed_idx[(sj + 1)..] {
                            let src = [
                                obs_cam[pairs[i].0],
                                obs_cam[pairs[j].0],
                                obs_cam[pairs[k].0],
                            ];
                            let dst = [
                                self.markers_world[pairs[i].1],
                                self.markers_world[pairs[j].1],
                                self.markers_world[pairs[k].1],
                            ];
                            if let Some(candidate) = align_correspondences(&src, &dst) {
                                let mut inliers = Vec::new();
                                let mut sum_d2 = 0.0;
                                for &(a, b) in &pairs {
                                    let d = sub(
                                        candidate.transform_point(obs_cam[a]),
                                        self.markers_world[b],
                                    );
                                    let d2 = dot(d, d);
                                    if d2 <= inlier_tol_mm * inlier_tol_mm {
                                        inliers.push((a, b));
                                        sum_d2 += d2;
                                    }
                                }
                                if !inliers.is_empty() {
                                    let rms = (sum_d2 / inliers.len() as f64).sqrt();
                                    if inliers.len() > best.len()
                                        || (inliers.len() == best.len() && rms < best_rms)
                                    {
                                        best = inliers;
                                        best_rms = rms;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if best.len() >= required {
                let src: Vec<_> = best.iter().map(|&(i, _)| obs_cam[i]).collect();
                let dst: Vec<_> = best.iter().map(|&(_, j)| self.markers_world[j]).collect();
                pose = align_correspondences(&src, &dst);
                tracked_locally = pose.is_some();
            }
        }
        let reloc_inlier_tol = inlier_tol_mm.min(1.6);
        if pose.is_none() && allow_global {
            // Use immutable viewing directions (not display surface normals) for
            // front-hemisphere filtering, full diameter typing, gravity prior, and ambiguity rejection.
            let view_dirs: Vec<[f64; 3]> = (0..self.len())
                .map(|i| {
                    self.view_dirs_world
                        .get(i)
                        .or_else(|| self.normals_world.get(i))
                        .copied()
                        .unwrap_or([0.0, 0.0, -1.0])
                })
                .collect();
            let dst_diameters =
                (!self.diameters_world.is_empty()).then_some(self.diameters_world.as_slice());
            pose = crate::multiscan::auto_align_by_markers_constrained(
                obs_cam,
                obs_diameters_mm,
                &self.markers_world,
                dst_diameters,
                Some(&view_dirs),
                gravity_prior,
                edge_tol_mm.min(1.4),
                reloc_inlier_tol,
                true,
            )
            .map(|m| m.pose);
        }
        let mut pose = pose?;
        let verify_tol = if tracked_locally {
            inlier_tol_mm
        } else {
            reloc_inlier_tol
        };
        let mut pairs = self.unique_pairs_typed(obs_cam, obs_diameters_mm, &pose, verify_tol);
        // Local continuous tracking allows panning into new markers as long as `required` known
        // markers stay locked; global relocalization requires >= 4 matched markers when >= 4 are
        // visible (and 67% majority consensus up to 6 markers). Once >= 6 distinct 3D markers agree
        // within sub-mm RMS, a random rigid collision is geometrically impossible even when many
        // newly visible unmapped markers are also in the frame (e.g. after Pause -> Resume).
        let consensus = if tracked_locally {
            required
        } else {
            let min_global = if obs_cam.len() >= 4 {
                required.max(4)
            } else {
                required
            };
            let frac_need = if obs_cam.len() >= 5 {
                (obs_cam.len() * 2).div_ceil(3)
            } else {
                (obs_cam.len() * 3).div_ceil(5)
            };
            min_global.max(frac_need.min(6))
        };
        if pairs.len() < consensus {
            return None;
        }
        let src: Vec<_> = pairs.iter().map(|&(i, _)| obs_cam[i]).collect();
        let dst: Vec<_> = pairs.iter().map(|&(_, j)| self.markers_world[j]).collect();
        pose = align_correspondences(&src, &dst)?;
        pairs = self.unique_pairs_typed(obs_cam, obs_diameters_mm, &pose, verify_tol);
        if pairs.len() < consensus {
            return None;
        }
        if !tracked_locally {
            let cam_back = [-pose.r[0][2], -pose.r[1][2], -pose.r[2][2]];
            let front_ok = pairs.iter().all(|&(_, j)| {
                self.view_dirs_world
                    .get(j)
                    .or_else(|| self.normals_world.get(j))
                    .is_none_or(|&vd| dot(cam_back, vd) > 0.10)
            });
            if !front_ok {
                return None;
            }
        }
        // While continuously tracked (`prev_pose.is_some()`), reject impossible single-frame
        // symmetric flips or periodic grid jumps that would ghost the scan and duplicate markers.
        if let Some(previous) = prev_pose {
            let trace_rel = (0..3)
                .map(|r| {
                    pose.r[r][0] * previous.r[r][0]
                        + pose.r[r][1] * previous.r[r][1]
                        + pose.r[r][2] * previous.r[r][2]
                })
                .sum::<f64>();
            let cos_angle = ((trace_rel - 1.0) * 0.5).clamp(-1.0, 1.0);
            let trans_jump = norm(sub(pose.t, previous.t));
            let (max_deg, max_trans) = if tracked_locally {
                (25.0_f64, 35.0)
            } else {
                (45.0_f64, 100.0)
            };
            if cos_angle < max_deg.to_radians().cos() || trans_jump > max_trans {
                return None;
            }
        }
        let rms_mm = (pairs
            .iter()
            .map(|&(i, j)| {
                let d = sub(pose.transform_point(obs_cam[i]), self.markers_world[j]);
                dot(d, d)
            })
            .sum::<f64>()
            / pairs.len() as f64)
            .sqrt();
        // Reject loose global relocalization fits that can teleport/rotate the camera on symmetric patterns.
        let global_rms_limit = match pairs.len() {
            0..=3 => reloc_inlier_tol.min(0.40),
            4 => reloc_inlier_tol.min(0.60),
            5..=6 => reloc_inlier_tol.min(0.85),
            _ => reloc_inlier_tol.min(1.05),
        };
        if !tracked_locally && rms_mm > global_rms_limit {
            return None;
        }
        if tracked_locally && rms_mm > inlier_tol_mm.min(1.5) {
            return None;
        }
        let matched_indices = pairs.iter().map(|&(_, j)| j).collect();
        Some((pose, matched_indices, rms_mm, tracked_locally))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn track_or_relocalize_with_diameters(
        &mut self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
    ) -> Option<MarkerMapMatch> {
        self.track_or_relocalize_with_prior(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            None,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
            merge_radius_mm,
        )
    }

    /// Local-only continuous tracking against `prev_pose` (never falls back to unconfirmed
    /// global 360° relocalization during brief occlusions; still seeds when the map is empty).
    #[allow(clippy::too_many_arguments)]
    pub fn track_local_with_prior(
        &mut self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
    ) -> Option<MarkerMapMatch> {
        self.track_with_prior_inner(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            gravity_prior,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
            merge_radius_mm,
            false,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn track_or_relocalize_with_prior(
        &mut self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
    ) -> Option<MarkerMapMatch> {
        self.track_with_prior_inner(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            gravity_prior,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
            merge_radius_mm,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn track_with_prior_inner(
        &mut self,
        obs_cam: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        prev_pose: Option<Pose3>,
        gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
        allow_global: bool,
    ) -> Option<MarkerMapMatch> {
        let required = min_inliers.max(3);
        if obs_cam.len() < required || obs_cam.iter().flatten().any(|v| !v.is_finite()) {
            self.pending.clear();
            return None;
        }
        let diameter_for = |idx: usize| -> f64 {
            obs_diameters_mm
                .and_then(|d| d.get(idx).copied())
                .filter(|v| v.is_finite() && *v > 0.5)
                .unwrap_or(6.0)
        };
        if self.markers_world.is_empty() {
            // Establish the initial reference only while the scanner is steady.
            let previous = std::mem::take(&mut self.pending);
            let mut used = vec![false; previous.len()];
            for (idx, &p) in obs_cam.iter().enumerate() {
                if self
                    .pending
                    .iter()
                    .any(|pm| norm(sub(p, pm.mean_pos())) <= merge_radius_mm)
                {
                    continue;
                }
                let prior = previous
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| !used[*i])
                    .filter(|(_, pm)| norm(sub(p, pm.mean_pos())) <= 2.5)
                    .min_by(|(_, a), (_, b)| {
                        norm(sub(p, a.mean_pos())).total_cmp(&norm(sub(p, b.mean_pos())))
                    });
                let diam = diameter_for(idx);
                let next = if let Some((i, pm)) = prior {
                    used[i] = true;
                    PendingMarker {
                        pos_sum: add(pm.pos_sum, p),
                        diam_mm: diam,
                        count: pm.count + 1,
                        misses: 0,
                    }
                } else {
                    PendingMarker {
                        pos_sum: p,
                        diam_mm: diam,
                        count: 1,
                        misses: 0,
                    }
                };
                if self.pending.len() < 256 {
                    self.pending.push(next);
                }
            }
            let confirmed: Vec<([f64; 3], f64)> = self
                .pending
                .iter()
                .filter(|pm| pm.count >= 5)
                .map(|pm| (pm.mean_pos(), pm.diam_mm))
                .collect();
            if confirmed.len() < required {
                return None;
            }
            self.markers_world = confirmed.iter().map(|&(p, _)| p).collect();
            self.diameters_world = confirmed.iter().map(|&(_, d)| d).collect();
            self.pending.clear();
            self.view_dirs_world = self
                .markers_world
                .iter()
                .map(|&p| {
                    let v = [-p[0], -p[1], -p[2]];
                    if norm(v) > 1e-6 {
                        normalize(v)
                    } else {
                        [0.0, 0.0, -1.0]
                    }
                })
                .collect();
            // Adopt a trimmed coplanar marker plane normal whenever 4+ nearby markers
            // share a common plane (e.g. table/board at scan start); non-coplanar 3D
            // markers default to camera view_dir until live surface vertices lock them.
            self.normals_world = self
                .markers_world
                .iter()
                .zip(self.view_dirs_world.iter())
                .map(|(&p, &vd)| {
                    crate::multiscan::estimate_coplanar_marker_normal(
                        p,
                        vd,
                        &self.markers_world,
                        180.0,
                    )
                    .unwrap_or(vd)
                })
                .collect();
            self.obs_counts.resize(self.len(), 5);
            let seed_obs: Vec<(usize, [f64; 3])> = self
                .markers_world
                .iter()
                .enumerate()
                .map(|(i, &p)| (i, p))
                .collect();
            self.record_bundle_keyframe(Pose3::identity(), seed_obs, true);
            return Some(MarkerMapMatch {
                pose: Pose3::identity(),
                matched_known: self.len(),
                newly_added: self.len(),
                rms_mm: 0.0,
                matched_indices: (0..self.len()).collect(),
            });
        }

        let Some((pose, mut matched_indices, rms_mm, tracked_locally)) = self.localize_pose(
            obs_cam,
            obs_diameters_mm,
            prev_pose,
            gravity_prior,
            edge_tol_mm,
            inlier_tol_mm,
            required,
            allow_global,
        ) else {
            self.pending.clear();
            return None;
        };
        let matched_known = matched_indices.len();
        // No map mutation until a locally-tracked pose has passed consensus and residual checks.
        // Allow registering new markers while panning into new areas (no >50% known-ratio gate)
        // as long as local tracking is tight and `required` known markers remain locked.
        let old_len = self.len();
        let newly_added =
            if tracked_locally && rms_mm <= inlier_tol_mm.min(0.75) && matched_known >= required {
                self.register_new_markers(
                    obs_cam,
                    obs_diameters_mm,
                    &pose,
                    merge_radius_mm,
                    inlier_tol_mm.min(0.6),
                )
            } else {
                self.pending.clear();
                0
            };
        if newly_added > 0 {
            matched_indices.extend(old_len..self.len());
        }
        if tracked_locally && rms_mm <= inlier_tol_mm.min(0.75) && matched_known >= required {
            let kf_obs: Vec<(usize, [f64; 3])> = obs_cam
                .iter()
                .filter_map(|&p_cam| {
                    let pw = pose.transform_point(p_cam);
                    self.markers_world
                        .iter()
                        .enumerate()
                        .map(|(j, &m)| (j, norm(sub(pw, m))))
                        .filter(|&(_, d)| d <= inlier_tol_mm)
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|(j, _)| (j, p_cam))
                })
                .collect();
            self.record_bundle_keyframe(pose, kf_obs, newly_added > 0);
        }
        Some(MarkerMapMatch {
            pose,
            matched_known,
            newly_added,
            rms_mm,
            matched_indices,
        })
    }

    fn unique_pairs_typed(
        &self,
        observations: &[[f64; 3]],
        obs_diameters_mm: Option<&[f64]>,
        pose: &Pose3,
        radius: f64,
    ) -> Vec<(usize, usize)> {
        let mut edges = Vec::new();
        for (i, &p) in observations.iter().enumerate() {
            let d_obs = obs_diameters_mm.and_then(|ds| ds.get(i).copied());
            let world = pose.transform_point(p);
            for (j, &q) in self.markers_world.iter().enumerate() {
                if let (Some(do_mm), Some(&dm_mm)) = (d_obs, self.diameters_world.get(j))
                    && (do_mm - dm_mm).abs() > 1.5
                {
                    continue;
                }
                let d = sub(world, q);
                let d2 = dot(d, d);
                if d2 <= radius * radius {
                    edges.push((d2, i, j));
                }
            }
        }
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut used_obs = vec![false; observations.len()];
        let mut used_map = vec![false; self.len()];
        let mut pairs = Vec::new();
        for (_, i, j) in edges {
            if !used_obs[i] && !used_map[j] {
                used_obs[i] = true;
                used_map[j] = true;
                pairs.push((i, j));
            }
        }
        pairs
    }

    fn register_new_markers(
        &mut self,
        observations: &[[f64; 3]],
        diameters_mm: Option<&[f64]>,
        pose: &Pose3,
        radius: f64,
        confirmation_radius: f64,
    ) -> usize {
        let previous = std::mem::take(&mut self.pending);
        let mut used = vec![false; previous.len()];
        let mut added = 0;
        for (idx, &p) in observations.iter().enumerate() {
            let world = pose.transform_point(p);
            if self
                .markers_world
                .iter()
                .any(|&q| norm(sub(world, q)) <= radius)
            {
                continue;
            }
            let diam = diameters_mm
                .and_then(|d| d.get(idx).copied())
                .filter(|v| v.is_finite() && *v > 0.5)
                .unwrap_or(6.0);
            let prior = previous
                .iter()
                .enumerate()
                .filter(|(i, _)| !used[*i])
                .filter(|(_, pm)| (pm.diam_mm - diam).abs() <= 1.0)
                .map(|(i, pm)| (i, norm(sub(world, pm.mean_pos())), pm))
                .filter(|(_, d, _)| *d <= confirmation_radius)
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let next = if let Some((i, _, pm)) = prior {
                used[i] = true;
                PendingMarker {
                    pos_sum: add(pm.pos_sum, world),
                    diam_mm: diam,
                    count: pm.count + 1,
                    misses: 0,
                }
            } else {
                PendingMarker {
                    pos_sum: world,
                    diam_mm: diam,
                    count: 1,
                    misses: 0,
                }
            };
            if next.count >= 3 && self.len() < 256 {
                let mean = next.mean_pos();
                let v = sub(pose.t, mean);
                let view_dir = if norm(v) > 1e-6 {
                    normalize(v)
                } else {
                    normalize([-pose.r[0][2], -pose.r[1][2], -pose.r[2][2]])
                };
                let init_normal = crate::multiscan::estimate_coplanar_marker_normal(
                    mean,
                    view_dir,
                    &self.markers_world,
                    180.0,
                )
                .unwrap_or(view_dir);
                self.markers_world.push(mean);
                self.normals_world.push(init_normal);
                self.view_dirs_world.push(view_dir);
                self.diameters_world.push(next.diam_mm);
                self.obs_counts.push(next.count);
                added += 1;
            } else if self.pending.len() < 256 {
                self.pending.push(next);
            }
        }
        // Keep unmatched pending candidates alive for 1 missed frame so a brief blink
        // during panning does not wipe confirmation progress.
        for (i, mut pm) in previous.into_iter().enumerate() {
            if !used[i] && pm.misses == 0 && self.pending.len() < 256 {
                pm.misses = 1;
                self.pending.push(pm);
            }
        }
        added
    }

    /// Seed the map on the first valid marker frame, or rigidly match `obs_cam` against
    /// existing world markers via congruent 3D triangle matching (`auto_align_by_markers`).
    pub fn seed_or_match(
        &mut self,
        obs_cam: &[[f64; 3]],
        edge_tol_mm: f64,
        inlier_tol_mm: f64,
        min_inliers: usize,
        merge_radius_mm: f64,
    ) -> Option<MarkerMapMatch> {
        self.track_or_relocalize(
            obs_cam,
            None,
            edge_tol_mm,
            inlier_tol_mm,
            min_inliers,
            merge_radius_mm,
        )
    }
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

    #[test]
    fn tracking_monitor_freezes_on_loss_and_relocalizes() {
        let mut mon = TrackingMonitor::new(TrackingMonitorConfig {
            require_markers: true,
            min_markers: 3,
            min_points: 20,
            lost_after_bad_frames: 2,
            relocalize_after_good_frames: 2,
            ..Default::default()
        });
        let good = FrameTrackingObs {
            valid_points: 500,
            markers_seen: 5,
            matched_known_markers: Some(5),
            in_working_range: true,
            icp_rms_mm: Some(0.1),
            motion_delta_mm: Some(1.0),
        };
        let bad_markers = FrameTrackingObs {
            valid_points: 500,
            markers_seen: 1,
            matched_known_markers: Some(1),
            in_working_range: true,
            icp_rms_mm: None,
            motion_delta_mm: None,
        };

        assert!(mon.update_frame(1, 0.1, good));
        assert_eq!(mon.state(), TrackingState::Locked);

        // 1st bad frame -> Degraded
        assert!(mon.update_frame(2, 0.2, bad_markers));
        assert!(matches!(mon.state(), TrackingState::Degraded(_)));

        // 2nd bad frame -> Lost (freezes integration, never aborts)
        assert!(!mon.update_frame(3, 0.3, bad_markers));
        assert!(mon.is_lost());
        assert_eq!(mon.lost_count, 1);

        // 1st good frame after loss -> still waiting for relocalize_after_good_frames
        assert!(!mon.update_frame(4, 0.4, good));
        assert!(mon.is_lost());

        // 2nd good frame -> relocalized!
        assert!(mon.update_frame(5, 0.5, good));
        assert_eq!(mon.state(), TrackingState::Locked);
        assert_eq!(mon.relocalized_count, 1);
        assert_eq!(mon.trace.len(), 4);
    }

    #[test]
    fn marker_map_rejects_unrelated_markers_and_relocalizes_on_known_ones() {
        let mut map = GlobalMarkerMap::new();
        // Side A: 5 asymmetric markers
        let side_a = [
            [0.0, 0.0, 250.0],
            [42.0, 5.0, 252.0],
            [11.0, 57.0, 248.0],
            [68.0, 49.0, 255.0],
            [-23.0, 31.0, 249.0],
        ];
        for _ in 0..4 {
            assert!(map.seed_or_match(&side_a, 1.5, 1.5, 3, 8.0).is_none());
        }
        let seed = map
            .seed_or_match(&side_a, 1.5, 1.5, 3, 8.0)
            .expect("seeded after stable observations");
        assert_eq!(seed.matched_known, 5);
        assert_eq!(map.len(), 5);

        // Completely unrelated markers at another location (different pairwise distances)
        let unrelated = [
            [0.0, 0.0, 260.0],
            [19.0, 0.0, 260.0],
            [0.0, 23.0, 260.0],
            [27.0, 31.0, 265.0],
            [-14.0, 18.0, 255.0],
        ];
        assert!(
            map.seed_or_match(&unrelated, 1.5, 1.5, 3, 8.0).is_none(),
            "must reject unrelated markers instead of polluting point cloud"
        );
        assert_eq!(map.len(), 5);

        // Return to Side A from a new 6-DoF scanner pose + 1 new overlapping marker
        let cam_to_world = Pose3 {
            r: exp_so3([0.18, -0.22, 0.35]),
            t: [18.0, -12.0, 7.5],
        };
        let world_to_cam = cam_to_world.inverse();
        let mut reloc_obs: Vec<[f64; 3]> = side_a
            .iter()
            .take(4)
            .map(|p| world_to_cam.transform_point(*p))
            .collect();
        let new_world_marker = [95.0, -15.0, 260.0];
        reloc_obs.push(world_to_cam.transform_point(new_world_marker));

        let m = map
            .seed_or_match(&reloc_obs, 1.5, 1.5, 3, 8.0)
            .expect("relocalized onto known Side A markers");
        assert_eq!(m.matched_known, 4);
        assert_eq!(m.newly_added, 0);
        assert_eq!(map.len(), 5);
        for _ in 0..9 {
            map.track_or_relocalize(&reloc_obs, Some(m.pose), 1.5, 1.5, 3, 8.0)
                .unwrap();
        }
        assert_eq!(map.len(), 6);
        assert!(m.rms_mm < 0.1);
    }

    #[test]
    fn marker_jitter_and_transient_outlier_do_not_grow_or_move_map() {
        let points = [
            [0.0, 0.0, 300.0],
            [40.0, 0.0, 310.0],
            [0.0, 55.0, 300.0],
            [60.0, 70.0, 320.0],
            [90.0, 15.0, 305.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&points, None, 1.0, 1.0, 4, 8.0);
        }
        let original = map.markers_world.clone();
        let mut pose = Some(Pose3::identity());
        for frame in 0..30 {
            let mut observed = points.to_vec();
            for (i, p) in observed.iter_mut().enumerate() {
                p[0] += ((frame + i) % 3) as f64 * 0.05;
            }
            if frame % 3 == 0 {
                observed.push([140.0, 90.0, 300.0]);
            }
            let result = map
                .track_or_relocalize(&observed, pose, 1.0, 1.0, 4, 8.0)
                .unwrap();
            assert_eq!(result.matched_known, 5);
            pose = Some(result.pose);
        }
        assert_eq!(map.markers_world, original);
    }

    #[test]
    fn duplicate_observations_cannot_seed_or_mutate_a_map() {
        let mut map = GlobalMarkerMap::new();
        for _ in 0..6 {
            assert!(
                map.track_or_relocalize(&[[0.0, 0.0, 300.0]; 6], None, 1.0, 1.0, 3, 8.0)
                    .is_none()
            );
        }
        assert!(map.is_empty());
        let points = [
            [0.0, 0.0, 300.0],
            [40.0, 0.0, 310.0],
            [0.0, 55.0, 300.0],
            [60.0, 70.0, 320.0],
        ];
        for _ in 0..5 {
            map.track_or_relocalize(&points, None, 1.0, 1.0, 3, 8.0);
        }
        let before = map.markers_world.clone();
        assert!(
            map.track_or_relocalize(
                &[[0.0, 0.0, 300.0]; 6],
                Some(Pose3::identity()),
                1.0,
                1.0,
                3,
                8.0
            )
            .is_none()
        );
        assert_eq!(map.markers_world, before);
    }

    #[test]
    fn rotation_align_to_plus_y_levels_downward_table() {
        // Pointing straight down: proper acceleration (up) is [0, 0, -1]
        let r = rotation_align_to_plus_y([0.0, 0.0, -9.81]);
        let up_mapped = [-r[0][2], -r[1][2], -r[2][2]];
        assert!((up_mapped[1] - 1.0).abs() < 1e-6);
        // Table normal (toward scanner = -Z) maps to +Y (horizontal XZ plane)
        let down_mapped = [r[0][2], r[1][2], r[2][2]];
        assert!((down_mapped[1] + 1.0).abs() < 1e-6);
    }

    #[test]
    fn global_marker_map_save_and_load_roundtrip_freezes_markers() {
        let mut map = GlobalMarkerMap::new();
        map.markers_world = vec![[10.5, -20.25, 250.0], [50.0, 15.0, 260.5]];
        map.normals_world = vec![[0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
        map.obs_counts = vec![5, 5];

        let tmp = std::env::temp_dir().join("raptor_global_markers_test.raptor-markers");
        map.save_to_file(&tmp).expect("save global markers");
        let loaded = GlobalMarkerMap::load_from_file(&tmp).expect("load global markers");
        let _ = std::fs::remove_file(&tmp);

        assert_eq!(loaded.len(), 2);
        assert!((loaded.markers_world[0][0] - 10.5).abs() < 1e-3);
        assert!((loaded.markers_world[1][2] - 260.5).abs() < 1e-3);
        assert_eq!(loaded.obs_counts, vec![u32::MAX, u32::MAX]);
    }

    #[test]
    fn local_tracking_survives_moderate_motion_and_new_markers() {
        let world_known = [
            [0.0, 0.0, 300.0],
            [50.0, 0.0, 305.0],
            [0.0, 60.0, 295.0],
            [60.0, 55.0, 310.0],
            [90.0, 10.0, 300.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&world_known, None, 2.5, 2.5, 3, 8.0);
        }
        assert_eq!(map.len(), 5);

        // Move scanner ~22 mm and ~4 deg while panning into 4 brand-new markers (4 known + 4 new).
        let moved_pose = Pose3 {
            r: exp_so3([0.05, -0.06, 0.03]),
            t: [18.0, -10.0, 6.0],
        };
        let inv = moved_pose.inverse();
        let new_world = [
            [130.0, 0.0, 300.0],
            [140.0, 50.0, 305.0],
            [125.0, 85.0, 298.0],
            [165.0, 30.0, 312.0],
        ];
        let mut obs: Vec<[f64; 3]> = world_known
            .iter()
            .take(4)
            .chain(new_world.iter())
            .map(|p| inv.transform_point(*p))
            .collect();
        // Add one corrupted outlier marker to verify triple RANSAC immunity.
        obs.push([25.0, -40.0, 280.0]);

        let m = map
            .track_or_relocalize(&obs, Some(Pose3::identity()), 2.5, 2.5, 3, 8.0)
            .expect("local tracking must hold through 20+ mm motion and new markers");
        assert_eq!(m.matched_known, 4);
        assert!(m.rms_mm < 0.05, "rms={}", m.rms_mm);
        for k in 0..3 {
            assert!((m.pose.t[k] - moved_pose.t[k]).abs() < 0.05);
        }
    }

    #[test]
    fn relocalization_recovers_large_rotation_and_rejects_underside_planar_flip() {
        // Planar symmetric rectangle of markers on Z = 300 mm (prone to 180° underside flip).
        let planar = [
            [-40.0, -30.0, 300.0],
            [40.0, -30.0, 300.0],
            [40.0, 30.0, 300.0],
            [-40.0, 30.0, 300.0],
            [0.0, -10.0, 300.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&planar, None, 2.5, 2.5, 3, 8.0);
        }

        // Regain tracking after a large 135° in-plane roll + tilt while still viewing from the front.
        let gt = Pose3 {
            r: exp_so3([0.25, -0.20, 2.35]),
            t: [35.0, -25.0, 15.0],
        };
        let inv = gt.inverse();
        let obs: Vec<[f64; 3]> = planar.iter().map(|p| inv.transform_point(*p)).collect();

        // Global relocalization (prev_pose = None, simulating tracking lost & regained).
        let m = map
            .track_or_relocalize(&obs, None, 2.5, 2.5, 3, 8.0)
            .expect("must relocalize at 135 deg rotation");
        let cam_back = [-m.pose.r[0][2], -m.pose.r[1][2], -m.pose.r[2][2]];
        assert!(
            dot(cam_back, [0.0, 0.0, -1.0]) > 0.5,
            "relocalized behind marker plane: cam_back={cam_back:?}"
        );
        for k in 0..3 {
            assert!((m.pose.t[k] - gt.t[k]).abs() < 0.05);
            for j in 0..3 {
                assert!((m.pose.r[k][j] - gt.r[k][j]).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn relocalization_rejects_ambiguous_triangle_and_resolves_with_diameters() {
        let mut map = GlobalMarkerMap::new();
        // Two congruent triangles at two different locations in the same global map.
        let tri_a = [[0.0, 0.0, 300.0], [45.0, 0.0, 300.0], [12.0, 52.0, 300.0]];
        let tri_b = [
            [200.0, 0.0, 300.0],
            [245.0, 0.0, 300.0],
            [212.0, 52.0, 300.0],
        ];
        map.markers_world.extend(tri_a);
        map.markers_world.extend(tri_b);
        map.normals_world.resize(6, [0.0, 0.0, -1.0]);
        map.view_dirs_world.resize(6, [0.0, 0.0, -1.0]);
        map.diameters_world = vec![3.0, 6.0, 6.0, 6.0, 6.0, 6.0];
        map.obs_counts.resize(6, 5);

        let gt = Pose3 {
            r: exp_so3([0.1, -0.15, 0.4]),
            t: [10.0, -5.0, 4.0],
        };
        let inv = gt.inverse();
        let obs: Vec<[f64; 3]> = tri_a.iter().map(|p| inv.transform_point(*p)).collect();

        // Without diameters, both triangles match equally well -> must reject as ambiguous.
        assert!(
            map.track_or_relocalize_with_diameters(&obs, None, None, 1.5, 1.5, 3, 8.0)
                .is_none(),
            "ambiguous 3-marker triangle must be rejected"
        );

        // With diameters (3 mm + 6 mm + 6 mm), only tri_a matches -> uniquely relocalizes.
        let m = map
            .track_or_relocalize_with_diameters(
                &obs,
                Some(&[3.0, 6.0, 6.0]),
                None,
                1.5,
                1.5,
                3,
                8.0,
            )
            .expect("diameter-typed triangle must uniquely relocalize");
        for k in 0..3 {
            assert!((m.pose.t[k] - gt.t[k]).abs() < 0.05);
        }
    }

    #[test]
    fn panning_into_new_markers_retains_them_across_single_blink() {
        let initial = [
            [0.0, 0.0, 300.0],
            [45.0, 5.0, 302.0],
            [10.0, 55.0, 298.0],
            [62.0, 48.0, 305.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&initial, None, 2.5, 2.5, 3, 8.0);
        }
        assert_eq!(map.len(), 4);

        // Pan so 3 known + 5 new markers are visible (pairs * 2 < obs_cam.len()).
        let new_world = [
            [110.0, 0.0, 300.0],
            [125.0, 45.0, 304.0],
            [140.0, 80.0, 299.0],
            [165.0, 20.0, 306.0],
            [180.0, 65.0, 301.0],
        ];
        let mut obs: Vec<[f64; 3]> = initial.iter().take(3).copied().collect();
        obs.extend(new_world);

        let mut pose = Some(Pose3::identity());
        for frame in 0..7 {
            if frame == 3 {
                // Single-frame blink where only the 3 known markers are seen.
                let m = map
                    .track_or_relocalize(&initial[..3], pose, 2.5, 2.5, 3, 8.0)
                    .unwrap();
                pose = Some(m.pose);
            } else {
                let m = map
                    .track_or_relocalize(&obs, pose, 2.5, 2.5, 3, 8.0)
                    .unwrap();
                pose = Some(m.pose);
            }
        }
        assert_eq!(
            map.len(),
            9,
            "all 5 new markers must be retained while panning"
        );
        assert_eq!(map.view_dirs_world.len(), 9);
    }

    #[test]
    fn corrupted_display_normals_do_not_break_relocalization() {
        let side = [
            [0.0, 0.0, 260.0],
            [42.0, 5.0, 262.0],
            [11.0, 57.0, 258.0],
            [68.0, 49.0, 265.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&side, None, 1.5, 1.5, 3, 8.0);
        }
        // Corrupt display normals to point away from the camera.
        map.normals_world.fill([0.0, 0.0, 1.0]);
        let gt = Pose3 {
            r: exp_so3([0.15, -0.1, 0.5]),
            t: [12.0, -8.0, 5.0],
        };
        let inv = gt.inverse();
        let obs: Vec<[f64; 3]> = side.iter().map(|p| inv.transform_point(*p)).collect();
        let m = map
            .track_or_relocalize(&obs, None, 1.5, 1.5, 3, 8.0)
            .expect("immutable view_dirs_world must keep relocalization working");
        assert_eq!(m.matched_known, 4);
    }

    #[test]
    fn local_tracking_with_over_nine_markers_survives_corrupted_first_pair() {
        let mut world = Vec::new();
        for i in 0..12 {
            let a = i as f64 * 0.52;
            world.push([
                70.0 * a.cos() + (i % 3) as f64 * 8.0,
                70.0 * a.sin() + (i / 3) as f64 * 12.0,
                280.0 + (i % 4) as f64 * 15.0,
            ]);
        }
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&world, None, 2.0, 2.0, 3, 8.0);
        }
        assert_eq!(map.len(), 12);

        let moved = Pose3 {
            r: exp_so3([0.04, -0.05, 0.06]),
            t: [12.0, -7.0, 5.0],
        };
        let inv = moved.inverse();
        let mut obs: Vec<[f64; 3]> = world.iter().map(|p| inv.transform_point(*p)).collect();
        // Corrupt the first marker (index 0) by 12 mm (simulating laser-line pull)
        // while keeping it closer to its prior than the rest so it lands at pairs[0].
        obs[0] = [world[0][0] + 0.1, world[0][1], world[0][2]];

        let m = map
            .track_or_relocalize(&obs, Some(Pose3::identity()), 2.0, 2.0, 3, 8.0)
            .expect("must survive corrupted pairs[0] with 12 markers");
        assert_eq!(m.matched_known, 11);
        assert!(m.rms_mm < 0.05, "rms={}", m.rms_mm);
        assert_eq!(m.matched_indices.len(), 11);
        assert!(!m.matched_indices.contains(&0));
    }

    #[test]
    fn verify_relocalize_rejects_partial_or_loose_candidate_and_accepts_tight_match() {
        let world = [
            [0.0, 0.0, 280.0],
            [45.0, 4.0, 282.0],
            [10.0, 56.0, 278.0],
            [68.0, 48.0, 285.0],
            [-24.0, 34.0, 281.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&world, None, 1.5, 1.5, 3, 8.0);
        }
        let gt = Pose3 {
            r: exp_so3([0.12, -0.15, 0.3]),
            t: [14.0, -9.0, 6.0],
        };
        let inv = gt.inverse();
        let obs: Vec<[f64; 3]> = world.iter().map(|p| inv.transform_point(*p)).collect();

        // Tight match verifies cleanly.
        let ok = map
            .verify_relocalize_with_diameters(&obs, None, gt, 2.5, 4)
            .expect("true relocalization pose must verify");
        assert_eq!(ok.matched_known, 5);
        assert!(ok.rms_mm < 0.05);

        // Corrupt 2 of 5 markers so only 3 match (< 4 required when >= 4 visible): must reject!
        let mut bad_obs = obs.clone();
        bad_obs[3] = [180.0, -90.0, 310.0];
        bad_obs[4] = [-140.0, 110.0, 260.0];
        assert!(
            map.verify_relocalize_with_diameters(&bad_obs, None, gt, 2.5, 4)
                .is_none(),
            "relocalization verification must reject 3/5 partial match instead of downgrading to local tracking"
        );
    }

    #[test]
    fn relocalization_survives_large_map_with_unmapped_first_marker_and_noise() {
        // 40-marker map on a 3D surface with deterministic pseudo-random jitter so edge
        // lengths have realistic collisions.
        let mut map = GlobalMarkerMap::new();
        for i in 0..40usize {
            let gx = (i % 8) as f64 * 35.0;
            let gy = (i / 8) as f64 * 35.0;
            let jx = ((i * 37) % 19) as f64 - 9.0;
            let jy = ((i * 53) % 17) as f64 - 8.0;
            let jz = ((i * 29) % 13) as f64 - 6.0;
            map.markers_world.push([gx + jx, gy + jy, 280.0 + jz]);
            map.normals_world.push([0.0, 0.0, -1.0]);
            map.view_dirs_world.push([0.0, 0.0, -1.0]);
            map.diameters_world.push(6.0);
            map.obs_counts.push(5);
        }

        let gt = Pose3 {
            r: exp_so3([0.22, -0.18, 1.15]),
            t: [45.0, -30.0, 20.0],
        };
        let inv = gt.inverse();
        // Place an unmapped outlier marker at index 0 followed by 6 known markers with 0.15 mm noise.
        let mut obs = vec![[-120.0, -90.0, 275.0]];
        for (k, &idx) in [5usize, 6, 13, 14, 21, 22].iter().enumerate() {
            let mut p = inv.transform_point(map.markers_world[idx]);
            p[0] += if k % 2 == 0 { 0.12 } else { -0.10 };
            p[1] += if k % 3 == 0 { -0.11 } else { 0.09 };
            p[2] += if k % 2 == 1 { 0.14 } else { -0.13 };
            obs.push(p);
        }

        let m = map
            .localize_with_prior(&obs, None, None, None, 2.5, 2.5, 4)
            .expect("must relocalize accurately despite unmapped obs[0] on 40-marker map");
        assert_eq!(m.matched_known, 6);
        assert!(m.rms_mm < 0.25, "rms={}", m.rms_mm);
        assert!(
            norm(sub(m.pose.t, gt.t)) < 3.0,
            "translation error too large: {:?} vs {:?}",
            m.pose.t,
            gt.t
        );
    }

    #[test]
    fn relocalization_uses_gravity_prior_to_disambiguate_congruent_constellations() {
        let base = [
            [0.0, 0.0, 280.0],
            [45.0, 0.0, 280.0],
            [12.0, 52.0, 280.0],
            [64.0, 46.0, 283.0],
        ];
        // Second identical constellation rotated 180° in-plane at another location.
        let rot180 = exp_so3([0.0, 0.0, std::f64::consts::PI]);
        let mut map = GlobalMarkerMap::new();
        for &p in &base {
            map.markers_world.push(p);
            map.normals_world.push([0.0, 0.0, -1.0]);
            map.view_dirs_world.push([0.0, 0.0, -1.0]);
            map.diameters_world.push(6.0);
            map.obs_counts.push(5);
        }
        for &p in &base {
            let rp = [
                rot180[0][0] * p[0] + rot180[0][1] * p[1] + 250.0,
                rot180[1][0] * p[0] + rot180[1][1] * p[1],
                p[2],
            ];
            map.markers_world.push(rp);
            map.normals_world.push([0.0, 0.0, -1.0]);
            map.view_dirs_world.push([0.0, 0.0, -1.0]);
            map.diameters_world.push(6.0);
            map.obs_counts.push(5);
        }

        let gt = Pose3 {
            r: exp_so3([0.1, -0.05, 0.15]),
            t: [8.0, -4.0, 3.0],
        };
        let inv = gt.inverse();
        let obs: Vec<[f64; 3]> = base.iter().map(|p| inv.transform_point(*p)).collect();

        // Without gravity prior, both congruent constellations match -> rejected as ambiguous.
        assert!(
            map.localize_with_prior(&obs, None, None, None, 1.5, 1.5, 4)
                .is_none(),
            "congruent constellations without gravity prior must be rejected as ambiguous"
        );

        // World up along optical -Y (camera upright); rotated-180° copy maps up to +Y and is rejected.
        let world_up = [0.0, -1.0, 0.0];
        let cam_up = [-inv.r[0][1], -inv.r[1][1], -inv.r[2][1]];
        let m = map
            .localize_with_prior(
                &obs,
                None,
                None,
                Some((cam_up, world_up, 0.85)),
                1.5,
                1.5,
                4,
            )
            .expect("gravity prior must disambiguate upright constellation from 180-deg copy");
        assert!(norm(sub(m.pose.t, gt.t)) < 0.1);
    }

    #[test]
    fn seed_markers_on_tilted_plane_snap_to_plane_normal_not_camera_view_ray() {
        // 4 markers on a plane tilted 35° around Y (so plane normal != camera view ray [0,0,-1])
        // plus 2 elevated object markers above the plane.
        let tilt = 35.0_f64.to_radians();
        let expected_n = [tilt.sin(), 0.0, -tilt.cos()];
        let make_on_plane =
            |u: f64, v: f64| -> [f64; 3] { [u * tilt.cos(), v, 300.0 + u * tilt.sin()] };
        let pts = [
            make_on_plane(-40.0, -30.0),
            make_on_plane(45.0, -25.0),
            make_on_plane(35.0, 40.0),
            make_on_plane(-35.0, 35.0),
            // Two markers on a 3D object 35 mm above the table plane:
            [0.0, 0.0, 265.0],
            [20.0, 15.0, 260.0],
        ];
        let mut map = GlobalMarkerMap::new();
        for _ in 0..5 {
            map.track_or_relocalize(&pts, None, 1.5, 1.5, 3, 8.0);
        }
        assert_eq!(map.len(), 6);
        // All 4 table markers must adopt the tilted plane normal (~35° from camera Z), not vd!
        for (i, &n) in map.normals_world.iter().enumerate().take(4) {
            let alignment = dot(n, expected_n);
            assert!(
                alignment > 0.999,
                "table marker {i} normal {n:?} should match tilted plane {expected_n:?} (dot={alignment})"
            );
        }
    }

    #[test]
    fn bundle_adjustment_closes_drifted_marker_loop() {
        let mut map = GlobalMarkerMap::new();
        let truth = [
            [0.0, 0.0, 250.0],
            [80.0, 0.0, 250.0],
            [80.0, 60.0, 260.0],
            [0.0, 60.0, 245.0],
        ];
        map.markers_world = vec![
            truth[0],
            truth[1],
            [truth[2][0] + 2.0, truth[2][1] - 1.5, truth[2][2] + 1.0],
            [truth[3][0] - 1.8, truth[3][1] + 1.2, truth[3][2] - 0.8],
        ];
        map.obs_counts = vec![5; 4];

        let p0 = Pose3::identity();
        let p1 = Pose3 {
            r: exp_so3([0.1, -0.15, 0.05]),
            t: [20.0, -10.0, 15.0],
        };
        let p2 = Pose3 {
            r: exp_so3([-0.12, 0.18, -0.08]),
            t: [-25.0, 15.0, -10.0],
        };
        for pose in [p0, p1, p2] {
            let inv = pose.inverse();
            let obs: Vec<(usize, [f64; 3])> = truth
                .iter()
                .enumerate()
                .map(|(i, &p)| (i, inv.transform_point(p)))
                .collect();
            map.record_bundle_keyframe(pose, obs, true);
        }
        let rms = map.optimize_bundle(25);
        assert!(
            rms < 0.05,
            "bundle adjustment should close loop drift, got rms={rms}"
        );
    }
}
