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

/// Reason why real-time tracking dropped on a frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrackingLossReason {
    InsufficientMarkers { seen: usize, required: usize },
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
            Self::InsufficientPoints { count, required } => {
                write!(f, "too few surface points ({count}/{required})")
            }
            Self::HighRmsError { rms_mm, limit_mm } => {
                write!(f, "ICP residual too high ({rms_mm:.2} > {limit_mm:.2} mm)")
            }
            Self::OutOfWorkingRange => write!(f, "target outside 150-400 mm working range"),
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
            min_points: 20,
            max_icp_rms_mm: 1.5,
            max_motion_mm: 35.0,
            lost_after_bad_frames: 3,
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
        if self.cfg.require_markers && obs.markers_seen < self.cfg.min_markers {
            return Some(TrackingLossReason::InsufficientMarkers {
                seen: obs.markers_seen,
                required: self.cfg.min_markers,
            });
        }
        if obs.valid_points < self.cfg.min_points {
            return Some(TrackingLossReason::InsufficientPoints {
                count: obs.valid_points,
                required: self.cfg.min_points,
            });
        }
        if !obs.in_working_range {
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
            in_working_range: true,
            icp_rms_mm: Some(0.1),
            motion_delta_mm: Some(1.0),
        };
        let bad_markers = FrameTrackingObs {
            valid_points: 500,
            markers_seen: 1,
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
}
