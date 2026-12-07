//! Frame-to-frame registration. Failed frames never replace the last accepted reference.
use crate::math::{dot, norm, sub};
use crate::multiscan::estimate_normals;
use crate::tracker::icp_point_to_plane;
use crate::{IcpConfig, Pose3};

#[derive(Default)]
pub struct LiveRegistration {
    reference: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    pose: Option<Pose3>,
}

pub struct RegisteredFrame {
    pub pose: Pose3,
    pub normals: Vec<[f64; 3]>,
    pub rms_mm: f64,
}
impl LiveRegistration {
    pub fn pose(&self) -> Option<Pose3> {
        self.pose
    }
    pub fn clear_pose(&mut self) {
        self.pose = None;
    }
    pub fn register(
        &mut self,
        points: &[[f64; 3]],
        marker_pose: Option<Pose3>,
        require_markers: bool,
    ) -> Option<RegisteredFrame> {
        self.register_with_normals(points, marker_pose, require_markers, true)
    }

    pub fn register_with_normals(
        &mut self,
        points: &[[f64; 3]],
        marker_pose: Option<Pose3>,
        require_markers: bool,
        compute_normals: bool,
    ) -> Option<RegisteredFrame> {
        if points.len() < 12 || points.iter().flatten().any(|v| !v.is_finite()) {
            return None;
        }
        if require_markers && marker_pose.is_none() {
            return None;
        }
        if let Some(pose) = marker_pose
            && !compute_normals
        {
            self.reference.clear();
            self.normals.clear();
            self.pose = Some(pose);
            return Some(RegisteredFrame {
                pose,
                normals: Vec::new(),
                rms_mm: 0.0,
            });
        }
        let step = points.len().div_ceil(1200);
        let sample: Vec<_> = points.iter().step_by(step).copied().collect();
        let mut normals = estimate_normals(points, 8.0);
        for (p, n) in points.iter().zip(&mut normals) {
            if dot(*p, *n) > 0.0 {
                for v in n {
                    *v = -*v;
                }
            }
        }
        let (pose, rms) = if let Some(pose) = marker_pose {
            (pose, 0.0)
        } else if self.reference.is_empty() {
            (Pose3::identity(), 0.0)
        } else {
            // A plane cannot constrain translation along its surface. Do not report a
            // confident six-axis pose from a rank-deficient normal field.
            if !constrains_pose(&self.reference, &self.normals) {
                return None;
            }
            let old = self.pose?;
            let fit = icp_point_to_plane(
                &sample,
                &self.reference,
                &self.normals,
                old,
                IcpConfig {
                    max_iterations: 15,
                    max_correspondence_dist_mm: 12.0,
                    convergence_eps: 1e-5,
                },
            )?;
            if !fit.rms_error_mm.is_finite()
                || fit.rms_error_mm > 1.5
                || fit.inliers * 10 < sample.len() * 7
                || norm(sub(fit.pose.t, old.t)) > 25.0
            {
                return None;
            }
            // Point-to-plane RMS alone can conceal tangential mismatch.
            let residuals: Vec<_> = sample
                .iter()
                .map(|p| {
                    let p = fit.pose.transform_point(*p);
                    self.reference
                        .iter()
                        .map(|q| {
                            let d = sub(p, *q);
                            dot(d, d)
                        })
                        .fold(f64::INFINITY, f64::min)
                })
                .filter(|d| *d <= 144.0)
                .collect();
            if residuals.len() * 10 < sample.len() * 7 {
                return None;
            }
            let rms = (residuals.iter().sum::<f64>() / residuals.len() as f64).sqrt();
            if rms > 3.0 {
                return None;
            }
            (fit.pose, rms)
        };
        self.reference = sample.iter().map(|p| pose.transform_point(*p)).collect();
        self.normals = normals
            .iter()
            .step_by(step)
            .map(|n| pose.transform_normal(*n))
            .collect();
        self.pose = Some(pose);
        Some(RegisteredFrame {
            pose,
            normals,
            rms_mm: rms,
        })
    }
}
fn constrains_pose(points: &[[f64; 3]], normals: &[[f64; 3]]) -> bool {
    let mut center = [0.; 3];
    for p in points {
        for i in 0..3 {
            center[i] += p[i] / points.len() as f64;
        }
    }
    let radius = (points
        .iter()
        .map(|p| {
            let d = sub(*p, center);
            dot(d, d)
        })
        .sum::<f64>()
        / points.len() as f64)
        .sqrt()
        .max(1.0);
    let mut information = [[0.; 6]; 6];
    for (p, n) in points.iter().zip(normals) {
        let d = sub(*p, center);
        let c = crate::math::cross([d[0] / radius, d[1] / radius, d[2] / radius], *n);
        let j = [c[0], c[1], c[2], n[0], n[1], n[2]];
        for a in 0..6 {
            for b in 0..6 {
                information[a][b] += j[a] * j[b] / points.len() as f64;
            }
        }
    }
    // Pivoted elimination before regularization: damping must not hide an unobservable axis.
    for col in 0..6 {
        let pivot = (col..6)
            .max_by(|&a, &b| {
                information[a][col]
                    .abs()
                    .total_cmp(&information[b][col].abs())
            })
            .unwrap();
        information.swap(col, pivot);
        if !information[col][col].is_finite() || information[col][col].abs() < 1e-5 {
            return false;
        }
        for row in col + 1..6 {
            let ratio = information[row][col] / information[col][col];
            for j in col..6 {
                information[row][j] -= ratio * information[col][j];
            }
        }
    }
    true
}
#[cfg(test)]
mod tests {
    use super::*;
    fn corner() -> Vec<[f64; 3]> {
        let mut p = Vec::new();
        for i in 0..12 {
            for j in 0..12 {
                let (a, b) = (i as f64 * 2., j as f64 * 2.);
                p.extend([[a, b, 250.], [0., a, 250. + b], [a, 0., 250. + b]]);
            }
        }
        p
    }
    #[test]
    fn tracks_translation_and_preserves_reference_on_loss() {
        let pts = corner();
        let mut r = LiveRegistration::default();
        r.register(&pts, None, false).unwrap();
        let moved: Vec<_> = pts
            .iter()
            .map(|p| [p[0] - 0.7, p[1] + 0.5, p[2] - 0.8])
            .collect();
        let f = r.register(&moved, None, false).unwrap();
        assert!((f.pose.t[0] - 0.7).abs() < 0.3, "{:?}", f.pose.t);
        assert!((f.pose.t[1] + 0.5).abs() < 0.3);
        assert!((f.pose.t[2] - 0.8).abs() < 0.3);
        let saved = r.pose.unwrap();
        assert!(r.register(&[[0.; 3]; 3], None, false).is_none());
        assert_eq!(r.pose.unwrap().t, saved.t);
        assert!(r.register(&pts, None, true).is_none());
    }
    #[test]
    fn refuses_planar_translation_without_markers() {
        let pts: Vec<_> = (0..20)
            .flat_map(|x| (0..20).map(move |y| [x as f64, y as f64, 250.]))
            .collect();
        let mut r = LiveRegistration::default();
        assert!(r.register(&pts, None, false).is_some());
        assert!(r.register(&pts, None, false).is_none());
        assert!(r.register(&pts, Some(Pose3::identity()), true).is_some());
    }
}
