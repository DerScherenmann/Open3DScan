//! Frame-to-model registration with coarse-to-fine ICP. Failed frames never corrupt the model.
use rustc_hash::FxHashMap as HashMap;

use crate::math::{dot, norm, normalize, sub};
use crate::multiscan::estimate_normals;
use crate::tracker::{
    SpatialPointGrid, icp_point_to_plane_oriented, is_correspondence_hessian_constrained,
};
use crate::{IcpConfig, Pose3};

const MODEL_VOXEL_MM: f64 = 1.5;
const MAX_MODEL_VOXELS: usize = 40_000;
const MAX_REF_POINTS: usize = 3_000;
const ICP_MIN_NORMAL_DOT: f64 = 0.70;

#[derive(Clone, Copy)]
struct ModelVoxel {
    pos: [f64; 3],
    normal: [f64; 3],
    weight: u32,
}

#[derive(Default)]
pub struct LiveRegistration {
    /// Accumulated voxelized world-space surface model so geometry tracking aligns
    /// frame-to-model instead of drifting frame-to-frame.
    model_voxels: HashMap<(i32, i32, i32), ModelVoxel>,
    reference: Vec<[f64; 3]>,
    normals: Vec<[f64; 3]>,
    pose: Option<Pose3>,
    /// Preserved across `clear_pose()` so geometry-only ICP can relocalize when pointed back
    /// at the scanned surface instead of getting permanently stuck with `pose == None`.
    last_pose: Option<Pose3>,
    /// Sparse keyframe poses (spaced >= 35 mm / 20°) for global point-cloud relocalization
    /// when returning to a different side of the object after losing tracking.
    keyframes: Vec<Pose3>,
    accepted_frames: usize,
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
    pub fn last_pose(&self) -> Option<Pose3> {
        self.pose.or(self.last_pose)
    }
    pub fn clear_pose(&mut self) {
        self.pose = None;
        // If tracking was lost before a second frame ever locked (e.g. startup seeded on a
        // noisy or planar frame), discard the initial reference so the next valid frame re-seeds.
        if self.accepted_frames <= 1 {
            self.model_voxels.clear();
            self.reference.clear();
            self.normals.clear();
            self.last_pose = None;
            self.keyframes.clear();
            self.accepted_frames = 0;
        }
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
        self.register_with_prior(points, marker_pose, None, require_markers, compute_normals)
    }

    /// Register `points` using an optional `marker_pose` (exact 6-DoF) or `imu_prior_pose`
    /// (IMU-predicted rotation seed for geometry-only ICP).
    pub fn register_with_prior(
        &mut self,
        points: &[[f64; 3]],
        marker_pose: Option<Pose3>,
        imu_prior_pose: Option<Pose3>,
        require_markers: bool,
        compute_normals: bool,
    ) -> Option<RegisteredFrame> {
        self.register_with_prior_and_normals(
            points,
            None,
            marker_pose,
            imu_prior_pose,
            require_markers,
            compute_normals,
        )
    }

    /// Register `points` using optional precomputed camera-frame surface normals (e.g. organized
    /// 2D NIR grid normals) instead of unordered 3D PCA normal estimation.
    pub fn register_with_prior_and_normals(
        &mut self,
        points: &[[f64; 3]],
        precomputed_normals: Option<&[[f64; 3]]>,
        marker_pose: Option<Pose3>,
        imu_prior_pose: Option<Pose3>,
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
            self.last_pose = Some(pose);
            self.accepted_frames += 1;
            return Some(RegisteredFrame {
                pose,
                normals: Vec::new(),
                rms_mm: 0.0,
            });
        }
        let step = points.len().div_ceil(900);
        let sample: Vec<_> = points.iter().step_by(step).copied().collect();
        let normals = if let Some(pn) = precomputed_normals
            && pn.len() == points.len()
        {
            pn.to_vec()
        } else {
            let mut nrms = estimate_normals(points, 9.0);
            for (p, n) in points.iter().zip(&mut nrms) {
                if dot(*p, *n) > 0.0 {
                    for v in n {
                        *v = -*v;
                    }
                }
            }
            nrms
        };
        let sample_normals: Vec<_> = normals.iter().step_by(step).copied().collect();
        let (pose, rms) = if let Some(pose) = marker_pose {
            (pose, 0.0)
        } else if self.reference.is_empty() {
            (Pose3::identity(), 0.0)
        } else {
            let relocalizing = self.pose.is_none();
            let old = imu_prior_pose.or(self.pose).or(self.last_pose)?;

            // Build a dense local reference subset around the predicted view centroid so
            // tracking density never degrades as the global voxel model grows.
            let (ref_pts, ref_nrms) = self.local_reference_for_pose(old, &sample);
            if ref_pts.len() < 12 || !constrains_pose(&ref_pts, &ref_nrms) {
                return None;
            }

            let coarse_corr_mm = if relocalizing { 35.0 } else { 20.0 };
            let fine_corr_mm = 8.0;
            let max_step_mm = if relocalizing { 60.0 } else { 25.0 };
            let min_inliers = (sample.len() * 45 / 100).max(16.min(sample.len()));
            let max_p2p_rms = 1.5;

            let fine_grid = SpatialPointGrid::build(&ref_pts, fine_corr_mm);
            let run_fine = |seed: Pose3| {
                icp_point_to_plane_oriented(
                    &sample,
                    Some(&sample_normals),
                    &ref_pts,
                    &ref_nrms,
                    &fine_grid,
                    seed,
                    IcpConfig {
                        max_iterations: 15,
                        max_correspondence_dist_mm: fine_corr_mm,
                        convergence_eps: 1e-5,
                    },
                    ICP_MIN_NORMAL_DOT,
                )
            };

            // Try tight local ICP first (avoids pulling sharp edges onto neighboring faces);
            // fall back to coarse-to-fine on large motion or wide relocalization.
            let direct = run_fine(old).filter(|f| {
                f.rms_error_mm.is_finite()
                    && f.rms_error_mm <= max_p2p_rms
                    && f.inliers >= min_inliers
                    && norm(sub(f.pose.t, old.t)) <= max_step_mm
            });
            let fit = if let Some(f) = direct {
                f
            } else {
                let coarse_grid = SpatialPointGrid::build(&ref_pts, coarse_corr_mm);
                let local_coarse = icp_point_to_plane_oriented(
                    &sample,
                    Some(&sample_normals),
                    &ref_pts,
                    &ref_nrms,
                    &coarse_grid,
                    old,
                    IcpConfig {
                        max_iterations: 8,
                        max_correspondence_dist_mm: coarse_corr_mm,
                        convergence_eps: 1e-4,
                    },
                    ICP_MIN_NORMAL_DOT,
                )
                .and_then(|c| run_fine(c.pose))
                .filter(|f| {
                    f.rms_error_mm.is_finite()
                        && f.rms_error_mm <= max_p2p_rms
                        && f.inliers >= min_inliers
                        && norm(sub(f.pose.t, old.t)) <= max_step_mm
                });
                if let Some(f) = local_coarse {
                    f
                } else if relocalizing && !self.keyframes.is_empty() {
                    // Global keyframe relocalization: test stored keyframe viewpoints so the
                    // scanner can recover even when pointed at a different side of the object.
                    let kf_coarse_grid = SpatialPointGrid::build(&self.reference, 35.0);
                    let kf_fine_grid = SpatialPointGrid::build(&self.reference, fine_corr_mm);
                    let mut best_kf = None;
                    for &kf_pose in &self.keyframes {
                        let cand = icp_point_to_plane_oriented(
                            &sample,
                            Some(&sample_normals),
                            &self.reference,
                            &self.normals,
                            &kf_coarse_grid,
                            kf_pose,
                            IcpConfig {
                                max_iterations: 8,
                                max_correspondence_dist_mm: 35.0,
                                convergence_eps: 1e-4,
                            },
                            ICP_MIN_NORMAL_DOT,
                        )
                        .and_then(|c| {
                            icp_point_to_plane_oriented(
                                &sample,
                                Some(&sample_normals),
                                &self.reference,
                                &self.normals,
                                &kf_fine_grid,
                                c.pose,
                                IcpConfig {
                                    max_iterations: 15,
                                    max_correspondence_dist_mm: fine_corr_mm,
                                    convergence_eps: 1e-5,
                                },
                                ICP_MIN_NORMAL_DOT,
                            )
                        })
                        .filter(|f| {
                            f.rms_error_mm.is_finite()
                                && f.rms_error_mm <= 1.4
                                && f.inliers >= min_inliers
                                && norm(sub(f.pose.t, kf_pose.t)) <= 60.0
                        });
                        if let Some(f) = cand {
                            let better = best_kf.is_none_or(|b: crate::IcpResult| {
                                f.inliers > b.inliers
                                    || (f.inliers == b.inliers && f.rms_error_mm < b.rms_error_mm)
                            });
                            if better {
                                best_kf = Some(f);
                            }
                        }
                    }
                    best_kf?
                } else {
                    return None;
                }
            };
            if !fit.rms_error_mm.is_finite()
                || fit.rms_error_mm > max_p2p_rms
                || fit.inliers < min_inliers
            {
                return None;
            }
            // Verify matched correspondences actually constrain all 6 DoF (not sliding on a flat
            // or specular-corrupted patch).
            let (ver_pts, ver_nrms, ver_grid) = if relocalizing {
                (
                    &self.reference,
                    &self.normals,
                    SpatialPointGrid::build(&self.reference, fine_corr_mm),
                )
            } else {
                (&ref_pts, &ref_nrms, fine_grid)
            };
            if !is_correspondence_hessian_constrained(
                &sample,
                Some(&sample_normals),
                ver_pts,
                ver_nrms,
                &ver_grid,
                fit.pose,
                fine_corr_mm,
                ICP_MIN_NORMAL_DOT,
            ) {
                return None;
            }
            // Point-to-plane RMS alone can conceal tangential mismatch.
            let max_res2 = fine_corr_mm * fine_corr_mm;
            let mut res_sum = 0.0f64;
            let mut res_count = 0usize;
            for (p, sn) in sample.iter().zip(&sample_normals) {
                let tp = fit.pose.transform_point(*p);
                if let Some((j, best_d2)) = ver_grid.nearest_within(ver_pts, tp, max_res2) {
                    let ns = normalize(fit.pose.transform_normal(*sn));
                    if dot(ns, ver_nrms[j]) >= ICP_MIN_NORMAL_DOT {
                        res_sum += best_d2;
                        res_count += 1;
                    }
                }
            }
            if res_count < min_inliers {
                return None;
            }
            let rms = (res_sum / res_count as f64).sqrt();
            if rms > 2.5 {
                return None;
            }
            (fit.pose, rms)
        };
        // Fuse accepted frame into the voxelized world-space reference model.
        let inv_vox = 1.0 / MODEL_VOXEL_MM;
        for (&p, &n) in sample.iter().zip(&sample_normals) {
            let pw = pose.transform_point(p);
            let nw = normalize(pose.transform_normal(n));
            if norm(nw) < 0.5 {
                continue;
            }
            let key = (
                (pw[0] * inv_vox).floor() as i32,
                (pw[1] * inv_vox).floor() as i32,
                (pw[2] * inv_vox).floor() as i32,
            );
            if let Some(entry) = self.model_voxels.get_mut(&key) {
                if dot(entry.normal, nw) > 0.7 {
                    let w = entry.weight.min(31) as f64;
                    let inv = 1.0 / (w + 1.0);
                    for a in 0..3 {
                        entry.pos[a] = (entry.pos[a] * w + pw[a]) * inv;
                        entry.normal[a] = entry.normal[a] * w + nw[a];
                    }
                    let nn = normalize(entry.normal);
                    if norm(nn) >= 0.5 {
                        entry.normal = nn;
                    }
                    entry.weight = entry.weight.saturating_add(1).min(32);
                }
            } else if self.model_voxels.len() < MAX_MODEL_VOXELS {
                self.model_voxels.insert(
                    key,
                    ModelVoxel {
                        pos: pw,
                        normal: nw,
                        weight: 1,
                    },
                );
            }
        }
        // Rebuild compact reference buffers from the accumulated model (capped at MAX_REF_POINTS).
        let ref_step = self.model_voxels.len().div_ceil(MAX_REF_POINTS).max(1);
        self.reference.clear();
        self.normals.clear();
        for (idx, vox) in self.model_voxels.values().enumerate() {
            if idx % ref_step == 0 {
                self.reference.push(vox.pos);
                self.normals.push(vox.normal);
            }
        }
        self.pose = Some(pose);
        self.last_pose = Some(pose);
        self.accepted_frames += 1;
        if self.keyframes.len() < 24 {
            let far_from_all = self.keyframes.iter().all(|kf| {
                let dt = norm(sub(pose.t, kf.t));
                let tr = (0..3)
                    .map(|r| {
                        pose.r[r][0] * kf.r[r][0]
                            + pose.r[r][1] * kf.r[r][1]
                            + pose.r[r][2] * kf.r[r][2]
                    })
                    .sum::<f64>();
                let cos_ang = ((tr - 1.0) * 0.5).clamp(-1.0, 1.0);
                dt >= 35.0 || cos_ang <= 20.0_f64.to_radians().cos()
            });
            if far_from_all {
                self.keyframes.push(pose);
            }
        }
        Some(RegisteredFrame {
            pose,
            normals,
            rms_mm: rms,
        })
    }

    /// Select up to `MAX_REF_POINTS` world-space reference voxels near the predicted frame
    /// centroid so ICP aligns against a dense local surface rather than a sparse global stride.
    fn local_reference_for_pose(
        &self,
        pose: Pose3,
        sample: &[[f64; 3]],
    ) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
        if self.model_voxels.len() <= MAX_REF_POINTS {
            return (self.reference.clone(), self.normals.clone());
        }
        let mut centroid = [0.0f64; 3];
        for p in sample {
            let pw = pose.transform_point(*p);
            for a in 0..3 {
                centroid[a] += pw[a];
            }
        }
        let inv_n = 1.0 / sample.len().max(1) as f64;
        for c in &mut centroid {
            *c *= inv_n;
        }
        let max_r2 = 300.0 * 300.0;
        let local: Vec<&ModelVoxel> = self
            .model_voxels
            .values()
            .filter(|v| {
                let d = sub(v.pos, centroid);
                dot(d, d) <= max_r2
            })
            .collect();
        if local.len() < 100 {
            return (self.reference.clone(), self.normals.clone());
        }
        let step = local.len().div_ceil(MAX_REF_POINTS).max(1);
        let mut pts = Vec::with_capacity(local.len().min(MAX_REF_POINTS));
        let mut nrms = Vec::with_capacity(local.len().min(MAX_REF_POINTS));
        for (i, v) in local.into_iter().enumerate() {
            if i % step == 0 {
                pts.push(v.pos);
                nrms.push(v.normal);
            }
        }
        (pts, nrms)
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
    #[test]
    fn recovers_geometry_tracking_after_clear_pose() {
        let pts = corner();
        let mut r = LiveRegistration::default();
        r.register(&pts, None, false).unwrap();
        let moved1: Vec<_> = pts.iter().map(|p| [p[0] - 0.5, p[1], p[2]]).collect();
        r.register(&moved1, None, false).unwrap();
        r.clear_pose();
        assert!(r.pose().is_none());
        let moved2: Vec<_> = pts
            .iter()
            .map(|p| [p[0] - 1.2, p[1] + 0.4, p[2] - 0.3])
            .collect();
        let recovered = r
            .register(&moved2, None, false)
            .expect("geometry tracking should recover against preserved reference");
        assert!(
            (recovered.pose.t[0] - 1.2).abs() < 0.5,
            "{:?}",
            recovered.pose.t
        );
        assert!(r.pose().is_some());
    }
    #[test]
    fn reseeds_if_lost_after_single_unconstrained_frame() {
        let plane: Vec<_> = (0..20)
            .flat_map(|x| (0..20).map(move |y| [x as f64, y as f64, 250.]))
            .collect();
        let mut r = LiveRegistration::default();
        assert!(r.register(&plane, None, false).is_some());
        assert!(r.register(&plane, None, false).is_none());
        r.clear_pose();
        let c = corner();
        assert!(r.register(&c, None, false).is_some());
        assert!(r.register(&c, None, false).is_some());
    }
    #[test]
    fn relocalizes_globally_to_earlier_keyframe_after_large_jump() {
        let pts = corner();
        let mut r = LiveRegistration::default();
        r.register(&pts, None, false).unwrap();
        let moved1: Vec<_> = pts.iter().map(|p| [p[0] - 0.5, p[1], p[2]]).collect();
        r.register(&moved1, None, false).unwrap();
        // Simulate tracking lost far away from the first keyframe (> 120 mm away from last_pose)
        r.last_pose = Some(Pose3 {
            r: Pose3::identity().r,
            t: [150.0, 150.0, 0.0],
        });
        r.clear_pose();
        let recovered = r
            .register(&pts, None, false)
            .expect("should globally relocalize via stored keyframe");
        assert!(norm(recovered.pose.t) < 1.0, "{:?}", recovered.pose.t);
    }
}
