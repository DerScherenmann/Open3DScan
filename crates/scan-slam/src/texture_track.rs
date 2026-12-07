//! Clean-room 2D+3D visual texture keypoint tracker for `TrackingMode::Texture`.
//!
//! Extracts well-spaced gradient corners at reconstructed 3D surface points, matches normalized
//! 7×7 ZNCC patch descriptors against the previous keyframe, and solves a 6-DoF rigid pose via
//! 3-point RANSAC + Kabsch alignment. Allows tracking smooth or planar textured surfaces where
//! pure point-to-plane geometry ICP is rank-deficient.

use scan_cal::CameraIntrinsics;

use crate::Pose3;
use crate::math::{dot, norm, sub};
use crate::tracker::align_correspondences;

#[derive(Clone)]
struct TextureFeature {
    pos_mm: [f64; 3],
    patch: [f32; 49],
}

#[derive(Default)]
pub struct TextureKeypointTracker {
    ref_features: Vec<TextureFeature>,
    last_pose: Option<Pose3>,
    /// Cached features from the most recent `estimate_pose` call so `update_reference` on the
    /// same frame avoids re-extracting corners and 7×7 patches.
    cached_frame: Option<(usize, usize, Vec<TextureFeature>)>,
}

impl TextureKeypointTracker {
    pub fn reset(&mut self) {
        self.ref_features.clear();
        self.last_pose = None;
        self.cached_frame = None;
    }

    /// Estimate a 6-DoF camera-to-world pose from 3D texture keypoints in `gray8`, or seed the
    /// reference features on the first valid textured frame.
    pub fn estimate_pose(
        &mut self,
        gray8: &[u8],
        width: u32,
        height: u32,
        points_mm: &[[f64; 3]],
        intr: &CameraIntrinsics,
    ) -> Option<Pose3> {
        let cur = extract_3d_texture_features(gray8, width, height, points_mm, intr);
        let key = (gray8.as_ptr() as usize, points_mm.as_ptr() as usize);
        if cur.len() < 6 {
            self.cached_frame = None;
            return None;
        }
        let pose = if self.ref_features.is_empty() {
            None
        } else {
            let matches = match_features(&cur, &self.ref_features);
            if matches.len() < 6 {
                None
            } else {
                ransac_rigid_pose(&matches, 3.0, 6)
            }
        };
        self.cached_frame = Some((key.0, key.1, cur));
        pose
    }

    /// Commit an accepted frame's world-space texture features as the reference when the scanner
    /// has moved or no reference exists yet.
    pub fn update_reference(
        &mut self,
        gray8: &[u8],
        width: u32,
        height: u32,
        points_mm: &[[f64; 3]],
        intr: &CameraIntrinsics,
        pose: Pose3,
    ) {
        if let Some(prev) = self.last_pose
            && !self.ref_features.is_empty()
            && norm(sub(pose.t, prev.t)) < 8.0
        {
            self.cached_frame = None;
            return;
        }
        let key = (gray8.as_ptr() as usize, points_mm.as_ptr() as usize);
        let cur = match self.cached_frame.take() {
            Some((k0, k1, feats)) if k0 == key.0 && k1 == key.1 => feats,
            _ => extract_3d_texture_features(gray8, width, height, points_mm, intr),
        };
        if cur.len() >= 6 {
            self.ref_features = cur
                .into_iter()
                .map(|f| TextureFeature {
                    pos_mm: pose.transform_point(f.pos_mm),
                    patch: f.patch,
                })
                .collect();
            self.last_pose = Some(pose);
        }
    }
}

fn extract_3d_texture_features(
    gray8: &[u8],
    width: u32,
    height: u32,
    points_mm: &[[f64; 3]],
    intr: &CameraIntrinsics,
) -> Vec<TextureFeature> {
    let w = width as usize;
    let h = height as usize;
    if w < 16 || h < 16 || gray8.len() < w * h || points_mm.is_empty() {
        return Vec::new();
    }
    let step = points_mm.len().div_ceil(1600).max(1);
    let mut scored: Vec<(f32, usize, usize, [f64; 3])> = Vec::with_capacity(512);

    for &p in points_mm.iter().step_by(step) {
        if p[2] <= 20.0 || !p[2].is_finite() {
            continue;
        }
        let u = (p[0] * intr.fx / p[2] + intr.cx).round() as isize;
        let v = (p[1] * intr.fy / p[2] + intr.cy).round() as isize;
        if u < 5 || v < 5 || u >= (w as isize - 5) || v >= (h as isize - 5) {
            continue;
        }
        let (ux, vy) = (u as usize, v as usize);
        // Snap to the strongest 3×3 local-maximum corner within ±4 px so keypoints stay
        // anchored to true visual corners rather than the edge of the depth-grid window.
        let mut best_score = 0.0f32;
        let mut best_x = ux;
        let mut best_y = vy;
        for dy in -4isize..=4 {
            let cy = (vy as isize + dy) as usize;
            if cy < 5 || cy + 5 >= h {
                continue;
            }
            for dx in -4isize..=4 {
                let cx = (ux as isize + dx) as usize;
                if cx < 5 || cx + 5 >= w {
                    continue;
                }
                let s = corner_score(gray8, w, cx, cy);
                if s > best_score && s >= 120.0 {
                    let is_peak = (-1isize..=1).all(|ny| {
                        (-1isize..=1).all(|nx| {
                            (nx == 0 && ny == 0)
                                || corner_score(
                                    gray8,
                                    w,
                                    (cx as isize + nx) as usize,
                                    (cy as isize + ny) as usize,
                                ) <= s
                        })
                    });
                    if is_peak {
                        best_score = s;
                        best_x = cx;
                        best_y = cy;
                    }
                }
            }
        }
        if best_score >= 120.0 {
            let snapped = [
                (best_x as f64 - intr.cx) * p[2] / intr.fx,
                (best_y as f64 - intr.cy) * p[2] / intr.fy,
                p[2],
            ];
            scored.push((best_score, best_x, best_y, snapped));
        }
    }

    scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut selected: Vec<(usize, usize, TextureFeature)> = Vec::with_capacity(80);
    for (_, ux, vy, pos_mm) in scored {
        if selected.len() >= 80 {
            break;
        }
        if selected
            .iter()
            .any(|&(sx, sy, _)| ux.abs_diff(sx) < 12 && vy.abs_diff(sy) < 12)
        {
            continue;
        }
        if let Some(patch) = normalized_patch_7x7(gray8, w, ux, vy) {
            selected.push((ux, vy, TextureFeature { pos_mm, patch }));
        }
    }
    selected.into_iter().map(|(_, _, f)| f).collect()
}

fn corner_score(gray: &[u8], w: usize, x: usize, y: usize) -> f32 {
    let mut ixx = 0.0f32;
    let mut iyy = 0.0f32;
    let mut ixy = 0.0f32;
    for dy in -1isize..=1 {
        let row = (y as isize + dy) as usize * w;
        let row_up = (y as isize + dy - 1) as usize * w;
        let row_dn = (y as isize + dy + 1) as usize * w;
        for dx in -1isize..=1 {
            let cx = (x as isize + dx) as usize;
            let gx = f32::from(gray[row + cx + 1]) - f32::from(gray[row + cx - 1]);
            let gy = f32::from(gray[row_dn + cx]) - f32::from(gray[row_up + cx]);
            ixx += gx * gx;
            iyy += gy * gy;
            ixy += gx * gy;
        }
    }
    // Smaller eigenvalue of 2×2 structure tensor (Shi-Tomasi corner response).
    let tr = ixx + iyy;
    let disc = ((ixx - iyy) * (ixx - iyy) + 4.0 * ixy * ixy).sqrt();
    0.5 * (tr - disc)
}

fn normalized_patch_7x7(gray: &[u8], w: usize, x: usize, y: usize) -> Option<[f32; 49]> {
    let mut patch = [0.0f32; 49];
    let mut sum = 0.0f32;
    let mut k = 0usize;
    for dy in -3isize..=3 {
        let row = (y as isize + dy) as usize * w;
        for dx in -3isize..=3 {
            let v = f32::from(gray[row + (x as isize + dx) as usize]);
            patch[k] = v;
            sum += v;
            k += 1;
        }
    }
    let mean = sum / 49.0;
    let mut norm2 = 0.0f32;
    for v in &mut patch {
        *v -= mean;
        norm2 += *v * *v;
    }
    if norm2 < 400.0 {
        return None;
    }
    let inv = 1.0 / norm2.sqrt();
    for v in &mut patch {
        *v *= inv;
    }
    Some(patch)
}

fn patch_zncc(a: &[f32; 49], b: &[f32; 49]) -> f32 {
    let mut s = 0.0f32;
    for i in 0..49 {
        s += a[i] * b[i];
    }
    s
}

fn match_features(cur: &[TextureFeature], rfs: &[TextureFeature]) -> Vec<([f64; 3], [f64; 3])> {
    let mut out = Vec::new();
    for c in cur {
        let mut best_j = 0usize;
        let mut best = -1.0f32;
        let mut second = -1.0f32;
        for (j, r) in rfs.iter().enumerate() {
            let s = patch_zncc(&c.patch, &r.patch);
            if s > best {
                second = best;
                best = s;
                best_j = j;
            } else if s > second {
                second = s;
            }
        }
        // Lowe ratio test on ZNCC distance `d = 1 - zncc` (works cleanly at high ZNCC values
        // where a flat additive margin rejects genuine 0.995 vs 0.965 matches).
        if best >= 0.80 && (1.0 - best) <= 0.65 * (1.0 - second) {
            out.push((c.pos_mm, rfs[best_j].pos_mm));
        }
    }
    out
}

fn ransac_rigid_pose(
    pairs: &[([f64; 3], [f64; 3])],
    inlier_tol_mm: f64,
    min_inliers: usize,
) -> Option<Pose3> {
    let n = pairs.len();
    if n < min_inliers.max(3) {
        return None;
    }
    let tol2 = inlier_tol_mm * inlier_tol_mm;
    let mut best_inliers: Vec<usize> = Vec::new();
    // Deterministic strided triplet sampling (zero RNG dependency, fast < 0.2 ms).
    let max_i = n.min(24);
    for i in 0..max_i {
        let j = (i + (n / 3).max(1)) % n;
        let k = (i + ((2 * n) / 3).max(2)) % n;
        if i == j || j == k || i == k {
            continue;
        }
        let src = [pairs[i].0, pairs[j].0, pairs[k].0];
        let dst = [pairs[i].1, pairs[j].1, pairs[k].1];
        let Some(cand) = align_correspondences(&src, &dst) else {
            continue;
        };
        let inliers: Vec<usize> = pairs
            .iter()
            .enumerate()
            .filter_map(|(idx, &(p, q))| {
                let d = sub(cand.transform_point(p), q);
                (dot(d, d) <= tol2).then_some(idx)
            })
            .collect();
        if inliers.len() > best_inliers.len() {
            best_inliers = inliers;
        }
    }
    if best_inliers.len() < min_inliers {
        return None;
    }
    let src: Vec<[f64; 3]> = best_inliers.iter().map(|&idx| pairs[idx].0).collect();
    let dst: Vec<[f64; 3]> = best_inliers.iter().map(|&idx| pairs[idx].1).collect();
    align_correspondences(&src, &dst)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracks_translation_on_flat_textured_plane() {
        let (w, h) = (320u32, 200u32);
        let intr = CameraIntrinsics {
            width: w,
            height: h,
            fx: 500.0,
            fy: 500.0,
            cx: 160.0,
            cy: 100.0,
        };
        // Smooth, non-repeating multi-frequency texture on a flat plane Z = 250 mm
        // (unique single-pixel corner peaks, matching real printed/natural surfaces).
        let sample_tex = |x_mm: f64, y_mm: f64| -> u8 {
            let v = 0.35 * (0.29 * x_mm + 0.17 * y_mm).sin() * (0.23 * y_mm - 0.13 * x_mm).cos()
                + 0.35 * (0.53 * x_mm - 0.41 * y_mm).cos() * (0.47 * y_mm + 0.37 * x_mm).sin()
                + 0.30 * (0.19 * x_mm * 0.19 * y_mm * 0.15 + 0.61 * x_mm + 0.59 * y_mm).sin();
            ((v * 110.0 + 128.0).clamp(10.0, 245.0)) as u8
        };
        let render = |tx_mm: f64, ty_mm: f64| -> (Vec<u8>, Vec<[f64; 3]>) {
            let mut img = vec![0u8; (w * h) as usize];
            let mut pts = Vec::new();
            for v in 0..h {
                for u in 0..w {
                    let x_cam = (f64::from(u) - intr.cx) * 250.0 / intr.fx;
                    let y_cam = (f64::from(v) - intr.cy) * 250.0 / intr.fy;
                    img[(v * w + u) as usize] = sample_tex(x_cam + tx_mm, y_cam + ty_mm);
                    if u % 6 == 0 && v % 6 == 0 {
                        pts.push([x_cam, y_cam, 250.0]);
                    }
                }
            }
            (img, pts)
        };

        let (img0, pts0) = render(0.0, 0.0);
        let mut tracker = TextureKeypointTracker::default();
        tracker.update_reference(&img0, w, h, &pts0, &intr, Pose3::identity());

        let (img1, pts1) = render(5.0, -3.0);
        let cur = extract_3d_texture_features(&img1, w, h, &pts1, &intr);
        let m = match_features(&cur, &tracker.ref_features);
        let pose = tracker
            .estimate_pose(&img1, w, h, &pts1, &intr)
            .unwrap_or_else(|| {
                panic!(
                    "texture tracker failed: ref={} cur={} matches={}",
                    tracker.ref_features.len(),
                    cur.len(),
                    m.len()
                )
            });
        assert!((pose.t[0] - 5.0).abs() < 0.8, "tx={:?}", pose.t);
        assert!((pose.t[1] + 3.0).abs() < 0.8, "ty={:?}", pose.t);
    }
}
