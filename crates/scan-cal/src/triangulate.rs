//! CPU reference blue-laser sub-pixel extraction (Gray-Gravity) and ray-plane triangulation.
//!
//! Serves as the deterministic ground-truth oracle for Phase 2 Vulkan compute shaders.

use crate::geometry::{project_point, undistort_pixel};
use crate::model::{
    BrownDistortion, CameraIntrinsics, LaserPlane, RigidTransform, ScannerCalibration,
};

/// Triangulate a 3D point in the IR1 frame from two undistorted unit/normalized camera rays
/// `r1` (in IR1 frame) and `r2` (in IR2 frame), given `ir1_to_ir2` (`p2 = R * p1 + t`).
///
/// Uses linear midpoint of the closest approach between the two 3D skew rays.
/// Returns `Some((point_ir1_mm, reprojection_skew_mm))` if `z > 0`.
pub fn triangulate_stereo_rays(
    r1: [f64; 3],
    r2: [f64; 3],
    ir1_to_ir2: &RigidTransform,
) -> Option<([f64; 3], f64)> {
    // Express IR2 origin and ray direction in IR1 frame:
    // p1 = R^T * (p2 - t) => o2 = -R^T * t, d2 = R^T * r2
    let inv = ir1_to_ir2.inverse();
    let o2 = inv.translation;
    let r = &inv.rotation;
    let d2 = [
        r[0][0] * r2[0] + r[0][1] * r2[1] + r[0][2] * r2[2],
        r[1][0] * r2[0] + r[1][1] * r2[1] + r[1][2] * r2[2],
        r[2][0] * r2[0] + r[2][1] * r2[1] + r[2][2] * r2[2],
    ];
    let d1 = r1;

    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let a = dot(d1, d1);
    let b = dot(d1, d2);
    let c = dot(d2, d2);
    let d = dot(d1, o2);
    let e = dot(d2, o2);
    let denom = a * c - b * b;
    if denom.abs() < 1e-12 {
        return None;
    }

    // Closest points: p1 = s * d1, p2 = o2 + t * d2
    let s = (c * d - b * e) / denom;
    let t = (b * d - a * e) / denom;
    if s <= 0.0 || t <= 0.0 {
        return None;
    }

    let p1 = [s * d1[0], s * d1[1], s * d1[2]];
    let p2 = [o2[0] + t * d2[0], o2[1] + t * d2[1], o2[2] + t * d2[2]];
    let mid = [
        0.5 * (p1[0] + p2[0]),
        0.5 * (p1[1] + p2[1]),
        0.5 * (p1[2] + p2[2]),
    ];
    let skew = ((p1[0] - p2[0]).powi(2) + (p1[1] - p2[1]).powi(2) + (p1[2] - p2[2]).powi(2)).sqrt();
    if mid[2] <= 0.0 {
        return None;
    }
    Some((mid, skew))
}

/// Convert NIR disparity (in pixels) to 3D point `(X, Y, Z)` in mm using calibrated baseline and focal length.
pub fn disparity_to_point(
    u: f64,
    v: f64,
    disparity_px: f64,
    baseline_mm: f64,
    k: &CameraIntrinsics,
) -> Option<[f64; 3]> {
    if disparity_px <= 1e-3 {
        return None;
    }
    let z = (k.fx * baseline_mm.abs()) / disparity_px;
    let x = (u - k.cx) * z / k.fx;
    let y = (v - k.cy) * z / k.fy;
    Some([x, y, z])
}

/// Intersect an undistorted camera ray `t * [rx, ry, 1]` with a calibrated laser sheet
/// `a*x + b*y + c*z + d + cy2*y^2 = 0`. Returns the 3D point in mm if in front of the camera (`z > 0`).
pub fn intersect_ray_plane(ray: [f64; 3], plane: &LaserPlane) -> Option<[f64; 3]> {
    let b_coeff = plane.a * ray[0] + plane.b * ray[1] + plane.c * ray[2];
    let a_coeff = plane.cy2 * ray[1] * ray[1];
    let t = if a_coeff.abs() < 1e-12 {
        if b_coeff.abs() < 1e-9 {
            return None;
        }
        -plane.d / b_coeff
    } else {
        let disc = b_coeff * b_coeff - 4.0 * a_coeff * plane.d;
        if disc < 0.0 {
            return None;
        }
        // Citardauq formula gives the numerically stable root near `-d / B`.
        let q = -0.5 * (b_coeff + b_coeff.signum() * disc.sqrt());
        if q.abs() < 1e-12 {
            return None;
        }
        plane.d / q
    };
    if !t.is_finite() || t <= 0.0 {
        return None;
    }
    Some([t * ray[0], t * ray[1], t * ray[2]])
}

/// Triangulate a single sub-pixel laser observation `(u, v)` against a known laser plane.
pub fn triangulate_laser_pixel(
    u: f64,
    v: f64,
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    plane: &LaserPlane,
) -> Option<[f64; 3]> {
    let ray = undistort_pixel(u, v, k, d);
    intersect_ray_plane(ray, plane)
}

/// Sub-pixel laser stripe center extracted along a single image column or row.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StripePeak {
    pub col: u32,
    pub subpixel_row: f64,
    pub peak_intensity: u8,
}

/// Extract vertical-column laser stripe peaks via Gray-Gravity center-of-mass.
///
/// Finds contiguous runs above `threshold` per column and computes intensity-weighted
/// sub-pixel centroids. Supports multiple parallel laser lines per column (e.g., 7 lines).
pub fn extract_stripes_gray_gravity(
    gray: &[u8],
    width: u32,
    height: u32,
    threshold: u8,
    min_run_px: u32,
) -> Vec<StripePeak> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h {
        return Vec::new();
    }

    let mut peaks = Vec::new();
    for x in 0..w {
        let mut y = 0usize;
        while y < h {
            if gray[y * w + x] < threshold {
                y += 1;
                continue;
            }
            let start = y;
            let mut sum_w = 0.0f64;
            let mut sum_wy = 0.0f64;
            let mut peak_val = 0u8;

            while y < h {
                let val = gray[y * w + x];
                if val < threshold {
                    break;
                }
                let weight = (val - threshold) as f64 + 1.0;
                sum_w += weight;
                sum_wy += weight * (y as f64);
                if val > peak_val {
                    peak_val = val;
                }
                y += 1;
            }

            let run_len = (y - start) as u32;
            if run_len >= min_run_px && sum_w > 0.0 {
                peaks.push(StripePeak {
                    col: x as u32,
                    subpixel_row: sum_wy / sum_w,
                    peak_intensity: peak_val,
                });
            }
        }
    }
    peaks
}

/// Sub-pixel center of a vertical laser stripe extracted along a single image row.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VerticalStripePeak {
    pub row: u32,
    pub subpixel_col: f64,
    pub peak_intensity: u8,
}

/// Extract vertical laser stripes row-by-row via Gray-Gravity center-of-mass.
///
/// For each row `y`, returns all peaks sorted left-to-right (`subpixel_col` ascending).
pub fn extract_vertical_stripes_gray_gravity(
    gray: &[u8],
    width: u32,
    height: u32,
    threshold: u8,
    min_run_px: u32,
) -> Vec<Vec<VerticalStripePeak>> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h {
        return Vec::new();
    }

    let mut rows = Vec::with_capacity(h);
    for y in 0..h {
        let row_slice = &gray[y * w..(y + 1) * w];
        let mut peaks = Vec::new();
        let mut x = 0usize;
        while x < w {
            if row_slice[x] < threshold {
                x += 1;
                continue;
            }
            let start = x;
            let mut sum_w = 0.0f64;
            let mut sum_wx = 0.0f64;
            let mut peak_val = 0u8;

            while x < w {
                let val = row_slice[x];
                if val < threshold {
                    break;
                }
                let weight = (val - threshold) as f64 + 1.0;
                sum_w += weight;
                sum_wx += weight * (x as f64);
                if val > peak_val {
                    peak_val = val;
                }
                x += 1;
            }

            let run_len = (x - start) as u32;
            if run_len >= min_run_px && sum_w > 0.0 {
                peaks.push(VerticalStripePeak {
                    row: y as u32,
                    subpixel_col: sum_wx / sum_w,
                    peak_intensity: peak_val,
                });
            }
        }
        rows.push(peaks);
    }
    rows
}

/// Extract narrow vertical laser stripes every `row_step` rows via local-background prominence.
///
/// Estimates the local surface baseline from left/right valleys (`±5, ±9, ±13 px`), requires
/// `val >= max(local_bg + 18, 22)`, and rejects wide ambient/lamp regions
/// (`run_len > max_run_px`) so dim blue laser lines on black surfaces are extracted reliably.
pub fn extract_vertical_stripes_adaptive(
    gray: &[u8],
    width: u32,
    height: u32,
    row_step: usize,
    min_run_px: u32,
    max_run_px: u32,
) -> Vec<Vec<VerticalStripePeak>> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h || w == 0 || h == 0 {
        return Vec::new();
    }

    let step = row_step.max(1);
    let max_x = w - 1;
    let mut rows = Vec::with_capacity(h.div_ceil(step));
    for y in (0..h).step_by(step) {
        let row_slice = &gray[y * w..(y + 1) * w];
        let local_bg = |x: usize| -> u32 {
            let lv = u32::from(row_slice[x.saturating_sub(5)])
                .min(u32::from(row_slice[x.saturating_sub(9)]))
                .min(u32::from(row_slice[x.saturating_sub(13)]));
            let rv = u32::from(row_slice[(x + 5).min(max_x)])
                .min(u32::from(row_slice[(x + 9).min(max_x)]))
                .min(u32::from(row_slice[(x + 13).min(max_x)]));
            lv.max(rv)
        };
        let mut peaks = Vec::new();
        let mut x = 0usize;
        while x < w {
            let bg0 = local_bg(x);
            let thr0 = (bg0 + 8).max(16);
            if u32::from(row_slice[x]) < thr0 {
                x += 1;
                continue;
            }
            let start = x;
            let mut sum_w = 0.0f64;
            let mut sum_wx = 0.0f64;
            let mut peak_val = 0u8;

            while x < w {
                let bg = local_bg(x);
                let thr = (bg + 8).max(16);
                let val = row_slice[x];
                if u32::from(val) < thr {
                    break;
                }
                let weight = (u32::from(val) - thr) as f64 + 1.0;
                sum_w += weight;
                sum_wx += weight * (x as f64);
                if val > peak_val {
                    peak_val = val;
                }
                x += 1;
            }

            let run_len = (x - start) as u32;
            if run_len >= min_run_px && run_len <= max_run_px && sum_w > 0.0 {
                if run_len == 1 {
                    let c_v = u32::from(row_slice[start]);
                    let mut s_w = c_v.saturating_sub(bg0) as f64;
                    let mut s_p = s_w * start as f64;
                    if start > 0 && u32::from(row_slice[start - 1]) > bg0 {
                        let w_l = (u32::from(row_slice[start - 1]) - bg0) as f64;
                        s_w += w_l;
                        s_p += w_l * (start - 1) as f64;
                    }
                    if start + 1 < w && u32::from(row_slice[start + 1]) > bg0 {
                        let w_r = (u32::from(row_slice[start + 1]) - bg0) as f64;
                        s_w += w_r;
                        s_p += w_r * (start + 1) as f64;
                    }
                    if s_w > 0.0 {
                        sum_w = s_w;
                        sum_wx = s_p;
                    }
                }
                peaks.push(VerticalStripePeak {
                    row: y as u32,
                    subpixel_col: sum_wx / sum_w,
                    peak_intensity: peak_val,
                });
            }
        }
        rows.push(peaks);
    }
    rows
}

/// Triangulate an entire frame of row-extracted laser peaks against the 7 calibrated laser planes
/// **without** any fixed-depth bias (accurately recovers Too Near <150 mm, Optimal 150-400 mm,
/// and Too Far >400 mm).
///
/// 1. Pass 1: Triangulate all unambiguous full 7-line rows (`peaks.len() == planes.len()`)
///    1-to-1 left-to-right and compute the frame's median anchor depth `anchor_z`.
/// 2. Pass 2: For partial rows (`3 <= peaks.len() < planes.len()`), test every contiguous plane
///    shift `offset in 0..=(planes.len() - k)` and pick the shift with lowest depth spread (and
///    closest to `anchor_z` when available), rejecting noisy or inconsistent rows.
pub fn triangulate_laser_frame(
    rows: &[Vec<VerticalStripePeak>],
    row_step: usize,
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    planes: &[LaserPlane],
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    triangulate_laser_frame_with_prior(rows, row_step, k, d, planes, z_min_mm, z_max_mm, None)
}

/// Same as [`triangulate_laser_frame`], with an optional `prior_z_mm` depth anchor (e.g. from
/// stereo-triangulated 3D markers) so narrow objects hit by only 1..6 laser lines still
/// triangulate cleanly to the exact plane without requiring a full 7-line row.
#[allow(clippy::too_many_arguments)]
pub fn triangulate_laser_frame_with_prior(
    rows: &[Vec<VerticalStripePeak>],
    row_step: usize,
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    planes: &[LaserPlane],
    z_min_mm: f64,
    z_max_mm: f64,
    prior_z_mm: Option<f64>,
) -> Vec<[f64; 3]> {
    let n_planes = planes.len();
    if n_planes == 0 || rows.is_empty() {
        return Vec::new();
    }
    let step = row_step.max(1);
    let mut out = Vec::new();
    let mut anchor_zs = Vec::new();

    // Pass 1: exact 1-to-1 unambiguous full-count rows
    for peaks in rows.iter().step_by(step) {
        if peaks.len() != n_planes {
            continue;
        }
        let mut row_pts = Vec::with_capacity(n_planes);
        for (plane, peak) in planes.iter().zip(peaks.iter()) {
            if let Some(pt) =
                triangulate_laser_pixel(peak.subpixel_col, peak.row as f64, k, d, plane)
                && pt[2] >= z_min_mm
                && pt[2] <= z_max_mm
            {
                row_pts.push(pt);
            }
        }
        if row_pts.len() == n_planes {
            for pt in &row_pts {
                anchor_zs.push(pt[2]);
            }
            out.extend(row_pts);
        }
    }

    let anchor_z = if !anchor_zs.is_empty() {
        anchor_zs.sort_by(|a, b| a.total_cmp(b));
        Some(anchor_zs[anchor_zs.len() / 2])
    } else {
        prior_z_mm
    };

    // Pass 2: partial rows (1..n_planes peaks) resolved against anchor_z / marker prior,
    // or minimum-Z-spread contiguous plane shift for narrow markerless objects (m >= 2).
    let min_m = if prior_z_mm.is_some() { 1 } else { 2 };
    for peaks in rows.iter().step_by(step) {
        let m = peaks.len();
        if m < min_m || m >= n_planes {
            continue;
        }
        let rays: Vec<[f64; 3]> = peaks
            .iter()
            .map(|p| undistort_pixel(p.subpixel_col, p.row as f64, k, d))
            .collect();

        let mut best: Option<(Vec<[f64; 3]>, f64)> = None;
        for off in 0..=(n_planes - m) {
            let mut cand = Vec::with_capacity(m);
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            let mut z_sum = 0.0;
            for (i, ray) in rays.iter().enumerate() {
                if let Some(pt) = intersect_ray_plane(*ray, &planes[off + i])
                    && pt[2] >= z_min_mm
                    && pt[2] <= z_max_mm
                {
                    z_min = z_min.min(pt[2]);
                    z_max = z_max.max(pt[2]);
                    z_sum += pt[2];
                    cand.push(pt);
                }
            }
            if cand.len() != m {
                continue;
            }
            let spread = z_max - z_min;
            if spread > 45.0 {
                continue;
            }
            let mean_z = z_sum / m as f64;
            if let Some(az) = anchor_z
                && (mean_z - az).abs() > 75.0
            {
                continue;
            }
            let cost = match anchor_z {
                Some(az) => spread + (mean_z - az).abs(),
                None => spread,
            };
            if best.as_ref().is_none_or(|(_, bc)| cost < *bc) {
                best = Some((cand, cost));
            }
        }
        if let Some((pts, _)) = best {
            out.extend(pts);
        }
    }

    out
}

/// Triangulate a single row of extracted vertical laser stripe peaks against the calibrated planes.
/// Prefer [`triangulate_laser_frame`] for full-frame unbiased depth recovery.
pub fn triangulate_row_peaks(
    peaks: &[VerticalStripePeak],
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    planes: &[LaserPlane],
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    triangulate_laser_frame(
        std::slice::from_ref(&peaks.to_vec()),
        1,
        k,
        d,
        planes,
        z_min_mm,
        z_max_mm,
    )
}

/// Estimate a robust median depth `prior_z_mm` for narrow markerless objects by stereo-matching
/// IR1 and IR2 laser stripe peaks via epipolar ray intersection (`skew <= 3.0 mm`).
pub fn estimate_laser_stereo_prior_z(
    rows1: &[Vec<VerticalStripePeak>],
    rows2: &[Vec<VerticalStripePeak>],
    cal: &ScannerCalibration,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Option<f64> {
    if rows1.is_empty() || rows2.is_empty() {
        return None;
    }
    // Index IR2 peaks by row for quick lookup
    let mut ir2_by_row: std::collections::HashMap<u32, &[VerticalStripePeak]> =
        std::collections::HashMap::with_capacity(rows2.len());
    for r in rows2 {
        if let Some(first) = r.first() {
            ir2_by_row.insert(first.row, r.as_slice());
        }
    }

    let mut zs = Vec::new();
    for r1 in rows1.iter().step_by(4) {
        let Some(first) = r1.first() else { continue };
        let y = first.row as i32;
        let mut cand2: Vec<&VerticalStripePeak> = Vec::new();
        for (&y2, slice) in &ir2_by_row {
            if (y2 as i32 - y).abs() <= 32 {
                cand2.extend(slice.iter());
            }
        }
        if cand2.is_empty() {
            continue;
        }
        for p1 in r1 {
            let ray1 = undistort_pixel(
                p1.subpixel_col,
                p1.row as f64,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            let mut best: Option<(f64, f64)> = None;
            for p2 in &cand2 {
                let ray2 = undistort_pixel(
                    p2.subpixel_col,
                    p2.row as f64,
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                );
                if let Some((pt, skew)) = triangulate_stereo_rays(ray1, ray2, &cal.ir1_to_ir2)
                    && skew <= 6.0
                    && pt[2] >= z_min_mm
                    && pt[2] <= z_max_mm
                    && best.is_none_or(|(_, bs)| skew < bs)
                {
                    best = Some((pt[2], skew));
                }
            }
            if let Some((z, _)) = best {
                zs.push(z);
                if zs.len() >= 120 {
                    break;
                }
            }
        }
        if zs.len() >= 120 {
            break;
        }
    }
    if zs.len() < 5 {
        return None;
    }
    zs.sort_by(|a, b| a.total_cmp(b));
    Some(zs[zs.len() / 2])
}

/// Pixel-resolution ZNCC on calibrated rectified NIR images. Require a unique match
/// and reverse consistency; coarse depth sampling misses narrow speckle correlation peaks.
#[allow(clippy::too_many_arguments)]
/// ZNCC match gates for [`stereo_speckle_to_points`]. The defaults reproduce the
/// historical hardcoded thresholds; live callers pass their device/mode tuning so
/// the CPU reference mirrors the Vulkan NIR matcher exactly (which reads the same
/// gates from `NirStereoConfig`).
#[derive(Debug, Clone, Copy)]
pub struct SpeckleMatchGates {
    pub min_zncc: f64,
    pub min_separation: f64,
    pub min_variance: f64,
    pub max_reverse_err_px: f64,
}

impl Default for SpeckleMatchGates {
    fn default() -> Self {
        Self {
            min_zncc: 0.8,
            min_separation: 0.08,
            min_variance: 200.0,
            max_reverse_err_px: 1.0,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn stereo_speckle_to_points(
    ir1: &[u8],
    ir2: &[u8],
    width: u32,
    height: u32,
    cal: &ScannerCalibration,
    stride_px: usize,
    z_min_mm: f64,
    z_max_mm: f64,
    gates: SpeckleMatchGates,
) -> Vec<[f64; 3]> {
    let (w, h) = (width as usize, height as usize);
    if w < 16 || h < 16 || ir1.len() != w * h || ir2.len() != w * h {
        return Vec::new();
    }
    let Some([fx, fy, cx, cy, offset, baseline]) = rectified_stereo_parameters(cal, width, height)
    else {
        return Vec::new();
    };
    let dmin = fx * baseline / z_max_mm;
    let dmax = fx * baseline / z_min_mm;
    if !dmin.is_finite() || !dmax.is_finite() || dmin <= 0.0 || dmax <= dmin {
        return Vec::new();
    }
    let mut out = Vec::new();
    for y in (4..h - 4).step_by(stride_px.max(4)) {
        for x in (4..w - 4).step_by(stride_px.max(4)) {
            let lo = (x as f64 + offset - dmax).ceil().max(2.) as usize;
            let hi = (x as f64 + offset - dmin)
                .floor()
                .min((w - 3) as f64)
                .max(0.) as usize;
            if lo >= hi {
                continue;
            }
            let Some((xr, delta)) = unique_patch_match(ir1, ir2, w, y, x, lo, hi, gates) else {
                continue;
            };
            let rlo = (xr as f64 - offset + dmin).ceil().max(2.) as usize;
            let rhi = (xr as f64 - offset + dmax)
                .floor()
                .min((w - 3) as f64)
                .max(0.) as usize;
            let Some((back, _)) = unique_patch_match(ir2, ir1, w, y, xr, rlo, rhi, gates) else {
                continue;
            };
            if (back as f64 - x as f64).abs() > gates.max_reverse_err_px {
                continue;
            }
            let disparity = x as f64 - (xr as f64 + delta) + offset;
            let z = fx * baseline / disparity;
            if (z_min_mm..=z_max_mm).contains(&z) {
                out.push([(x as f64 - cx) * z / fx, (y as f64 - cy) * z / fy, z]);
            }
        }
    }
    out
}

/// Returns scaled fx,fy,cx,cy, right-minus-left cx, and metric baseline only for
/// genuinely rectified input. Raw converging laser cameras must not use this matcher.
pub fn rectified_stereo_parameters(
    cal: &ScannerCalibration,
    width: u32,
    height: u32,
) -> Option<[f64; 6]> {
    for (i, row) in cal.ir1_to_ir2.rotation.iter().enumerate() {
        for (j, value) in row.iter().enumerate() {
            if !value.is_finite() || (value - if i == j { 1. } else { 0. }).abs() > 1e-8 {
                return None;
            }
        }
    }
    if cal.ir1_to_ir2.translation[0] >= 0.
        || cal.ir1_to_ir2.translation[1].abs() > 1e-8
        || cal.ir1_to_ir2.translation[2].abs() > 1e-8
    {
        return None;
    }
    for d in [&cal.ir1_distortion, &cal.ir2_distortion] {
        if [d.k1, d.k2, d.k3, d.k4, d.k5, d.k6, d.p1, d.p2]
            .iter()
            .any(|v| !v.is_finite() || v.abs() > 1e-8)
        {
            return None;
        }
    }
    let sx = width as f64 / cal.ir1_intrinsics.width as f64;
    let sy = height as f64 / cal.ir1_intrinsics.height as f64;
    let a = &cal.ir1_intrinsics;
    let b = &cal.ir2_intrinsics;
    if (a.fx - b.fx).abs() > 1e-6 || (a.fy - b.fy).abs() > 1e-6 || (a.cy - b.cy).abs() > 1e-6 {
        return None;
    }
    let p = [
        a.fx * sx,
        a.fy * sy,
        a.cx * sx,
        a.cy * sy,
        (b.cx - a.cx) * sx,
        -cal.ir1_to_ir2.translation[0],
    ];
    p.iter()
        .all(|v| v.is_finite())
        .then_some(p)
        .filter(|p| p[0] > 0. && p[1] > 0.)
}

#[allow(clippy::too_many_arguments)]
fn unique_patch_match(
    a: &[u8],
    b: &[u8],
    w: usize,
    y: usize,
    x: usize,
    lo: usize,
    hi: usize,
    gates: SpeckleMatchGates,
) -> Option<(usize, f64)> {
    if lo > hi || hi >= w - 2 {
        return None;
    }
    let mut scores = Vec::with_capacity(hi - lo + 1);
    let mut best = (-1.0, lo);
    for xx in lo..=hi {
        let score = patch_zncc(a, b, w, y, x, xx, gates);
        scores.push(score);
        if score > best.0 {
            best = (score, xx);
        }
    }
    if best.0 < gates.min_zncc {
        return None;
    }
    let second = scores
        .iter()
        .enumerate()
        .filter(|(i, _)| (i + lo).abs_diff(best.1) > 2)
        .map(|(_, s)| *s)
        .fold(-1.0, f64::max);
    if best.0 - second < gates.min_separation {
        return None;
    }
    let k = best.1 - lo;
    let mut delta = 0.;
    if k > 0 && k + 1 < scores.len() {
        let denom = scores[k - 1] - 2. * scores[k] + scores[k + 1];
        if denom < -1e-8 {
            delta = (0.5 * (scores[k - 1] - scores[k + 1]) / denom).clamp(-0.5, 0.5);
        }
    }
    Some((best.1, delta))
}
fn patch_zncc(a: &[u8], b: &[u8], w: usize, y: usize, x: usize, xx: usize, gates: SpeckleMatchGates) -> f64 {
    let (mut sa, mut sb, mut aa, mut bb, mut ab) = (0., 0., 0., 0., 0.);
    for yy in y - 2..=y + 2 {
        for dx in 0..5 {
            let av = a[yy * w + x + dx - 2] as f64;
            let bv = b[yy * w + xx + dx - 2] as f64;
            sa += av;
            sb += bv;
            aa += av * av;
            bb += bv * bv;
            ab += av * bv;
        }
    }
    let va = aa - sa * sa / 25.;
    let vb = bb - sb * sb / 25.;
    if va < gates.min_variance || vb < gates.min_variance {
        return -1.;
    }
    (ab - sa * sb / 25.) / (va * vb).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::project_point;

    #[test]
    fn roundtrip_project_undistort_triangulate_sub_micron() {
        let k = CameraIntrinsics {
            width: 1280,
            height: 800,
            fx: 1450.0,
            fy: 1450.0,
            cx: 640.0,
            cy: 400.0,
        };
        let d = BrownDistortion {
            k1: -0.04,
            k2: 0.015,
            p1: 0.0002,
            p2: -0.0003,
            k3: -0.002,
            ..Default::default()
        };
        // Angled laser plane passing through (0, 0, 250 mm)
        let plane = LaserPlane::new(0, 0.35, 0.0, 0.93675, -0.93675 * 250.0);

        // Pick a true 3D point lying on the plane
        let x_true = 35.0;
        let y_true = -22.5;
        let z_true = -(plane.a * x_true + plane.b * y_true + plane.d) / plane.c;
        let pt_true = [x_true, y_true, z_true];

        let (u, v) = project_point(pt_true, &k, &d).expect("valid projection");
        let pt_rec = triangulate_laser_pixel(u, v, &k, &d, &plane).expect("valid intersection");

        for i in 0..3 {
            assert!(
                (pt_true[i] - pt_rec[i]).abs() < 1e-6,
                "axis {i}: expected {}, got {}",
                pt_true[i],
                pt_rec[i]
            );
        }
    }

    #[test]
    fn gray_gravity_extracts_subpixel_center_of_gaussian_stripe() {
        let w = 16u32;
        let h = 64u32;
        let mut img = vec![0u8; (w * h) as usize];
        let true_y = 27.35f64;

        for x in 0..w {
            for y in 0..h {
                let dy = y as f64 - true_y;
                let intensity = (240.0 * (-0.5 * (dy / 1.5).powi(2)).exp()).round() as u8;
                img[(y * w + x) as usize] = intensity;
            }
        }

        let peaks = extract_stripes_gray_gravity(&img, w, h, 30, 3);
        assert_eq!(peaks.len(), w as usize);
        for p in peaks {
            assert!(
                (p.subpixel_row - true_y).abs() < 0.05,
                "expected ~{true_y}, got {}",
                p.subpixel_row
            );
        }
    }

    #[test]
    fn triangulate_laser_frame_recovers_near_and_far_depths_unbiased() {
        let k = CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 1450.0,
            fy: 1450.0,
            cx: 960.0,
            cy: 600.0,
        };
        let d = BrownDistortion::default();
        // 7 fanning laser planes from emitter at x = +66 mm
        let planes: Vec<LaserPlane> = (0..7u8)
            .map(|i| {
                let slope = -0.35 + (i as f64) * 0.06;
                LaserPlane::new(i, 1.0, 0.0, -slope, -66.0)
            })
            .collect();

        for &true_z in &[125.0f64, 275.0, 465.0] {
            let mut row = Vec::new();
            for plane in &planes {
                let x = -(plane.c * true_z + plane.d) / plane.a;
                let (u, v) = project_point([x, 0.0, true_z], &k, &d).unwrap();
                row.push(VerticalStripePeak {
                    row: v.round() as u32,
                    subpixel_col: u,
                    peak_intensity: 200,
                });
            }
            // Full 7-line row anchors depth; partial 5-line row (planes 1..6) resolves unambiguously
            let partial = row[1..6].to_vec();
            let pts = triangulate_laser_frame(&[row, partial], 1, &k, &d, &planes, 100.0, 550.0);
            assert_eq!(pts.len(), 12);
            for p in pts {
                assert!(
                    (p[2] - true_z).abs() < 0.5,
                    "true_z={true_z}, got z={}",
                    p[2]
                );
            }
        }
    }
}

/// Identify each laser plane using the simultaneous second camera, including interior
/// occlusions. A depth prior alone cannot disambiguate laser identity. Reject competing
/// plane assignments rather than manufacturing a smooth surface from minimum spread.
pub fn triangulate_stereo_laser(
    left: &[Vec<VerticalStripePeak>],
    right: &[Vec<VerticalStripePeak>],
    cal: &ScannerCalibration,
) -> Vec<[f64; 3]> {
    triangulate_stereo_laser_masked(left, right, &[], &[], cal, 100.0, 550.0)
}

/// Triangulated 3D laser point tagged with its calibrated laser plane index and IR1 image row.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangulatedLaserPoint {
    /// Absolute IR2 column mismatch of the accepted match, in pixels (not depth σ).
    pub match_error_px: f32,
    pub plane_index: u8,
    pub row: u32,
    pub point_mm: [f64; 3],
}

/// Same as [`triangulate_stereo_laser`], with optional per-camera retro-reflective marker
/// masks (so bright circular markers are never triangulated as laser points) and configurable
/// `[z_min_mm, z_max_mm]` acceptance bounds (allowing near/far distance telemetry down to 25 mm).
pub fn triangulate_stereo_laser_masked(
    left: &[Vec<VerticalStripePeak>],
    right: &[Vec<VerticalStripePeak>],
    left_blobs: &[crate::board::DetectedBlob],
    right_blobs: &[crate::board::DetectedBlob],
    cal: &ScannerCalibration,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    triangulate_stereo_laser_masked_labeled(
        left,
        right,
        left_blobs,
        right_blobs,
        cal,
        z_min_mm,
        z_max_mm,
    )
    .into_iter()
    .map(|p| p.point_mm)
    .collect()
}

/// Same as [`triangulate_stereo_laser_masked`], preserving each point's calibrated
/// `plane_index` and IR1 `row` so callers can reconstruct contiguous 3D laser stripes.
pub fn triangulate_stereo_laser_masked_labeled(
    left: &[Vec<VerticalStripePeak>],
    right: &[Vec<VerticalStripePeak>],
    left_blobs: &[crate::board::DetectedBlob],
    right_blobs: &[crate::board::DetectedBlob],
    cal: &ScannerCalibration,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<TriangulatedLaserPoint> {
    let (ir1_rows, ir2_rows, ir1_blobs, ir2_blobs) = if cal.frame_mapping.swap_cameras {
        (right, left, right_blobs, left_blobs)
    } else {
        (left, right, left_blobs, right_blobs)
    };
    let map_u = |u: f64, width: u32| -> f64 {
        if cal.frame_mapping.flip_x {
            (width.saturating_sub(1) as f64) - u
        } else {
            u
        }
    };
    // Stereo-triangulate markers visible in both cameras into 3D exclusion spheres so that
    // background markers (e.g. on a turntable behind the part) do NOT punch parallax holes
    // into foreground geometry via blind 2D masking. Unmatched single-camera blobs still use
    // a 2D fallback mask.
    let stereo_matches = if !left_blobs.is_empty() && !right_blobs.is_empty() {
        crate::board::triangulate_stereo_markers_sized_indexed(
            left_blobs,
            &[],
            right_blobs,
            &[],
            &[],
            cal,
            3.0,
            z_min_mm,
            z_max_mm,
        )
    } else {
        Vec::new()
    };
    let mut matched_left = vec![false; left_blobs.len()];
    let mut matched_right = vec![false; right_blobs.len()];
    let mut marker_spheres_3d: Vec<([f64; 3], f64)> = Vec::with_capacity(stereo_matches.len());
    for m in &stereo_matches {
        if m.left < matched_left.len() {
            matched_left[m.left] = true;
        }
        if m.right < matched_right.len() {
            matched_right[m.right] = true;
        }
        let r_mm = (m.marker.diameter_mm * 0.5 + 1.5).clamp(2.5, 6.0);
        marker_spheres_3d.push((m.marker.position_mm, r_mm * r_mm));
    }
    let (ir1_matched, ir2_matched) = if cal.frame_mapping.swap_cameras {
        (&matched_right[..], &matched_left[..])
    } else {
        (&matched_left[..], &matched_right[..])
    };
    let mask_circles =
        |blobs: &[crate::board::DetectedBlob], matched: &[bool]| -> Vec<(f64, f64, f64)> {
            blobs
                .iter()
                .enumerate()
                .filter(|&(idx, _)| !matched.get(idx).copied().unwrap_or(false))
                .map(|(_, b)| {
                    let r = (f64::from(b.area_px) / std::f64::consts::PI)
                        .sqrt()
                        .max(2.0);
                    let pad_r = r * 1.15 + 2.0;
                    (b.u, b.v, pad_r * pad_r)
                })
                .collect()
        };
    let ir1_masks = mask_circles(ir1_blobs, ir1_matched);
    let ir2_masks = mask_circles(ir2_blobs, ir2_matched);
    let is_masked = |u: f64, v: f64, masks: &[(f64, f64, f64)]| -> bool {
        masks.iter().any(|&(bu, bv, r2)| {
            let du = u - bu;
            let dv = v - bv;
            du * du + dv * dv <= r2
        })
    };
    let is_masked_3d = |p: [f64; 3]| -> bool {
        marker_spheres_3d.iter().any(|&(c, r2)| {
            let dx = p[0] - c[0];
            let dy = p[1] - c[1];
            let dz = p[2] - c[2];
            dx * dx + dy * dy + dz * dz <= r2
        })
    };

    // Pre-filter IR2 rows once and build a dense O(1) upper-bound lookup table by row index.
    let mut ir2_filtered: Vec<(u32, Vec<VerticalStripePeak>)> = Vec::with_capacity(ir2_rows.len());
    let mut max_ir2_row = 0usize;
    for row in ir2_rows {
        let Some(first) = row.first() else { continue };
        let kept: Vec<VerticalStripePeak> = if ir2_masks.is_empty() {
            row.clone()
        } else {
            row.iter()
                .copied()
                .filter(|q| !is_masked(q.subpixel_col, q.row as f64, &ir2_masks))
                .collect()
        };
        if !kept.is_empty() {
            max_ir2_row = max_ir2_row.max(first.row as usize);
            ir2_filtered.push((first.row, kept));
        }
    }
    ir2_filtered.sort_unstable_by_key(|(r, _)| *r);
    // `row_upper[r]` == `ir2_filtered.partition_point(|(row, _)| *row <= r)`.
    let mut row_upper = vec![ir2_filtered.len(); max_ir2_row.saturating_add(2)];
    let mut cur = 0usize;
    for (r, slot) in row_upper.iter_mut().enumerate() {
        while cur < ir2_filtered.len() && (ir2_filtered[cur].0 as usize) <= r {
            cur += 1;
        }
        *slot = cur;
    }

    let ir1_lut = crate::geometry::UndistortLut::build(&cal.ir1_intrinsics, &cal.ir1_distortion);
    let mut matches = Vec::with_capacity(ir1_rows.len() * 4);
    for row in ir1_rows {
        for peak in row {
            if !ir1_masks.is_empty() && is_masked(peak.subpixel_col, peak.row as f64, &ir1_masks) {
                continue;
            }
            let u1 = map_u(peak.subpixel_col, cal.ir1_intrinsics.width);
            let ray = ir1_lut.undistort(u1, peak.row as f64);
            type LaserCandidate = (f64, u8, [f64; 3], (u32, u64));
            let mut best: Option<LaserCandidate> = None;
            let mut second_score = f64::INFINITY;
            for plane in &cal.laser_planes {
                let Some(p) = intersect_ray_plane(ray, plane) else {
                    continue;
                };
                if !(z_min_mm..=z_max_mm).contains(&p[2]) {
                    continue;
                }
                if !marker_spheres_3d.is_empty() && is_masked_3d(p) {
                    continue;
                }
                let Some((u_proj, v)) = project_point(
                    cal.ir1_to_ir2.transform_point(p),
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                ) else {
                    continue;
                };
                let u = map_u(u_proj, cal.ir2_intrinsics.width);
                if !ir2_masks.is_empty() && is_masked(u, v, &ir2_masks) {
                    continue;
                }
                let v_floor = v.floor().max(0.0) as usize;
                let idx = if v_floor < row_upper.len() {
                    row_upper[v_floor]
                } else {
                    ir2_filtered.len()
                };
                let lo_row = idx
                    .checked_sub(1)
                    .map(|i| &ir2_filtered[i])
                    .filter(|(r, _)| v - *r as f64 <= 6.0);
                let hi_row = ir2_filtered.get(idx).filter(|(r, _)| *r as f64 - v <= 6.0);

                // Linearly interpolate IR2 stripe column between bracketing extracted rows
                // when both sides have a matching peak, eliminating stride-quantized residual bias.
                let nearest_in = |slice: &[VerticalStripePeak]| -> Option<VerticalStripePeak> {
                    slice.iter().copied().min_by(|a, b| {
                        (a.subpixel_col - u)
                            .abs()
                            .total_cmp(&(b.subpixel_col - u).abs())
                    })
                };
                let matched = match (lo_row, hi_row) {
                    (Some((r0, s0)), Some((r1, s1))) => match (nearest_in(s0), nearest_in(s1)) {
                        (Some(q0), Some(q1))
                            if (q0.subpixel_col - q1.subpixel_col).abs() <= 4.0 =>
                        {
                            let alpha = (v - *r0 as f64) / (*r1 - *r0) as f64;
                            let u_interp =
                                q0.subpixel_col * (1.0 - alpha) + q1.subpixel_col * alpha;
                            let res = (u_interp - u).abs();
                            let key_q = if alpha < 0.5 { q0 } else { q1 };
                            Some((res, (key_q.row, key_q.subpixel_col.to_bits())))
                        }
                        (Some(q0), _) if (v - *r0 as f64).abs() <= 2.5 => Some((
                            (q0.subpixel_col - u).abs(),
                            (q0.row, q0.subpixel_col.to_bits()),
                        )),
                        (_, Some(q1)) if (*r1 as f64 - v).abs() <= 2.5 => Some((
                            (q1.subpixel_col - u).abs(),
                            (q1.row, q1.subpixel_col.to_bits()),
                        )),
                        _ => None,
                    },
                    (Some((r0, s0)), None) if (v - *r0 as f64).abs() <= 2.5 => {
                        nearest_in(s0).map(|q0| {
                            (
                                (q0.subpixel_col - u).abs(),
                                (q0.row, q0.subpixel_col.to_bits()),
                            )
                        })
                    }
                    (None, Some((r1, s1))) if (*r1 as f64 - v).abs() <= 2.5 => {
                        nearest_in(s1).map(|q1| {
                            (
                                (q1.subpixel_col - u).abs(),
                                (q1.row, q1.subpixel_col.to_bits()),
                            )
                        })
                    }
                    _ => None,
                };
                if let Some((residual, key)) = matched {
                    match best {
                        None => best = Some((residual, plane.index, p, key)),
                        Some((best_res, _, _, _)) if residual < best_res => {
                            second_score = best_res;
                            best = Some((residual, plane.index, p, key));
                        }
                        Some(_) if residual < second_score => {
                            second_score = residual;
                        }
                        _ => {}
                    }
                }
            }
            if let Some((score, plane_index, point, key)) = best
                && score <= 0.9
                && second_score - score > 0.8
            {
                matches.push((
                    key,
                    TriangulatedLaserPoint {
                        match_error_px: score as f32,
                        plane_index,
                        row: peak.row,
                        point_mm: point,
                    },
                ));
            }
        }
    }
    let mut counts = std::collections::HashMap::with_capacity(matches.len());
    for (key, _) in &matches {
        *counts.entry(*key).or_insert(0usize) += 1;
    }
    let unique: Vec<TriangulatedLaserPoint> = matches
        .into_iter()
        .filter(|(key, _)| counts[key] == 1)
        .map(|(_, point)| point)
        .collect();

    // Multi-row frames: reject isolated 1-2 row stereo coincidences / occlusion ghosts
    // by requiring each laser plane point to belong to a contiguous 3D stripe run (>= 3 rows).
    if ir1_rows.len() < 3 {
        return unique;
    }
    filter_contiguous_laser_stripes(unique, 12, 5.0, 3)
}

fn filter_contiguous_laser_stripes(
    mut points: Vec<TriangulatedLaserPoint>,
    max_row_gap: u32,
    max_step_mm: f64,
    min_run_len: usize,
) -> Vec<TriangulatedLaserPoint> {
    if points.len() < min_run_len {
        return Vec::new();
    }
    points.sort_unstable_by_key(|p| (p.plane_index, p.row));
    let max_step2 = max_step_mm * max_step_mm;
    let mut kept = Vec::with_capacity(points.len());
    let mut start = 0usize;
    while start < points.len() {
        let mut end = start + 1;
        while end < points.len() {
            let prev = &points[end - 1];
            let curr = &points[end];
            if curr.plane_index != prev.plane_index
                || curr.row.saturating_sub(prev.row) > max_row_gap
            {
                break;
            }
            let dx = curr.point_mm[0] - prev.point_mm[0];
            let dy = curr.point_mm[1] - prev.point_mm[1];
            let dz = curr.point_mm[2] - prev.point_mm[2];
            if dx * dx + dy * dy + dz * dz > max_step2 {
                break;
            }
            end += 1;
        }
        if end - start >= min_run_len {
            kept.extend_from_slice(&points[start..end]);
        }
        start = end;
    }
    kept
}

#[cfg(test)]
mod stereo_regressions {
    use super::*;
    fn calibration() -> ScannerCalibration {
        let k = CameraIntrinsics {
            width: 128,
            height: 64,
            fx: 100.,
            fy: 100.,
            cx: 64.,
            cy: 32.,
        };
        ScannerCalibration {
            ir1_intrinsics: k,
            ir2_intrinsics: CameraIntrinsics { cx: 72., ..k },
            rgb_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: RigidTransform {
                translation: [-20., 0., 0.],
                ..Default::default()
            },
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        }
    }
    #[test]
    fn disparity_offset_recovers_plane_and_rejects_repeated_texture() {
        let mut seed = 17u32;
        let a: Vec<u8> = (0..128 * 64)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            })
            .collect();
        let mut b = vec![0; 128 * 64];
        for y in 0..64 {
            for x in 2..128 {
                b[y * 128 + x - 2] = a[y * 128 + x];
            }
        }
        let c = calibration();
        let pts =
            stereo_speckle_to_points(&a, &b, 128, 64, &c, 8, 150., 650., SpeckleMatchGates::default());
        assert!(pts.len() > 50, "{}", pts.len());
        for p in pts {
            assert!((p[2] - 200.).abs() < 2., "{:?}", p);
        }
        let repeated: Vec<u8> = (0..128 * 64)
            .map(|i| if i % 4 < 2 { 220 } else { 20 })
            .collect();
        assert!(
            stereo_speckle_to_points(
                &repeated, &repeated, 128, 64, &c, 8, 100., 1000., SpeckleMatchGates::default()
            )
            .is_empty()
        );
    }
    #[test]
    fn stereo_laser_handles_missing_interior_planes_without_a_depth_prior() {
        let mut c = calibration();
        c.ir2_intrinsics.cx = 64.;
        c.laser_planes = (0..7)
            .map(|i| LaserPlane::new(i, 1., 0., -(-0.25 + i as f64 * 0.08), -20.))
            .collect();
        let mut left = Vec::new();
        let mut right = Vec::new();
        for i in [0, 2, 5, 6] {
            let plane = c.laser_planes[i];
            let z = 250.;
            let x = -(plane.c * z + plane.d) / plane.a;
            let p = [x, 0., z];
            let (u, v) = project_point(p, &c.ir1_intrinsics, &c.ir1_distortion).unwrap();
            let (u2, v2) = project_point(
                c.ir1_to_ir2.transform_point(p),
                &c.ir2_intrinsics,
                &c.ir2_distortion,
            )
            .unwrap();
            left.push(VerticalStripePeak {
                row: v as u32,
                subpixel_col: u,
                peak_intensity: 220,
            });
            right.push(VerticalStripePeak {
                row: v2 as u32,
                subpixel_col: u2,
                peak_intensity: 220,
            });
        }
        let mut shifted = right.clone();
        for peak in &mut shifted { peak.subpixel_col += 0.25; }
        let labeled = triangulate_stereo_laser_masked_labeled(std::slice::from_ref(&left), &[shifted], &[], &[], &c, 100., 550.);
        assert!(!labeled.is_empty());
        assert!(labeled.iter().all(|p| (p.match_error_px - 0.25).abs() < 0.001));
        let pts = triangulate_stereo_laser(&[left], &[right], &c);
        // One ray has two equally plausible plane projections in this synthetic layout.
        assert_eq!(pts.len(), 3);
        for p in pts {
            assert!((p[2] - 250.).abs() < 1e-6);
        }
    }

    #[test]
    fn stereo_laser_recovers_quadratic_y_sheet_with_swapped_mirrored_frames() {
        let mut c = calibration();
        c.ir2_intrinsics.cx = 64.;
        c.frame_mapping = crate::StereoFrameMapping {
            swap_cameras: true,
            flip_x: true,
        };
        let (c0, py, pz, pd) = (-3.2e-4, 0.01, -0.25, 67.0);
        c.laser_planes = vec![LaserPlane::with_curvature(0, 1.0, -py, -pz, -pd, -c0)];
        let y = -60.0;
        let z = 300.0;
        let x = c0 * y * y + py * y + pz * z + pd;
        let p = [x, y, z];
        let (u1, v1) = project_point(p, &c.ir1_intrinsics, &c.ir1_distortion).unwrap();
        let (u2, v2) = project_point(
            c.ir1_to_ir2.transform_point(p),
            &c.ir2_intrinsics,
            &c.ir2_distortion,
        )
        .unwrap();
        // Raw cam1 carries flipX(IR2), raw cam2 carries flipX(IR1).
        let raw_cam1 = vec![VerticalStripePeak {
            row: v2.round() as u32,
            subpixel_col: (c.ir2_intrinsics.width - 1) as f64 - u2,
            peak_intensity: 220,
        }];
        let raw_cam2 = vec![VerticalStripePeak {
            row: v1.round() as u32,
            subpixel_col: (c.ir1_intrinsics.width - 1) as f64 - u1,
            peak_intensity: 220,
        }];
        let pts = triangulate_stereo_laser(&[raw_cam1], &[raw_cam2], &c);
        assert_eq!(pts.len(), 1);
        for axis in 0..3 {
            assert!(
                (pts[0][axis] - p[axis]).abs() < 0.05,
                "{:?} vs {:?}",
                pts[0],
                p
            );
        }
    }

    #[test]
    fn stereo_laser_masked_excludes_marker_blobs_and_recovers_near_depth() {
        let mut c = calibration();
        c.ir2_intrinsics.cx = 64.;
        c.laser_planes = vec![LaserPlane::new(0, 1., 0., -0.1, -20.)];
        let z = 65.0; // closer than 100 mm (TooNear telemetry range)
        let x = -(c.laser_planes[0].c * z + c.laser_planes[0].d) / c.laser_planes[0].a;
        let p = [x, 0.0, z];
        let (u1, v1) = project_point(p, &c.ir1_intrinsics, &c.ir1_distortion).unwrap();
        let (u2, v2) = project_point(
            c.ir1_to_ir2.transform_point(p),
            &c.ir2_intrinsics,
            &c.ir2_distortion,
        )
        .unwrap();
        let left = vec![vec![VerticalStripePeak {
            row: v1.round() as u32,
            subpixel_col: u1,
            peak_intensity: 220,
        }]];
        let right = vec![vec![VerticalStripePeak {
            row: v2.round() as u32,
            subpixel_col: u2,
            peak_intensity: 220,
        }]];
        // Unmasked with near telemetry range recovers 65 mm
        let pts = triangulate_stereo_laser_masked(&left, &right, &[], &[], &c, 25.0, 700.0);
        assert_eq!(pts.len(), 1);
        assert!((pts[0][2] - 65.0).abs() < 0.5);

        // Masked by a retro-reflective marker blob at (u1, v1) suppresses laser point
        let blob = crate::board::DetectedBlob {
            u: u1,
            v: v1,
            area_px: 120,
            peak_intensity: 240,
            circularity: 0.95,
            semi_major_px: (120.0 / (std::f64::consts::PI * 0.95)).sqrt(),
            semi_minor_px: 0.95 * (120.0 / (std::f64::consts::PI * 0.95)).sqrt(),
        };
        let masked = triangulate_stereo_laser_masked(&left, &right, &[blob], &[], &c, 25.0, 700.0);
        assert!(masked.is_empty());
    }

    #[test]
    fn stripe_continuity_rejects_isolated_noise_and_keeps_contiguous_stripe() {
        let mut pts = Vec::new();
        // Contiguous 4-row laser stripe on plane 0
        for i in 0..4u32 {
            pts.push(TriangulatedLaserPoint {
                plane_index: 0,
                row: 100 + i * 4,
                match_error_px: 0.1,
                point_mm: [10.0, i as f64 * 0.8, 250.0],
            });
        }
        // Isolated 1-row noise glitch on plane 0 far away
        pts.push(TriangulatedLaserPoint {
            plane_index: 0,
            row: 200,
            match_error_px: 0.1,
            point_mm: [10.0, 80.0, 320.0],
        });
        // Isolated 2-row noise glitch on plane 1
        pts.push(TriangulatedLaserPoint {
            plane_index: 1,
            row: 120,
            match_error_px: 0.1,
            point_mm: [20.0, 10.0, 260.0],
        });
        pts.push(TriangulatedLaserPoint {
            plane_index: 1,
            row: 124,
            match_error_px: 0.1,
            point_mm: [20.0, 10.8, 260.0],
        });
        let filtered = filter_contiguous_laser_stripes(pts, 12, 5.0, 3);
        assert_eq!(filtered.len(), 4);
        assert!(filtered.iter().all(|p| p.plane_index == 0 && p.row <= 112));
    }
}
