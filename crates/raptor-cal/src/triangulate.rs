//! CPU reference blue-laser sub-pixel extraction (Gray-Gravity) and ray-plane triangulation.
//!
//! Serves as the deterministic ground-truth oracle for Phase 2 Vulkan compute shaders.

use crate::geometry::undistort_pixel;
use crate::model::{BrownDistortion, CameraIntrinsics, LaserPlane, RigidTransform};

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

/// Intersect an undistorted camera ray `t * [rx, ry, 1]` with a calibrated laser plane
/// `a*x + b*y + c*z + d = 0`. Returns the 3D point in mm if in front of the camera (`z > 0`).
pub fn intersect_ray_plane(ray: [f64; 3], plane: &LaserPlane) -> Option<[f64; 3]> {
    let denom = plane.a * ray[0] + plane.b * ray[1] + plane.c * ray[2];
    if denom.abs() < 1e-9 {
        return None;
    }
    let t = -plane.d / denom;
    if t <= 0.0 {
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

/// Triangulate a row of extracted vertical laser stripe peaks against the calibrated laser planes.
///
/// Handles both full 7-line rows (1-to-1 ordered match) and partial/occluded rows (1..N peaks)
/// by matching each peak monotonically to the plane whose ray intersection lies closest to the
/// nominal working distance (`275 mm`) within `[z_min_mm, z_max_mm]`.
pub fn triangulate_row_peaks(
    peaks: &[VerticalStripePeak],
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    planes: &[LaserPlane],
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    if peaks.is_empty() || planes.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(peaks.len().min(planes.len()));

    if peaks.len() == planes.len() {
        for (plane, peak) in planes.iter().zip(peaks.iter()) {
            if let Some(pt) = triangulate_laser_pixel(peak.subpixel_col, peak.row as f64, k, d, plane)
                && pt[2] >= z_min_mm
                && pt[2] <= z_max_mm
            {
                out.push(pt);
            }
        }
        return out;
    }

    // Partial or noisy row: assign each peak monotonically to the best matching plane
    let nominal_z = 275.0f64;
    let mut next_plane = 0usize;
    for peak in peaks {
        if next_plane >= planes.len() {
            break;
        }
        let ray = undistort_pixel(peak.subpixel_col, peak.row as f64, k, d);
        let mut best: Option<(usize, [f64; 3], f64)> = None;
        for (pi, plane) in planes.iter().enumerate().skip(next_plane) {
            if let Some(pt) = intersect_ray_plane(ray, plane)
                && pt[2] >= z_min_mm
                && pt[2] <= z_max_mm
            {
                let cost = (pt[2] - nominal_z).abs();
                if best.is_none_or(|(_, _, c)| cost < c) {
                    best = Some((pi, pt, cost));
                }
            }
        }
        if let Some((pi, pt, _)) = best {
            out.push(pt);
            next_plane = pi + 1;
        }
    }
    out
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
}
