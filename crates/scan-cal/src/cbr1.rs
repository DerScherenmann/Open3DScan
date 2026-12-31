//! Topological detector, homography indexer, 3D board pose estimator, and factory health
//! evaluator for the Creality CBR1 high-precision glass calibration board.
//!
//! # Physical CBR1 Topology
//! The CBR1 board carries a 7 × 6 grid at nominal 30.0 mm pitch (`x ∈ {0, 30, …, 180}`,
//! `y ∈ {0, 30, …, 150}` = 42 grid slots):
//! - **38 small `5.0 mm` circular dots** whose individual CMM-measured `(X_k, Y_k)` centers (`mm`)
//!   are encoded in order `0..38` in the board's QR code ([`CalibrationBoard::points_mm`]).
//! - **4 large `10.0 mm` circular orientation fiducials** (`4×` area) occupying the 4 remaining
//!   interior slots:
//!   - `A = (90, 60)` (`col 3, row 2`)
//!   - `B = (120, 60)` (`col 4, row 2`)
//!   - `C = (60, 90)` (`col 2, row 3`)
//!   - `D = (120, 90)` (`col 4, row 3`)
//!
//! Because `C - D = 2 * (A - B)` and `{A, B, C, D}` breaks every rotational, reflective, and
//! translational symmetry of the `7 × 6` grid, fitting a 4-point projective homography `H_init`
//! from `{A, B, C, D}` and refining `H` via normalized DLT + Gauss-Newton exclusively on the
//! matched CMM small dots yields 100% unambiguous dot indices `0..37` even under steep tilt,
//! radial distortion, and close-range partial framing.

use crate::board::CalibrationBoard;
use crate::geometry::{project_point, undistort_pixel};
use crate::model::{
    BrownDistortion, CameraIntrinsics, LaserPlane, RigidTransform, ScannerCalibration,
};
use crate::triangulate::{
    VerticalStripePeak, extract_vertical_stripes_adaptive, triangulate_stereo_rays,
};

/// Nominal `(X, Y)` coordinates (mm) of the 4 large 10.0 mm orientation fiducials `[A, B, C, D]`.
/// Used exclusively to seed the initial 4-point projective homography; all final homography
/// refinement and 3D metrology use only the 38 CMM-certified small dots.
pub const CBR1_LARGE_FIDUCIALS_MM: [[f64; 2]; 4] =
    [[90.0, 60.0], [120.0, 60.0], [60.0, 90.0], [120.0, 90.0]];

/// Nominal 7 × 6 grid pitch on the CBR1 plate (mm).
pub const CBR1_GRID_PITCH_MM: f64 = 30.0;

/// Single bright elliptical disk candidate extracted from a CBR1 frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cbr1Blob {
    /// Sub-pixel centroid in the input image's raw pixel coordinates.
    pub u: f64,
    pub v: f64,
    /// Connected component pixel area above adaptive local half-max threshold.
    pub area_px: u32,
    /// Peak 8-bit pixel intensity inside the disk.
    pub peak_intensity: u8,
    /// Fraction of disk pixels at `>= 252 DN` (`0.0..=1.0`), used to flag overexposure clipping.
    pub saturated_fraction: f32,
    /// Minor-to-major ellipse axis ratio (`0.0..=1.0`).
    pub circularity: f64,
    pub semi_major_px: f64,
    pub semi_minor_px: f64,
}

/// One CMM-certified 5 mm CBR1 dot (`dot_index ∈ 0..38`) localized in a single camera.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IndexedCbr1Dot {
    /// Exact index `0..38` into [`CalibrationBoard::points_mm`].
    pub dot_index: usize,
    /// CMM-certified board coordinates `(X, Y)` in mm (`Z = 0`).
    pub board_mm: [f64; 2],
    /// Centroid `(u, v)` in raw input image pixels (for live UI PiP overlays).
    pub raw_uv: [f64; 2],
    /// Centroid `(u, v)` in calibration camera pixels (after applying `flip_x` if active).
    pub cal_uv: [f64; 2],
    /// Undistorted normalized camera coordinates `[x, y]` (`z = 1.0`).
    pub undistorted_xy: [f64; 2],
    pub area_px: u32,
    pub peak_intensity: u8,
    pub saturated_fraction: f32,
}

/// Result of topological CBR1 grid detection in a single camera stream.
#[derive(Debug, Clone, PartialEq)]
pub struct SingleCameraCbr1Detection {
    /// All candidate bright circular blobs detected in the image.
    pub all_blobs: Vec<Cbr1Blob>,
    /// Raw image `(u, v)` positions of the 4 large 10 mm orientation fiducials `[A, B, C, D]`,
    /// when a valid constellation was locked.
    pub large_fiducials_raw_uv: Option<[[f64; 2]; 4]>,
    /// Calibration-space `(u, v)` positions of `[A, B, C, D]`.
    pub large_fiducials_cal_uv: Option<[[f64; 2]; 4]>,
    /// Matched CMM small dots sorted by `dot_index` (`0..38`).
    pub indexed_dots: Vec<IndexedCbr1Dot>,
    /// Planar homography RMS residual across `indexed_dots` in camera pixels.
    pub homography_rms_px: f64,
    /// Fraction of matched dots exhibiting significant sensor saturation (`saturated_fraction > 0.25`).
    pub clipped_dot_fraction: f32,
}

/// One CMM dot observed simultaneously in both IR1 and IR2, triangulated into 3D.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StereoIndexedCbr1Dot {
    pub dot_index: usize,
    pub board_mm: [f64; 2],
    /// Raw pixel centroid in V4L2 `cam1`.
    pub cam1_raw_uv: [f64; 2],
    /// Raw pixel centroid in V4L2 `cam2`.
    pub cam2_raw_uv: [f64; 2],
    /// Calibration-space pixel centroid in `IR1`.
    pub ir1_cal_uv: [f64; 2],
    /// Calibration-space pixel centroid in `IR2`.
    pub ir2_cal_uv: [f64; 2],
    /// Undistorted normalized ray `[x, y, 1.0]` in `IR1`.
    pub ir1_ray: [f64; 3],
    /// Undistorted normalized ray `[x, y, 1.0]` in `IR2`.
    pub ir2_ray: [f64; 3],
    /// Stereo-triangulated 3D position in `IR1` camera coordinates (mm).
    pub stereo_ir1_mm: [f64; 3],
    /// Closest-approach skew distance between the two stereo rays (mm).
    pub ray_skew_mm: f64,
    /// Reprojection error `(IR1_px, IR2_px)` of `stereo_ir1_mm`.
    pub stereo_reproj_px: [f64; 2],
    /// 3D residual `||stereo_ir1_mm - T_ir1_board * [X, Y, 0]||` in mm (populated once pose fits).
    pub cmm_error_3d_mm: f64,
}

/// Complete stereo CBR1 evaluation for one frame pair `(cam1, cam2)`.
#[derive(Debug, Clone, PartialEq)]
pub struct StereoCbr1Evaluation {
    /// Detection on calibration `IR1` (mapped from `cam2` when `swap_cameras` is true).
    pub ir1: SingleCameraCbr1Detection,
    /// Detection on calibration `IR2` (mapped from `cam1` when `swap_cameras` is true).
    pub ir2: SingleCameraCbr1Detection,
    /// Common CMM dots triangulated in 3D, sorted by `dot_index`.
    pub stereo_dots: Vec<StereoIndexedCbr1Dot>,
    /// Rigid 3D board pose `p_ir1 = R * [X_board, Y_board, 0] + t` (`R ∈ SO(3)`), if `>= 6` stereo dots matched.
    pub board_to_ir1: Option<RigidTransform>,
    /// 3D CMM Euclidean RMS error (mm) across all `stereo_dots`.
    pub cmm_rms_3d_mm: f64,
    /// Maximum 3D CMM dot error (mm).
    pub cmm_max_3d_mm: f64,
    /// Best-fit isotropic metric scale factor (`1.0` = exact CMM scale).
    pub scale_factor: f64,
    /// Signed metric length error across the 180 mm board span (`(scale_factor - 1.0) * 180.0`, mm).
    pub scale_error_180mm_mm: f64,
    /// Combined IR1 + IR2 stereo reprojection RMS error (px) of triangulated 3D stereo points.
    pub stereo_reproj_rms_px: f64,
    /// Reprojection RMS error (px) of the rigid CMM board model `T_ir1_board * [X_k, Y_k, 0]` into IR1 & IR2.
    pub model_reproj_rms_px: f64,
    /// Maximum ray skew distance (mm).
    pub max_ray_skew_mm: f64,
    /// Perpendicular scanner-to-board distance at the matched board centroid (mm).
    pub board_distance_mm: f64,
    /// Total tilt angle of the board normal relative to the scanner forward optical axis (degrees).
    pub board_tilt_deg: f64,
    /// Signed horizontal (yaw/left-right) and vertical (pitch/up-down) board tilt components (degrees).
    pub board_tilt_xy_deg: [f64; 2],
}

/// Stereo-verified blue-laser stripe sample intersected with the known 3D CMM glass plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserBoardSample {
    /// Assigned laser plane index (`0..7`).
    pub plane_index: u8,
    /// Calibration-space sub-pixel observation `(u, v)` in `IR1`.
    pub ir1_cal_uv: [f64; 2],
    /// Matched calibration-space sub-pixel observation `(u, v)` in `IR2`.
    pub ir2_cal_uv: [f64; 2],
    /// Undistorted normalized `IR1` ray `[rx, ry, 1.0]`.
    pub ir1_ray: [f64; 3],
    /// Exact 3D intersection of `ir1_ray` with the CMM-localized glass plane in `IR1` frame (mm).
    pub glass_point_ir1_mm: [f64; 3],
    /// Local `(X, Y)` coordinates on the CBR1 glass plate (mm).
    pub board_xy_mm: [f64; 2],
    /// Signed perpendicular offset (mm) of `glass_point_ir1_mm` against the active `LaserPlane`.
    pub plane_signed_error_mm: f64,
    /// Signed Z-depth error `z_laser_triangulated - z_glass` (mm).
    pub depth_signed_error_mm: f64,
}

/// Per-laser-plane accuracy metrics against the CMM-tracked CBR1 glass surface.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LaserPlaneHealth {
    pub plane_index: u8,
    pub sample_count: usize,
    /// Mean signed plane surface offset (mm).
    pub mean_signed_offset_mm: f64,
    /// Plane surface RMS error (mm).
    pub rms_offset_mm: f64,
    /// Mean signed depth error `z_triangulated - z_glass` (mm).
    pub mean_depth_error_mm: f64,
    /// Depth RMS error (mm).
    pub rms_depth_error_mm: f64,
}

/// Aggregate laser-on-board evaluation across all 7 blue laser sheets.
#[derive(Debug, Clone, PartialEq)]
pub struct LaserBoardEvaluation {
    pub samples: Vec<LaserBoardSample>,
    pub per_plane: Vec<LaserPlaneHealth>,
    pub overall_rms_offset_mm: f64,
    pub overall_rms_depth_mm: f64,
}

// ---------------------------------------------------------------------------
// 1. Dedicated CBR1 Blob Extraction (5 mm & 10 mm dots, 150..550 mm range)
// ---------------------------------------------------------------------------

fn binary_h_open(mask: &[u8], w: usize, h: usize, k: usize) -> Vec<u8> {
    let mut out = vec![0u8; w * h];
    if k == 0 || k > w {
        return out;
    }
    for y in 0..h {
        let row = y * w;
        let mut x = 0;
        while x < w {
            if mask[row + x] == 0 {
                x += 1;
                continue;
            }
            let start = x;
            while x < w && mask[row + x] != 0 {
                x += 1;
            }
            if x - start >= k {
                for xx in start..x {
                    out[row + xx] = 1;
                }
            }
        }
    }
    out
}

fn binary_v_open(mask: &[u8], w: usize, h: usize, k: usize) -> Vec<u8> {
    let mut out = vec![0u8; w * h];
    if k == 0 || k > h {
        return out;
    }
    for x in 0..w {
        let mut y = 0;
        while y < h {
            if mask[y * w + x] == 0 {
                y += 1;
                continue;
            }
            let start = y;
            while y < h && mask[y * w + x] != 0 {
                y += 1;
            }
            if y - start >= k {
                for yy in start..y {
                    out[yy * w + x] = 1;
                }
            }
        }
    }
    out
}

fn strip_vertical_laser_mask(
    mask: &[u8],
    w: usize,
    h: usize,
    max_laser_w: usize,
    min_laser_h: usize,
) -> Vec<u8> {
    let wide = binary_h_open(mask, w, h, max_laser_w);
    let tall = binary_v_open(mask, w, h, min_laser_h);
    let mut clean = vec![0u8; w * h];
    for i in 0..(w * h) {
        if mask[i] != 0 && !(wide[i] == 0 && tall[i] != 0) {
            clean[i] = 1;
        }
    }
    clean
}

/// Estimate initial global segmentation threshold for CBR1 bright dots on a dark background.
pub fn cbr1_global_threshold(gray: &[u8]) -> u8 {
    if gray.is_empty() {
        return 32;
    }
    let mut hist = [0u32; 256];
    let mut n = 0u32;
    for &b in gray.iter().step_by(64) {
        hist[usize::from(b)] += 1;
        n += 1;
    }
    // Use 50th percentile (median background of dark glass board) + 16 DN margin.
    let target = n / 2;
    let mut acc = 0u32;
    let mut bg_med = 20u8;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc >= target {
            bg_med = v as u8;
            break;
        }
    }
    bg_med.saturating_add(16).clamp(24, 170)
}

pub mod precision;

/// Detect bright elliptical CBR1 calibration dots (both 5 mm small dots and 10 mm orientation
/// fiducials up to `28,000 px` area at close range) with laser-stripe immunity, local half-maximum
/// adaptive thresholding, outer dark-surround verification, and saturation tracking.
pub fn detect_cbr1_blobs(gray: &[u8], width: u32, height: u32) -> Vec<Cbr1Blob> {
    detect_observed(gray, width, height, |_, _, _, _| {})
}

fn detect_observed(
    gray: &[u8],
    width: u32,
    height: u32,
    mut observe: impl FnMut(Cbr1Blob, &[(usize, usize)], u8, u8),
) -> Vec<Cbr1Blob> {
    let w = width as usize;
    let h = height as usize;
    if w < 32 || h < 32 || gray.len() < w * h {
        return Vec::new();
    }
    let threshold = cbr1_global_threshold(gray);

    // 2×2 max-pooled coarse pass so full 1920×1200 frames run in < 1.5 ms while supporting huge
    // close-range 10 mm fiducials (`area` up to 8000 half-res = 32,000 full-res pixels).
    let hw = w / 2;
    let hh = h / 2;
    let mut half_mask = vec![0u8; hw * hh];
    for y in 0..hh {
        let r0 = (y * 2) * w;
        let r1 = r0 + w;
        let dst = y * hw;
        for x in 0..hw {
            let x2 = x * 2;
            let m = gray[r0 + x2]
                .max(gray[r0 + x2 + 1])
                .max(gray[r1 + x2])
                .max(gray[r1 + x2 + 1]);
            if m >= threshold {
                half_mask[dst + x] = 1;
            }
        }
    }
    let clean_half = strip_vertical_laser_mask(&half_mask, hw, hh, 6, 14);

    #[derive(Clone, Copy)]
    struct Box2 {
        min_x: usize,
        min_y: usize,
        max_x: usize,
        max_y: usize,
    }

    let mut visited = vec![false; hw * hh];
    let mut stack = Vec::with_capacity(512);
    let mut boxes = Vec::new();
    for y in 0..hh {
        for x in 0..hw {
            let idx = y * hw + x;
            if visited[idx] || clean_half[idx] == 0 {
                continue;
            }
            visited[idx] = true;
            stack.clear();
            stack.push((x, y));
            let mut area = 0u32;
            let (mut min_x, mut max_x, mut min_y, mut max_y) = (x, x, y, y);
            while let Some((cx, cy)) = stack.pop() {
                area += 1;
                min_x = min_x.min(cx);
                max_x = max_x.max(cx);
                min_y = min_y.min(cy);
                max_y = max_y.max(cy);
                for (nx, ny) in [
                    (cx.wrapping_sub(1), cy),
                    (cx + 1, cy),
                    (cx, cy.wrapping_sub(1)),
                    (cx, cy + 1),
                ] {
                    if nx < hw && ny < hh {
                        let nidx = ny * hw + nx;
                        if !visited[nidx] && clean_half[nidx] != 0 {
                            visited[nidx] = true;
                            stack.push((nx, ny));
                        }
                    }
                }
            }
            if (4..=8500).contains(&area) {
                boxes.push(Box2 {
                    min_x,
                    min_y,
                    max_x,
                    max_y,
                });
            }
        }
    }

    if boxes.len() > 256 {
        boxes.select_nth_unstable_by(256, |a, b| {
            let aa = (a.max_x - a.min_x + 1) * (a.max_y - a.min_y + 1);
            let ab = (b.max_x - b.min_x + 1) * (b.max_y - b.min_y + 1);
            ab.cmp(&aa)
        });
        boxes.truncate(256);
    }

    let mut out = Vec::with_capacity(boxes.len());
    let mut pts = Vec::with_capacity(2048);
    let mut best_pts = Vec::with_capacity(2048);

    for cb in boxes {
        let bx0 = cb.min_x * 2;
        let by0 = cb.min_y * 2;
        let bx1 = cb.max_x * 2 + 1;
        let by1 = cb.max_y * 2 + 1;
        let pad = (((bx1 - bx0).max(by1 - by0)) / 3).clamp(8, 28);
        let x0 = bx0.saturating_sub(pad);
        let x1 = (bx1 + pad).min(w - 1);
        let y0 = by0.saturating_sub(pad);
        let y1 = (by1 + pad).min(h - 1);
        let win_w = x1 - x0 + 1;
        let win_h = y1 - y0 + 1;
        if win_w > 280 || win_h > 280 {
            continue;
        }

        // First strip narrow vertical laser lines at the global threshold so a 255-DN laser
        // stripe crossing a dot's local window never inflates `above_med` / `local_thr` above
        // the dot's own body intensity!
        let mut coarse_sub = vec![0u8; win_w * win_h];
        let mut bg_hist = [0u32; 256];
        for ly in 0..win_h {
            let src_row = (y0 + ly) * w + x0;
            let dst_row = ly * win_w;
            for lx in 0..win_w {
                let v = gray[src_row + lx];
                bg_hist[usize::from(v)] += 1;
                if v >= threshold {
                    coarse_sub[dst_row + lx] = 1;
                }
            }
        }
        let clean_coarse = strip_vertical_laser_mask(&coarse_sub, win_w, win_h, 11, 24);
        let mut fg_hist = [0u32; 256];
        let mut above_count = 0u32;
        for ly in 0..win_h {
            let src_row = (y0 + ly) * w + x0;
            let dst_row = ly * win_w;
            for lx in 0..win_w {
                if clean_coarse[dst_row + lx] != 0 {
                    fg_hist[usize::from(gray[src_row + lx])] += 1;
                    above_count += 1;
                }
            }
        }
        let win_pixels = (win_w * win_h) as u32;
        let p15_target = win_pixels / 7;
        let mut acc = 0u32;
        let mut local_bg = 0u8;
        for (v, &c) in bg_hist.iter().enumerate() {
            acc += c;
            if acc > p15_target {
                local_bg = v as u8;
                break;
            }
        }
        let mut local_thr = threshold;
        if above_count >= 12 {
            let half_above = above_count / 2;
            let mut acc_a = 0u32;
            let mut above_med = threshold;
            for (v, &c) in fg_hist.iter().enumerate().skip(usize::from(threshold)) {
                acc_a += c;
                if acc_a > half_above {
                    above_med = v as u8;
                    break;
                }
            }
            let half_max = local_bg.saturating_add(above_med.saturating_sub(local_bg) / 2);
            local_thr = half_max.max(threshold);
        }

        let mut sub_mask = vec![0u8; win_w * win_h];
        for ly in 0..win_h {
            let src_row = (y0 + ly) * w + x0;
            let dst_row = ly * win_w;
            for lx in 0..win_w {
                if gray[src_row + lx] >= local_thr {
                    sub_mask[dst_row + lx] = 1;
                }
            }
        }
        let clean_sub = strip_vertical_laser_mask(&sub_mask, win_w, win_h, 11, 24);
        let mut wvis = vec![false; win_w * win_h];
        best_pts.clear();
        for ly in 0..win_h {
            for lx in 0..win_w {
                let idx = ly * win_w + lx;
                if wvis[idx] || clean_sub[idx] == 0 {
                    continue;
                }
                wvis[idx] = true;
                stack.clear();
                stack.push((lx, ly));
                pts.clear();
                while let Some((px, py)) = stack.pop() {
                    pts.push((x0 + px, y0 + py));
                    if pts.len() > 30_000 {
                        break;
                    }
                    for (nx, ny) in [
                        (px.wrapping_sub(1), py),
                        (px + 1, py),
                        (px, py.wrapping_sub(1)),
                        (px, py + 1),
                    ] {
                        if nx < win_w && ny < win_h {
                            let nidx = ny * win_w + nx;
                            if !wvis[nidx] && clean_sub[nidx] != 0 {
                                wvis[nidx] = true;
                                stack.push((nx, ny));
                            }
                        }
                    }
                }
                if pts.len() > best_pts.len() {
                    std::mem::swap(&mut best_pts, &mut pts);
                }
            }
        }

        if let Some((blob, cap)) = validate_cbr1_component(gray, w, h, &best_pts, local_thr) {
            observe(blob, &best_pts, local_thr, cap);
            out.push(blob);
        }
    }

    // Concentric / overlapping deduplication (largest valid disk wins).
    out.sort_by(|a, b| {
        b.area_px
            .cmp(&a.area_px)
            .then_with(|| b.peak_intensity.cmp(&a.peak_intensity))
    });
    let mut deduped: Vec<Cbr1Blob> = Vec::with_capacity(out.len());
    for cand in out {
        let r_cand = (f64::from(cand.area_px) / std::f64::consts::PI)
            .sqrt()
            .max(2.0);
        let overlaps = deduped.iter().any(|kept| {
            let r_kept = (f64::from(kept.area_px) / std::f64::consts::PI)
                .sqrt()
                .max(2.0);
            let min_dist = r_kept.max(r_cand);
            let du = cand.u - kept.u;
            let dv = cand.v - kept.v;
            du * du + dv * dv <= min_dist * min_dist
        });
        if !overlaps {
            deduped.push(cand);
        }
    }
    deduped
}

/// Keep the accepted component and its identity. With a clipped vertical
/// stripe the covered pixels measure the laser, not the disk brightness.
/// Give every pixel of that disk equal weight, retaining the entire support.
fn crossing_blobs(gray: &[u8], width: u32, height: u32) -> Vec<Cbr1Blob> {
    let mut changes = Vec::new();
    let mut blobs = detect_observed(gray, width, height, |b, pts, _, cap| {
        if cap >= 252 || !(0.02..0.5).contains(&b.saturated_fraction) {
            return;
        }
        let mut bounds = [usize::MAX, 0, usize::MAX, 0];
        let mut sum = [0u64; 2];
        for &(x, y) in pts {
            sum[0] += x as u64;
            sum[1] += y as u64;
            if gray[y * width as usize + x] >= 252 {
                bounds = [bounds[0].min(x), bounds[1].max(x), bounds[2].min(y), bounds[3].max(y)];
            }
        }
        let [left, right, top, bottom] = bounds;
        if bottom - top >= 2 * (right - left + 1) && (bottom - top) as f64 >= b.semi_minor_px {
            changes.push((b, sum.map(|v| v as f64 / pts.len() as f64)));
        }
    });
    for b in &mut blobs {
        if let Some((_, xy)) = changes.iter().find(|(old, _)| old == b) {
            [b.u, b.v] = *xy;
        }
    }
    blobs
}

#[test]
fn saturated_crossing_does_not_shift_disk() {
    let mut gray = vec![20; 96 * 96];
    for y in 0..96i32 {
        for x in 0..96i32 {
            if (x-48).pow(2)+(y-48).pow(2) <= 16*16 {
                gray[(y*96+x) as usize] = if (38..=43).contains(&x) {255} else {120};
            }
        }
    }
    let old = detect_cbr1_blobs(&gray,96,96);
    assert!(old[0].u < 47.8);
    let dots = crossing_blobs(&gray,96,96);
    assert_eq!(dots.len(),1);
    assert!((dots[0].u-48.).abs()<0.1,"{dots:?}");
}

fn validate_cbr1_component(
    gray: &[u8],
    w: usize,
    h: usize,
    pts: &[(usize, usize)],
    threshold: u8,
) -> Option<(Cbr1Blob, u8)> {
    let area = pts.len() as u32;
    if !(20..=28_000).contains(&area) {
        return None;
    }

    let mut min_x = usize::MAX;
    let mut max_x = 0usize;
    let mut min_y = usize::MAX;
    let mut max_y = 0usize;
    let mut peak = 0u8;
    let mut sat_252 = 0u32;
    let mut hist = [0u32; 256];

    for &(px, py) in pts {
        min_x = min_x.min(px);
        max_x = max_x.max(px);
        min_y = min_y.min(py);
        max_y = max_y.max(py);
        let val = gray[py * w + px];
        if val > peak {
            peak = val;
        }
        if val >= 252 {
            sat_252 += 1;
        }
        hist[usize::from(val)] += 1;
    }

    // Reject partial border-clipped disks so edge-cut centroids never bias calibration.
    if min_x <= 1 || max_x + 2 >= w || min_y <= 1 || max_y + 2 >= h {
        return None;
    }

    let half_area = area / 2;
    let mut acc = 0u32;
    let mut med_val = threshold;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc > half_area {
            med_val = v as u8;
            break;
        }
    }

    // Historical cap limits, but does not eliminate, the pull of a clipped stripe.
    let weight_cap = med_val.saturating_add(12).max(threshold.saturating_add(20));
    let mut sum_w = 0.0f64;
    let mut sum_wx = 0.0f64;
    let mut sum_wy = 0.0f64;
    for &(px, py) in pts {
        let val = gray[py * w + px].min(weight_cap);
        let weight = f64::from(val.saturating_sub(threshold)) + 1.0;
        sum_w += weight;
        sum_wx += weight * px as f64;
        sum_wy += weight * py as f64;
    }
    if sum_w <= 0.0 {
        return None;
    }
    let u = sum_wx / sum_w;
    let v = sum_wy / sum_w;

    let inv_n = 1.0 / f64::from(area);
    let mut mu20 = 0.0f64;
    let mut mu02 = 0.0f64;
    let mut mu11 = 0.0f64;
    for &(px, py) in pts {
        let dx = px as f64 - u;
        let dy = py as f64 - v;
        mu20 += dx * dx;
        mu02 += dy * dy;
        mu11 += dx * dy;
    }
    mu20 *= inv_n;
    mu02 *= inv_n;
    mu11 *= inv_n;

    let tr = mu20 + mu02;
    let det = ((mu20 - mu02).powi(2) + 4.0 * mu11 * mu11).max(0.0).sqrt();
    let a = 2.0 * (0.5 * (tr + det)).max(0.25).sqrt();
    let b = 2.0 * (0.5 * (tr - det)).max(0.25).sqrt();
    let aspect = (b / a).clamp(0.0, 1.0);
    if aspect < 0.30 {
        return None;
    }
    let solidity = f64::from(area) / (std::f64::consts::PI * a * b);
    if !(0.74..=1.24).contains(&solidity) {
        return None;
    }

    // Outer dark glass surround check (16 samples on `1.38 * ellipse + 1.5 px`).
    let theta = 0.5 * (2.0 * mu11).atan2(mu20 - mu02);
    let (st, ct) = theta.sin_cos();
    let ra = a * 1.38 + 1.5;
    let rb = b * 1.38 + 1.5;
    let mut ring_vals = [0u8; 16];
    let mut rcnt = 0usize;
    let mut dcnt = 0usize;
    for k in 0..16 {
        let ang = (k as f64) * (std::f64::consts::TAU / 16.0);
        let (sa, ca) = ang.sin_cos();
        let lx = ra * ca;
        let ly = rb * sa;
        let sx = (u + lx * ct - ly * st).round() as isize;
        let sy = (v + lx * st + ly * ct).round() as isize;
        if sx >= 0 && sx < w as isize && sy >= 0 && sy < h as isize {
            let s = gray[sy as usize * w + sx as usize];
            ring_vals[rcnt] = s;
            rcnt += 1;
            if s < threshold && med_val.saturating_sub(s) >= 10 {
                dcnt += 1;
            }
        }
    }
    if rcnt < 12 || dcnt * 4 < rcnt * 3 {
        return None;
    }
    ring_vals[..rcnt].sort_unstable();
    let ring_med = ring_vals[rcnt / 2];
    if med_val.saturating_sub(ring_med) < 12 || peak.saturating_sub(ring_med) < 18 {
        return None;
    }

    Some((
        Cbr1Blob {
            u,
            v,
            area_px: area,
            peak_intensity: peak,
            saturated_fraction: sat_252 as f32 / area as f32,
            circularity: aspect,
            semi_major_px: a,
            semi_minor_px: b,
        },
        weight_cap,
    ))
}

// ---------------------------------------------------------------------------
// 2. Projective Homography (Hartley-Normalized DLT + Gauss-Newton Polish)
// ---------------------------------------------------------------------------

/// Solve an `N × N` (`N <= 8`) linear system `A * x = b` via Gaussian elimination with partial pivoting.
fn solve_linear_8(n: usize, a: &mut [[f64; 8]; 8], b: &mut [f64; 8]) -> Option<[f64; 8]> {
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
            let factor = a[r][col] * inv_diag;
            if factor == 0.0 {
                continue;
            }
            for c in col..n {
                a[r][c] -= factor * a[col][c];
            }
            b[r] -= factor * b[col];
        }
    }
    let mut x = [0.0f64; 8];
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

#[inline]
fn apply_homography(h: &[[f64; 3]; 3], p: [f64; 2]) -> Option<[f64; 2]> {
    let w = h[2][0] * p[0] + h[2][1] * p[1] + h[2][2];
    if !w.is_finite() || w.abs() < 1e-9 {
        return None;
    }
    let inv_w = 1.0 / w;
    Some([
        (h[0][0] * p[0] + h[0][1] * p[1] + h[0][2]) * inv_w,
        (h[1][0] * p[0] + h[1][1] * p[1] + h[1][2]) * inv_w,
    ])
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn hartley_normalize(pts: &[[f64; 2]]) -> Option<(Vec<[f64; 2]>, [[f64; 3]; 3], [[f64; 3]; 3])> {
    if pts.is_empty() {
        return None;
    }
    let inv_n = 1.0 / pts.len() as f64;
    let mut cx = 0.0;
    let mut cy = 0.0;
    for p in pts {
        cx += p[0];
        cy += p[1];
    }
    cx *= inv_n;
    cy *= inv_n;
    let mut mean_d = 0.0;
    for p in pts {
        mean_d += (p[0] - cx).hypot(p[1] - cy);
    }
    mean_d *= inv_n;
    if !mean_d.is_finite() || mean_d < 1e-9 {
        return None;
    }
    let s = std::f64::consts::SQRT_2 / mean_d;
    let norm_pts: Vec<[f64; 2]> = pts
        .iter()
        .map(|p| [(p[0] - cx) * s, (p[1] - cy) * s])
        .collect();
    let t = [[s, 0.0, -s * cx], [0.0, s, -s * cy], [0.0, 0.0, 1.0]];
    let t_inv = [[1.0 / s, 0.0, cx], [0.0, 1.0 / s, cy], [0.0, 0.0, 1.0]];
    Some((norm_pts, t, t_inv))
}

/// Fit a 2D projective homography `H` (`dst ≈ H * src`) from `N >= 4` point correspondences using
/// Hartley isotropic normalization + normal equations + 2 Gauss-Newton geometric polish steps.
pub fn fit_homography_2d(src: &[[f64; 2]], dst: &[[f64; 2]]) -> Option<[[f64; 3]; 3]> {
    if src.len() != dst.len() || src.len() < 4 {
        return None;
    }
    let (nsrc, t_src, _) = hartley_normalize(src)?;
    let (ndst, _, t_dst_inv) = hartley_normalize(dst)?;

    let mut ata = [[0.0f64; 8]; 8];
    let mut atb = [0.0f64; 8];

    for (s, d) in nsrc.iter().zip(ndst.iter()) {
        let (u, v) = (s[0], s[1]);
        let (x, y) = (d[0], d[1]);
        let r1 = [u, v, 1.0, 0.0, 0.0, 0.0, -u * x, -v * x];
        let r2 = [0.0, 0.0, 0.0, u, v, 1.0, -u * y, -v * y];
        for i in 0..8 {
            atb[i] += r1[i] * x + r2[i] * y;
            for j in 0..8 {
                ata[i][j] += r1[i] * r1[j] + r2[i] * r2[j];
            }
        }
    }

    let mut hvec = solve_linear_8(8, &mut ata, &mut atb)?;

    // Two Gauss-Newton geometric reprojection polish iterations in normalized space.
    if nsrc.len() > 4 {
        for _ in 0..2 {
            let mut jtj = [[0.0f64; 8]; 8];
            let mut jtr = [0.0f64; 8];
            let mut ok = true;
            for (s, d) in nsrc.iter().zip(ndst.iter()) {
                let (u, v) = (s[0], s[1]);
                let num_x = hvec[0] * u + hvec[1] * v + hvec[2];
                let num_y = hvec[3] * u + hvec[4] * v + hvec[5];
                let den = hvec[6] * u + hvec[7] * v + 1.0;
                if den.abs() < 1e-6 {
                    ok = false;
                    break;
                }
                let inv_d = 1.0 / den;
                let px = num_x * inv_d;
                let py = num_y * inv_d;
                let rx = d[0] - px;
                let ry = d[1] - py;
                let jx = [
                    u * inv_d,
                    v * inv_d,
                    inv_d,
                    0.0,
                    0.0,
                    0.0,
                    -u * px * inv_d,
                    -v * px * inv_d,
                ];
                let jy = [
                    0.0,
                    0.0,
                    0.0,
                    u * inv_d,
                    v * inv_d,
                    inv_d,
                    -u * py * inv_d,
                    -v * py * inv_d,
                ];
                for i in 0..8 {
                    jtr[i] += jx[i] * rx + jy[i] * ry;
                    for j in 0..8 {
                        jtj[i][j] += jx[i] * jx[j] + jy[i] * jy[j];
                    }
                }
            }
            if !ok {
                break;
            }
            for (i, row) in jtj.iter_mut().enumerate() {
                row[i] += 1e-12;
            }
            let Some(delta) = solve_linear_8(8, &mut jtj, &mut jtr) else {
                break;
            };
            for i in 0..8 {
                hvec[i] += delta[i];
            }
        }
    }

    let h_norm = [
        [hvec[0], hvec[1], hvec[2]],
        [hvec[3], hvec[4], hvec[5]],
        [hvec[6], hvec[7], 1.0],
    ];
    let h = mat3_mul(&t_dst_inv, & mat3_mul(&h_norm, &t_src));
    Some(h)
}

// ---------------------------------------------------------------------------
// 3. Topological 4-Fiducial Constellation + 38-CMM-Dot Homography Indexer
// ---------------------------------------------------------------------------

/// Estimate local 30 mm grid step length in undistorted normalized camera coordinates at `pt_mm`.
fn local_homography_pitch(h: &[[f64; 3]; 3], pt_mm: [f64; 2]) -> Option<f64> {
    let p0 = apply_homography(h, pt_mm)?;
    let px = apply_homography(h, [pt_mm[0] + CBR1_GRID_PITCH_MM, pt_mm[1]])?;
    let py = apply_homography(h, [pt_mm[0], pt_mm[1] + CBR1_GRID_PITCH_MM])?;
    let dx = (px[0] - p0[0]).hypot(px[1] - p0[1]);
    let dy = (py[0] - p0[0]).hypot(py[1] - p0[1]);
    let step = 0.5 * (dx + dy);
    (step.is_finite() && step > 1e-5 && step < 0.8).then_some(step)
}

/// Match CMM small dots `0..38` to candidate blobs via mutual 1-to-1 nearest neighbors under `H`.
fn match_cmm_dots_under_homography(
    h: &[[f64; 3]; 3],
    board: &CalibrationBoard,
    cand_xy: &[[f64; 2]],
    cand_is_small: &[bool],
    exclude_large: &[usize; 4],
    pitch_tol_frac: f64,
) -> Vec<(usize, usize)> {
    let n_dots = board.points_mm.len();
    let mut dot_best_blob: Vec<Option<(usize, f64)>> = vec![None; n_dots];

    for (dot_idx, &pt_mm) in board.points_mm.iter().enumerate() {
        let Some(pred) = apply_homography(h, pt_mm) else {
            continue;
        };
        let Some(pitch) = local_homography_pitch(h, pt_mm) else {
            continue;
        };
        let max_d = pitch * pitch_tol_frac;
        let max_d2 = max_d * max_d;
        let mut best: Option<(usize, f64)> = None;
        for (b_idx, &bxy) in cand_xy.iter().enumerate() {
            if !cand_is_small[b_idx] || exclude_large.contains(&b_idx) {
                continue;
            }
            let d2 = (bxy[0] - pred[0]).powi(2) + (bxy[1] - pred[1]).powi(2);
            if d2 <= max_d2 && best.is_none_or(|(_, bd2)| d2 < bd2) {
                best = Some((b_idx, d2));
            }
        }
        dot_best_blob[dot_idx] = best;
    }

    // Enforce mutual 1-to-1 uniqueness: if two CMM slots claim the same blob, keep only the closer.
    let mut blob_best_dot: Vec<Option<(usize, f64)>> = vec![None; cand_xy.len()];
    for (dot_idx, slot) in dot_best_blob.iter().enumerate() {
        if let Some((b_idx, d2)) = *slot
            && blob_best_dot[b_idx].is_none_or(|(_, bd2)| d2 < bd2)
        {
            blob_best_dot[b_idx] = Some((dot_idx, d2));
        }
    }

    let mut matches = Vec::new();
    for (dot_idx, slot) in dot_best_blob.iter().enumerate() {
        if let Some((b_idx, _)) = *slot
            && blob_best_dot[b_idx].is_some_and(|(best_dot, _)| best_dot == dot_idx)
        {
            matches.push((dot_idx, b_idx));
        }
    }
    matches
}

/// Detect and topologically index the CBR1 38-dot CMM grid in a single camera frame.
///
/// If `flip_x` is true (e.g. Raptor unrectified blue-laser streams), blob coordinates are
/// mirrored horizontally (`u_cal = (k.width - 1) - u_raw`) before undistortion and homography
/// solving, while preserving `raw_uv` for direct UI rendering.
pub fn detect_cbr1_single_camera(
    gray: &[u8],
    width: u32,
    height: u32,
    flip_x: bool,
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    board: &CalibrationBoard,
) -> SingleCameraCbr1Detection {
    let all_blobs = detect_cbr1_blobs(gray, width, height);
    detect_cbr1_from_blobs(all_blobs, flip_x, k, d, board)
}

/// Run topological CBR1 constellation + homography indexing on pre-extracted [`Cbr1Blob`]s.
pub fn detect_cbr1_from_blobs(
    all_blobs: Vec<Cbr1Blob>,
    flip_x: bool,
    k: &CameraIntrinsics,
    d: &BrownDistortion,
    board: &CalibrationBoard,
) -> SingleCameraCbr1Detection {
    let empty = |blobs: Vec<Cbr1Blob>| SingleCameraCbr1Detection {
        all_blobs: blobs,
        large_fiducials_raw_uv: None,
        large_fiducials_cal_uv: None,
        indexed_dots: Vec::new(),
        homography_rms_px: f64::INFINITY,
        clipped_dot_fraction: 0.0,
    };

    if all_blobs.len() < 12 || board.points_mm.len() != 38 {
        return empty(all_blobs);
    }

    let map_u = |u: f64| -> f64 {
        if flip_x {
            (k.width.saturating_sub(1) as f64) - u
        } else {
            u
        }
    };

    let cal_uvs: Vec<[f64; 2]> = all_blobs.iter().map(|b| [map_u(b.u), b.v]).collect();
    let und_xys: Vec<[f64; 2]> = cal_uvs
        .iter()
        .map(|uv| {
            let r = undistort_pixel(uv[0], uv[1], k, d);
            [r[0], r[1]]
        })
        .collect();

    // Compute local relative area ratio for each blob against its 7 nearest spatial neighbors.
    // On the CBR1 grid, every 10 mm fiducial has at least 5 small 5 mm dots among its 7 nearest
    // neighbors, so the 45th-percentile neighbor area is always a local small dot at the same
    // board depth/tilt — making the 4× area separation invariant to steep board tilt!
    let n = all_blobs.len();
    let mut local_small_area = vec![0.0f64; n];
    let mut area_ratios = vec![1.0f64; n];
    let mut dists: Vec<(f64, u32)> = Vec::with_capacity(n);

    for i in 0..n {
        dists.clear();
        for j in 0..n {
            if i == j {
                continue;
            }
            let d2 =
                (und_xys[i][0] - und_xys[j][0]).powi(2) + (und_xys[i][1] - und_xys[j][1]).powi(2);
            dists.push((d2, all_blobs[j].area_px));
        }
        dists.sort_by(|a, b| a.0.total_cmp(&b.0));
        let k_nn = dists.len().min(11);
        let mut nn_areas: Vec<u32> = dists[..k_nn].iter().map(|&(_, a)| a).collect();
        nn_areas.sort_unstable();
        // Pigeonhole guarantee: there are only 4 large fiducials on the entire board, so among
        // `k_nn = 11` nearest neighbors at most 4 sit at the top of `nn_areas` (indices 7..=10).
        // Choosing `k_nn - 5` (index 6) is guaranteed to land on a real 5 mm dot even for dot #21
        // surrounded by all 4 large fiducials, while also tolerating up to 6 tiny laser fragments
        // at the bottom of `nn_areas` without poisoning `area_ratios`!
        let ref_idx = if k_nn > 5 { k_nn - 5 } else { k_nn / 2 };
        let ref_area = f64::from(nn_areas[ref_idx].max(1));
        local_small_area[i] = ref_area;
        area_ratios[i] = f64::from(all_blobs[i].area_px) / ref_area;
    }

    // Candidate large 10 mm fiducials (`nominal ratio = 4.0`, accept `1.95..=8.5`, cap top 12).
    let mut large_cands: Vec<usize> = (0..n)
        .filter(|&i| (1.95..=8.5).contains(&area_ratios[i]))
        .collect();
    large_cands.sort_by(|&a, &b| {
        let da = (area_ratios[a] - 4.0).abs();
        let db = (area_ratios[b] - 4.0).abs();
        da.total_cmp(&db)
    });
    large_cands.truncate(12);

    if large_cands.len() < 4 {
        return empty(all_blobs);
    }

    let cand_is_small: Vec<bool> = (0..n)
        .map(|i| (0.35..=2.05).contains(&area_ratios[i]))
        .collect();

    // Search all ordered 4-tuples `(A, B, C, D)` among `large_cands` using the affine vector
    // identity `C - D ≈ 2 * (A - B)` + midpoint small-dot `#21 = (90,90)` check + exact 4-point
    // projective homography verification over all 38 CMM dots.
    let mut best_constellation: Option<([usize; 4], [[f64; 3]; 3], Vec<(usize, usize)>)> = None;

    for &ia in &large_cands {
        let pa = und_xys[ia];
        for &ib in &large_cands {
            if ib == ia {
                continue;
            }
            let pb = und_xys[ib];
            let v_ab = [pa[0] - pb[0], pa[1] - pb[1]];
            let len_ab = v_ab[0].hypot(v_ab[1]);
            if len_ab < 1e-4 || len_ab > 0.6 {
                continue;
            }

            for &id in &large_cands {
                if id == ia || id == ib {
                    continue;
                }
                let pd = und_xys[id];
                let v_db = [pd[0] - pb[0], pd[1] - pb[1]];
                let len_db = v_db[0].hypot(v_db[1]);
                if len_db < 0.35 * len_ab || len_db > 2.85 * len_ab {
                    continue;
                }
                let cos_ab_db = (v_ab[0] * v_db[0] + v_ab[1] * v_db[1]) / (len_ab * len_db);
                if cos_ab_db.abs() > 0.78 {
                    continue;
                }

                for &ic in &large_cands {
                    if ic == ia || ic == ib || ic == id {
                        continue;
                    }
                    let pc = und_xys[ic];
                    let v_dc = [pc[0] - pd[0], pc[1] - pd[1]];
                    let len_dc = v_dc[0].hypot(v_dc[1]);
                    let ratio_dc_ab = len_dc / len_ab;
                    if !(1.28..=2.95).contains(&ratio_dc_ab) {
                        continue;
                    }
                    let cos_parallel = (v_ab[0] * v_dc[0] + v_ab[1] * v_dc[1]) / (len_ab * len_dc);
                    if cos_parallel < 0.82 {
                        continue;
                    }

                    // Midpoint between C=(60,90) and D=(120,90) is CMM small dot #21 at (90,90):
                    // verify a small blob exists near `0.5 * (pc + pd)`.
                    let mid_cd = [0.5 * (pc[0] + pd[0]), 0.5 * (pc[1] + pd[1])];
                    let tol_mid2 = (0.35 * len_ab).powi(2);
                    let has_mid_dot = (0..n).any(|m| {
                        cand_is_small[m]
                            && m != ia
                            && m != ib
                            && m != ic
                            && m != id
                            && (und_xys[m][0] - mid_cd[0]).powi(2)
                                + (und_xys[m][1] - mid_cd[1]).powi(2)
                                <= tol_mid2
                    });
                    if !has_mid_dot {
                        continue;
                    }

                    let quad = [ia, ib, ic, id];
                    let dst_quad = [pa, pb, pc, pd];
                    let Some(h_init) = fit_homography_2d(&CBR1_LARGE_FIDUCIALS_MM, &dst_quad) else {
                        continue;
                    };
                    let matches = match_cmm_dots_under_homography(
                        &h_init,
                        board,
                        &und_xys,
                        &cand_is_small,
                        &quad,
                        0.26,
                    );
                    if matches.len() < 8 {
                        continue;
                    }
                    if best_constellation
                        .as_ref()
                        .is_none_or(|(_, _, bm)| matches.len() > bm.len())
                    {
                        best_constellation = Some((quad, h_init, matches));
                    }
                }
            }
        }
    }

    let Some((quad, mut h_cur, mut matches)) = best_constellation else {
        return empty(all_blobs);
    };

    // Two rounds of pure-CMM-dot homography refinement (excluding the 4 unmeasured nominal
    // large fiducials so 0.4 mm screen-printing tolerances on large dots never bias H!).
    for &tol_frac in &[0.18, 0.13] {
        let src_pts: Vec<[f64; 2]> = matches
            .iter()
            .map(|&(d_idx, _)| board.points_mm[d_idx])
            .collect();
        let dst_pts: Vec<[f64; 2]> = matches.iter().map(|&(_, b_idx)| und_xys[b_idx]).collect();
        let Some(h_ref) = fit_homography_2d(&src_pts, &dst_pts) else {
            break;
        };
        let refined_matches = match_cmm_dots_under_homography(
            &h_ref,
            board,
            &und_xys,
            &cand_is_small,
            &quad,
            tol_frac,
        );
        if refined_matches.len() < 8 {
            break;
        }
        h_cur = h_ref;
        matches = refined_matches;
    }

    // Final homography refit on locked CMM dot set & compute pixel RMS residual.
    let src_pts: Vec<[f64; 2]> = matches
        .iter()
        .map(|&(d_idx, _)| board.points_mm[d_idx])
        .collect();
    let dst_pts: Vec<[f64; 2]> = matches.iter().map(|&(_, b_idx)| und_xys[b_idx]).collect();
    if let Some(h_final) = fit_homography_2d(&src_pts, &dst_pts) {
        h_cur = h_final;
    }

    let focal_avg = 0.5 * (k.fx + k.fy);
    let mut err_sq_sum = 0.0f64;
    let mut clipped_count = 0usize;
    let mut indexed_dots = Vec::with_capacity(matches.len());

    for &(dot_idx, b_idx) in &matches {
        let Some(pred_xy) = apply_homography(&h_cur, board.points_mm[dot_idx]) else {
            return empty(all_blobs);
        };
        let dx_px = (und_xys[b_idx][0] - pred_xy[0]) * focal_avg;
        let dy_px = (und_xys[b_idx][1] - pred_xy[1]) * focal_avg;
        err_sq_sum += dx_px * dx_px + dy_px * dy_px;

        let blob = &all_blobs[b_idx];
        if blob.saturated_fraction > 0.25 {
            clipped_count += 1;
        }
        indexed_dots.push(IndexedCbr1Dot {
            dot_index: dot_idx,
            board_mm: board.points_mm[dot_idx],
            raw_uv: [blob.u, blob.v],
            cal_uv: cal_uvs[b_idx],
            undistorted_xy: und_xys[b_idx],
            area_px: blob.area_px,
            peak_intensity: blob.peak_intensity,
            saturated_fraction: blob.saturated_fraction,
        });
    }

    let homography_rms_px = (err_sq_sum / indexed_dots.len() as f64).sqrt();
    if indexed_dots.len() < 8 || !homography_rms_px.is_finite() || homography_rms_px > 2.8 {
        return empty(all_blobs);
    }

    indexed_dots.sort_unstable_by_key(|d| d.dot_index);
    let large_raw = quad.map(|i| [all_blobs[i].u, all_blobs[i].v]);
    let large_cal = quad.map(|i| cal_uvs[i]);
    let clipped_dot_fraction = clipped_count as f32 / indexed_dots.len() as f32;

    SingleCameraCbr1Detection {
        all_blobs,
        large_fiducials_raw_uv: Some(large_raw),
        large_fiducials_cal_uv: Some(large_cal),
        indexed_dots,
        homography_rms_px,
        clipped_dot_fraction,
    }
}

// ---------------------------------------------------------------------------
// 4. Exact Planar-to-3D Rigid Alignment (Closed-Form 3×2 Polar Decomposition)
// ---------------------------------------------------------------------------

/// Align planar CMM board points `board_xy_mm` (`Z = 0`) to 3D camera points `cam_pts_mm` (`R^3`),
/// returning `(T_cam_board, best_fit_scale)` with guaranteed `R ∈ SO(3)` (`det(R) = +1`).
///
/// Because `Z_board = 0`, standard 3×3 Kabsch SVD has a zero singular value (`σ_3 = 0`) whose
/// sign handling is prone to numerical reflection jitter; using the exact closed-form `2 × 2`
/// symmetric polar decomposition `R_2 = C * (C^T C)^{-1/2}` followed by `r_z = r_x × r_y`
/// eliminates the null-space singularity completely.
pub fn align_planar_board_to_3d(
    board_xy_mm: &[[f64; 2]],
    cam_pts_mm: &[[f64; 3]],
) -> Option<(RigidTransform, f64)> {
    let n = board_xy_mm.len();
    if n < 3 || cam_pts_mm.len() != n {
        return None;
    }
    let inv_n = 1.0 / n as f64;
    let mut b_mean = [0.0f64; 2];
    let mut p_mean = [0.0f64; 3];
    for (b, p) in board_xy_mm.iter().zip(cam_pts_mm.iter()) {
        b_mean[0] += b[0];
        b_mean[1] += b[1];
        p_mean[0] += p[0];
        p_mean[1] += p[1];
        p_mean[2] += p[2];
    }
    b_mean[0] *= inv_n;
    b_mean[1] *= inv_n;
    p_mean[0] *= inv_n;
    p_mean[1] *= inv_n;
    p_mean[2] *= inv_n;

    // 3×2 cross-covariance columns `cx` and `cy` + board variance `var_b`.
    let mut cx = [0.0f64; 3];
    let mut cy = [0.0f64; 3];
    let mut var_b = 0.0f64;
    for (b, p) in board_xy_mm.iter().zip(cam_pts_mm.iter()) {
        let bx = b[0] - b_mean[0];
        let by = b[1] - b_mean[1];
        let px = p[0] - p_mean[0];
        let py = p[1] - p_mean[1];
        let pz = p[2] - p_mean[2];
        var_b += bx * bx + by * by;
        cx[0] += bx * px;
        cx[1] += bx * py;
        cx[2] += bx * pz;
        cy[0] += by * px;
        cy[1] += by * py;
        cy[2] += by * pz;
    }
    if var_b < 1e-6 {
        return None;
    }

    // 2×2 symmetric positive-definite Gram matrix `M = C^T C = [[m00, m01], [m01, m11]]`.
    let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let m00 = dot3(cx, cx);
    let m01 = dot3(cx, cy);
    let m11 = dot3(cy, cy);

    let tr = m00 + m11;
    let diff = m00 - m11;
    let disc = (diff * diff + 4.0 * m01 * m01).max(0.0).sqrt();
    let l1 = 0.5 * (tr + disc);
    let l2 = 0.5 * (tr - disc);
    if !l1.is_finite() || !l2.is_finite() || l2 <= 1e-12 {
        return None;
    }

    // Analytic 2×2 eigendecomposition `M = Q * diag(l1, l2) * Q^T` -> `M^{-1/2} = Q * diag(l1^{-1/2}, l2^{-1/2}) * Q^T`.
    let theta = 0.5 * (2.0 * m01).atan2(diff);
    let (s, c) = theta.sin_cos();
    let s1 = 1.0 / l1.sqrt();
    let s2 = 1.0 / l2.sqrt();
    let inv_sqrt_00 = c * c * s1 + s * s * s2;
    let inv_sqrt_01 = c * s * (s1 - s2);
    let inv_sqrt_11 = s * s * s1 + c * c * s2;

    let rx = [
        cx[0] * inv_sqrt_00 + cy[0] * inv_sqrt_01,
        cx[1] * inv_sqrt_00 + cy[1] * inv_sqrt_01,
        cx[2] * inv_sqrt_00 + cy[2] * inv_sqrt_01,
    ];
    let ry = [
        cx[0] * inv_sqrt_01 + cy[0] * inv_sqrt_11,
        cx[1] * inv_sqrt_01 + cy[1] * inv_sqrt_11,
        cx[2] * inv_sqrt_01 + cy[2] * inv_sqrt_11,
    ];
    let rz = [
        rx[1] * ry[2] - rx[2] * ry[1],
        rx[2] * ry[0] - rx[0] * ry[2],
        rx[0] * ry[1] - rx[1] * ry[0],
    ];

    let rotation = [
        [rx[0], ry[0], rz[0]],
        [rx[1], ry[1], rz[1]],
        [rx[2], ry[2], rz[2]],
    ];
    let translation = [
        p_mean[0] - (rotation[0][0] * b_mean[0] + rotation[0][1] * b_mean[1]),
        p_mean[1] - (rotation[1][0] * b_mean[0] + rotation[1][1] * b_mean[1]),
        p_mean[2] - (rotation[2][0] * b_mean[0] + rotation[2][1] * b_mean[1]),
    ];

    // Optimal isotropic similarity scale `s = tr((C^T C)^{1/2}) / var_b`.
    let scale = (l1.sqrt() + l2.sqrt()) / var_b;

    Some((
        RigidTransform {
            rotation,
            translation,
        },
        scale,
    ))
}

// ---------------------------------------------------------------------------
// 5. Stereo CBR1 Frame Evaluation & Blue-Laser Plane Health Check
// ---------------------------------------------------------------------------

/// Optical baseline midpoint and scanner axes in the original QR board frame.
/// Display only: never feeds observations or the calibration solver.
pub fn scanner_in_board(cal: &ScannerCalibration, board_to_ir1: &RigidTransform) -> RigidTransform {
    let mid = cal.ir1_to_ir2.inverse().translation.map(|v| v * 0.5);
    let (x, y, z) = scanner_optical_axes_in_ir1(cal);
    let inverse = board_to_ir1.inverse();
    RigidTransform {
        translation: inverse.transform_point(mid),
        rotation: inverse.rotation.map(|row| {
            [x, y, z].map(|axis| row[0] * axis[0] + row[1] * axis[1] + row[2] * axis[2])
        }),
    }
}

/// Compute scanner optical forward unit axis and horizontal/vertical lateral axes in the `IR1` frame.
fn scanner_optical_axes_in_ir1(cal: &ScannerCalibration) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let o2 = cal.ir1_to_ir2.inverse().translation;
    let bx_len = o2[0].hypot(o2[2]);
    if !bx_len.is_finite() || bx_len < 1e-6 {
        return ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    }
    let sign = if o2[0] < 0.0 { -1.0 } else { 1.0 };
    let bx = [(o2[0] / bx_len) * sign, 0.0, (o2[2] / bx_len) * sign];
    let by = [0.0, 1.0, 0.0];
    let bz = [-bx[2], 0.0, bx[0]];
    (bx, by, bz)
}

/// Evaluate a stereo frame pair `(cam1_gray, cam2_gray)` against the CBR1 board and active
/// [`ScannerCalibration`], honoring `cal.frame_mapping` (`swap_cameras` & `flip_x`).
pub fn evaluate_cbr1_stereo_frame(
    cam1_gray: &[u8],
    cam2_gray: &[u8],
    width: u32,
    height: u32,
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
) -> StereoCbr1Evaluation {
    evaluate_frame(cam1_gray, cam2_gray, width, height, cal, board, detect_cbr1_blobs)
}

/// New captures only. Historical archives must retain their original centroids.
pub fn evaluate_cbr1_stereo_frame_v2(
    cam1_gray: &[u8], cam2_gray: &[u8], width: u32, height: u32,
    cal: &ScannerCalibration, board: &CalibrationBoard,
) -> StereoCbr1Evaluation {
    evaluate_frame(cam1_gray, cam2_gray, width, height, cal, board, crossing_blobs)
}

fn evaluate_frame(
    cam1_gray: &[u8], cam2_gray: &[u8], width: u32, height: u32,
    cal: &ScannerCalibration, board: &CalibrationBoard,
    detect: fn(&[u8], u32, u32) -> Vec<Cbr1Blob>,
) -> StereoCbr1Evaluation {
    let (ir1_gray, ir2_gray) = if cal.frame_mapping.swap_cameras {
        (cam2_gray, cam1_gray)
    } else {
        (cam1_gray, cam2_gray)
    };
    let flip_x = cal.frame_mapping.flip_x;

    let ir1 = detect_cbr1_from_blobs(
        detect(ir1_gray, width, height),
        flip_x,
        &cal.ir1_intrinsics,
        &cal.ir1_distortion,
        board,
    );
    let ir2 = detect_cbr1_from_blobs(
        detect(ir2_gray, width, height),
        flip_x,
        &cal.ir2_intrinsics,
        &cal.ir2_distortion,
        board,
    );

    evaluate_cbr1_stereo_detections(ir1, ir2, cal)
}

/// Evaluate pre-detected `IR1` and `IR2` single-camera CBR1 detections into 3D CMM metrology.
pub fn evaluate_cbr1_stereo_detections(
    ir1: SingleCameraCbr1Detection,
    ir2: SingleCameraCbr1Detection,
    cal: &ScannerCalibration,
) -> StereoCbr1Evaluation {
    let mut stereo_dots = Vec::new();
    let mut i1 = 0usize;
    let mut i2 = 0usize;

    while i1 < ir1.indexed_dots.len() && i2 < ir2.indexed_dots.len() {
        let d1 = &ir1.indexed_dots[i1];
        let d2 = &ir2.indexed_dots[i2];
        if d1.dot_index < d2.dot_index {
            i1 += 1;
            continue;
        }
        if d2.dot_index < d1.dot_index {
            i2 += 1;
            continue;
        }
        let r1 = [d1.undistorted_xy[0], d1.undistorted_xy[1], 1.0];
        let r2 = [d2.undistorted_xy[0], d2.undistorted_xy[1], 1.0];
        if let Some((pt_ir1, skew_mm)) = triangulate_stereo_rays(r1, r2, &cal.ir1_to_ir2)
            && (70.0..=850.0).contains(&pt_ir1[2])
            && let Some((u1_p, v1_p)) =
                project_point(pt_ir1, &cal.ir1_intrinsics, &cal.ir1_distortion)
            && let Some((u2_p, v2_p)) = project_point(
                cal.ir1_to_ir2.transform_point(pt_ir1),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            )
        {
            let e1 = (u1_p - d1.cal_uv[0]).hypot(v1_p - d1.cal_uv[1]);
            let e2 = (u2_p - d2.cal_uv[0]).hypot(v2_p - d2.cal_uv[1]);
            let (cam1_raw_uv, cam2_raw_uv) = if cal.frame_mapping.swap_cameras {
                (d2.raw_uv, d1.raw_uv)
            } else {
                (d1.raw_uv, d2.raw_uv)
            };
            stereo_dots.push(StereoIndexedCbr1Dot {
                dot_index: d1.dot_index,
                board_mm: d1.board_mm,
                cam1_raw_uv,
                cam2_raw_uv,
                ir1_cal_uv: d1.cal_uv,
                ir2_cal_uv: d2.cal_uv,
                ir1_ray: r1,
                ir2_ray: r2,
                stereo_ir1_mm: pt_ir1,
                ray_skew_mm: skew_mm,
                stereo_reproj_px: [e1, e2],
                cmm_error_3d_mm: 0.0,
            });
        }
        i1 += 1;
        i2 += 1;
    }

    if stereo_dots.len() < 6 {
        return StereoCbr1Evaluation {
            ir1,
            ir2,
            stereo_dots,
            board_to_ir1: None,
            cmm_rms_3d_mm: f64::INFINITY,
            cmm_max_3d_mm: f64::INFINITY,
            scale_factor: 1.0,
            scale_error_180mm_mm: f64::NAN,
            stereo_reproj_rms_px: f64::INFINITY,
            model_reproj_rms_px: f64::INFINITY,
            max_ray_skew_mm: f64::INFINITY,
            board_distance_mm: 0.0,
            board_tilt_deg: 0.0,
            board_tilt_xy_deg: [0.0, 0.0],
        };
    }

    let board_xy: Vec<[f64; 2]> = stereo_dots.iter().map(|d| d.board_mm).collect();
    let cam_pts: Vec<[f64; 3]> = stereo_dots.iter().map(|d| d.stereo_ir1_mm).collect();
    let Some((pose, scale_factor)) = align_planar_board_to_3d(&board_xy, &cam_pts) else {
        return StereoCbr1Evaluation {
            ir1,
            ir2,
            stereo_dots,
            board_to_ir1: None,
            cmm_rms_3d_mm: f64::INFINITY,
            cmm_max_3d_mm: f64::INFINITY,
            scale_factor: 1.0,
            scale_error_180mm_mm: f64::NAN,
            stereo_reproj_rms_px: f64::INFINITY,
            model_reproj_rms_px: f64::INFINITY,
            max_ray_skew_mm: f64::INFINITY,
            board_distance_mm: 0.0,
            board_tilt_deg: 0.0,
            board_tilt_xy_deg: [0.0, 0.0],
        };
    };

    let mut sum_cmm2 = 0.0f64;
    let mut max_cmm = 0.0f64;
    let mut sum_stereo_reproj2 = 0.0f64;
    let mut sum_model_reproj2 = 0.0f64;
    let mut max_skew = 0.0f64;
    let mut mean_pt = [0.0f64; 3];

    for dot in &mut stereo_dots {
        let model_ir1 = pose.transform_point([dot.board_mm[0], dot.board_mm[1], 0.0]);
        let dx = dot.stereo_ir1_mm[0] - model_ir1[0];
        let dy = dot.stereo_ir1_mm[1] - model_ir1[1];
        let dz = dot.stereo_ir1_mm[2] - model_ir1[2];
        let err3 = (dx * dx + dy * dy + dz * dz).sqrt();
        dot.cmm_error_3d_mm = err3;
        sum_cmm2 += err3 * err3;
        max_cmm = max_cmm.max(err3);
        max_skew = max_skew.max(dot.ray_skew_mm);
        sum_stereo_reproj2 +=
            dot.stereo_reproj_px[0].powi(2) + dot.stereo_reproj_px[1].powi(2);

        if let Some((u1, v1)) = project_point(model_ir1, &cal.ir1_intrinsics, &cal.ir1_distortion) {
            sum_model_reproj2 += (u1 - dot.ir1_cal_uv[0]).powi(2) + (v1 - dot.ir1_cal_uv[1]).powi(2);
        }
        if let Some((u2, v2)) = project_point(
            cal.ir1_to_ir2.transform_point(model_ir1),
            &cal.ir2_intrinsics,
            &cal.ir2_distortion,
        ) {
            sum_model_reproj2 += (u2 - dot.ir2_cal_uv[0]).powi(2) + (v2 - dot.ir2_cal_uv[1]).powi(2);
        }

        mean_pt[0] += dot.stereo_ir1_mm[0];
        mean_pt[1] += dot.stereo_ir1_mm[1];
        mean_pt[2] += dot.stereo_ir1_mm[2];
    }

    let n = stereo_dots.len() as f64;
    mean_pt[0] /= n;
    mean_pt[1] /= n;
    mean_pt[2] /= n;

    let cmm_rms_3d_mm = (sum_cmm2 / n).sqrt();
    let stereo_reproj_rms_px = (sum_stereo_reproj2 / (2.0 * n)).sqrt();
    let model_reproj_rms_px = (sum_model_reproj2 / (2.0 * n)).sqrt();
    let scale_error_180mm_mm = (scale_factor - 1.0) * 180.0;
    let board_distance_mm = cal.scanner_forward_distance_mm(mean_pt);

    // Board normal directed toward the scanner (`n_face · bz < 0` => flip so `n_face · bz > 0`).
    let (bx, by, bz) = scanner_optical_axes_in_ir1(cal);
    let mut n_board = [
        pose.rotation[0][2],
        pose.rotation[1][2],
        pose.rotation[2][2],
    ];
    let dot_bz = n_board[0] * bz[0] + n_board[1] * bz[1] + n_board[2] * bz[2];
    if dot_bz < 0.0 {
        n_board = [-n_board[0], -n_board[1], -n_board[2]];
    }
    let nz = (n_board[0] * bz[0] + n_board[1] * bz[1] + n_board[2] * bz[2]).clamp(-1.0, 1.0);
    let nx = n_board[0] * bx[0] + n_board[1] * bx[1] + n_board[2] * bx[2];
    let ny = n_board[0] * by[0] + n_board[1] * by[1] + n_board[2] * by[2];
    let board_tilt_deg = nz.acos().to_degrees();
    let board_tilt_xy_deg = [nx.atan2(nz).to_degrees(), ny.atan2(nz).to_degrees()];

    StereoCbr1Evaluation {
        ir1,
        ir2,
        stereo_dots,
        board_to_ir1: Some(pose),
        cmm_rms_3d_mm,
        cmm_max_3d_mm: max_cmm,
        scale_factor,
        scale_error_180mm_mm,
        stereo_reproj_rms_px,
        model_reproj_rms_px,
        max_ray_skew_mm: max_skew,
        board_distance_mm,
        board_tilt_deg,
        board_tilt_xy_deg,
    }
}

/// Evaluate signed perpendicular surface distance (mm) of a 3D point in `IR1` to `plane`.
#[inline]
pub fn laser_plane_signed_distance_mm(pt_ir1: [f64; 3], plane: &LaserPlane) -> f64 {
    plane.a * pt_ir1[0]
        + plane.b * pt_ir1[1]
        + plane.c * pt_ir1[2]
        + plane.d
        + plane.cy2 * pt_ir1[1] * pt_ir1[1]
}

#[test]
fn glass_sheet_requires_finite_separated_candidates_in_any_order() {
    let sheet = |id, x: f64| LaserPlane::new(id, 1., 0., 0., -x);
    let pick = |planes: &[LaserPlane]| {
        unique_glass_sheet([0., 0., 200.], planes).map(|(p, _)| p.index)
    };
    for planes in [[sheet(2, 5.), sheet(4, 9.)], [sheet(4, 9.), sheet(2, 5.)]] {
        assert_eq!(pick(&planes), Some(2));
    }
    assert_eq!(pick(&[sheet(2, 5.), sheet(4, 8.99)]), None);
    assert_eq!(pick(&[sheet(2, 5.01)]), None);
    assert_eq!(pick(&[sheet(2, 0.), sheet(4, f64::NAN)]), None);
    assert_eq!(pick(&[]), None);
}

/// CBR1 only: use a known glass hit, never a scene point reconstructed
/// from the candidate itself. Keep capture and bundle checks identical.
pub fn unique_glass_sheet(
    p_glass: [f64; 3],
    planes: &[LaserPlane],
) -> Option<(&LaserPlane, f64)> {
    let mut best: Option<(&LaserPlane, f64)> = None;
    let mut second = f64::INFINITY;
    for plane in planes {
        let d = laser_plane_signed_distance_mm(p_glass, plane);
        if !d.is_finite() {
            return None;
        }
        if let Some((_, previous)) = best {
            if d.abs() >= previous.abs() {
                second = second.min(d.abs());
                continue;
            }
            second = previous.abs();
        }
        best = Some((plane, d));
    }
    let (plane, d) = best?;
    (d.abs() <= 5.0 && second - d.abs() >= 4.0).then_some((plane, d))
}

/// Extract stereo-verified blue-laser points lying on the CMM-localized CBR1 glass surface
/// (`board_to_ir1`) and measure each of the 7 laser sheets' exact physical offset in `mm`.
///
/// Every accepted sample must:
/// 1. Intersect the exact 3D CMM glass plane inside the dot-free dark glass margin
///    (`X ∈ [-8, 188] mm`, `Y ∈ [-8, 158] mm`, and `>= 7.5 mm` from all 42 dot centers so bright
///    white/retro dot borders never contaminate Gray-Gravity laser centroids).
/// 2. Project via `ir1_to_ir2` onto an actual extracted `IR2` laser peak within `<= 2.6 px`
///    (eliminating reflections, background table stripes, and non-board edges).
/// 3. Match a single unambiguous `LaserPlane` within `<= 5.0 mm` (with `>= 4.0 mm` margin to the
///    second-closest sheet).
pub fn evaluate_cbr1_laser_on_board(
    cam1_laser_gray: &[u8],
    cam2_laser_gray: &[u8],
    width: u32,
    height: u32,
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    board_to_ir1: &RigidTransform,
) -> LaserBoardEvaluation {
    evaluate_rows::<2>(
        cam1_laser_gray,
        cam2_laser_gray,
        width,
        height,
        cal,
        board,
        board_to_ir1,
    )
}

/// Offline diagnostic: identical board gates, but sample every primary row.
pub fn evaluate_cbr1_laser_on_board_all_rows(
    cam1_laser_gray: &[u8],
    cam2_laser_gray: &[u8],
    width: u32,
    height: u32,
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    board_to_ir1: &RigidTransform,
) -> LaserBoardEvaluation {
    evaluate_rows::<1>(
        cam1_laser_gray,
        cam2_laser_gray,
        width,
        height,
        cal,
        board,
        board_to_ir1,
    )
}

fn evaluate_rows<const STEP: usize>(
    cam1_laser_gray: &[u8],
    cam2_laser_gray: &[u8],
    width: u32,
    height: u32,
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    board_to_ir1: &RigidTransform,
) -> LaserBoardEvaluation {
    let (ir1_gray, ir2_gray) = if cal.frame_mapping.swap_cameras {
        (cam2_laser_gray, cam1_laser_gray)
    } else {
        (cam1_laser_gray, cam2_laser_gray)
    };
    let rows_ir1 = extract_vertical_stripes_adaptive(ir1_gray, width, height, STEP, 1, 22);
    let rows_ir2 = extract_vertical_stripes_adaptive(ir2_gray, width, height, 1, 1, 22);
    evaluate_cbr1_laser_rows([&rows_ir1, &rows_ir2], height, cal, board, board_to_ir1)
}

/// Board gates for externally refined rows. Supply calibration camera order,
/// but raw sensor coordinates: the horizontal mapping is applied here once.
pub fn evaluate_cbr1_laser_rows(
    [rows_ir1, rows_ir2]: [&[Vec<VerticalStripePeak>]; 2],
    height: u32,
    cal: &ScannerCalibration,
    board: &CalibrationBoard,
    board_to_ir1: &RigidTransform,
) -> LaserBoardEvaluation {
    let map_u = |u: f64, w: u32| -> f64 {
        if cal.frame_mapping.flip_x {
            (w.saturating_sub(1) as f64) - u
        } else {
            u
        }
    };

    // Index IR2 peaks in calibration pixel space by image row `v` (`0..height`).
    let h_usize = height as usize;
    let mut ir2_by_row: Vec<Vec<f64>> = vec![Vec::new(); h_usize];
    for row in rows_ir2 {
        for p in row {
            let r = p.row as usize;
            if r < h_usize {
                ir2_by_row[r].push(map_u(p.subpixel_col, cal.ir2_intrinsics.width));
            }
        }
    }

    // Glass plane equation in IR1: `n_b · (P - O_b) = 0`.
    let o_b = board_to_ir1.translation;
    let n_b = [
        board_to_ir1.rotation[0][2],
        board_to_ir1.rotation[1][2],
        board_to_ir1.rotation[2][2],
    ];
    let n_dot_o = n_b[0] * o_b[0] + n_b[1] * o_b[1] + n_b[2] * o_b[2];
    let ir1_to_board = board_to_ir1.inverse();

    // All 42 dot centers (38 CMM small + 4 large fiducials) for dot-exclusion clearance (`7.5 mm`).
    let mut all_dot_xy: Vec<[f64; 2]> = Vec::with_capacity(42);
    all_dot_xy.extend_from_slice(&board.points_mm);
    all_dot_xy.extend_from_slice(&CBR1_LARGE_FIDUCIALS_MM);
    let min_dot_clear2 = 7.5_f64 * 7.5_f64;

    let mut samples = Vec::new();
    for row in rows_ir1 {
        for VerticalStripePeak {
            row: v1_u32,
            subpixel_col,
            ..
        } in row
        {
            let u1_cal = map_u(*subpixel_col, cal.ir1_intrinsics.width);
            let v1_cal = *v1_u32 as f64;
            let ray1 = undistort_pixel(u1_cal, v1_cal, &cal.ir1_intrinsics, &cal.ir1_distortion);

            let denom = n_b[0] * ray1[0] + n_b[1] * ray1[1] + n_b[2] * ray1[2];
            if denom.abs() < 1e-6 {
                continue;
            }
            let t = n_dot_o / denom;
            if !(70.0..=850.0).contains(&t) {
                continue;
            }
            let p_glass = [t * ray1[0], t * ray1[1], t * ray1[2]];
            let p_board = ir1_to_board.transform_point(p_glass);
            if !(-8.0..=188.0).contains(&p_board[0]) || !(-8.0..=158.0).contains(&p_board[1]) {
                continue;
            }
            if all_dot_xy.iter().any(|d| {
                (p_board[0] - d[0]).powi(2) + (p_board[1] - d[1]).powi(2) < min_dot_clear2
            }) {
                continue;
            }

            // Confirm stereo hit on IR2 at the exact 3D glass intersection point.
            let Some((u2_proj, v2_proj)) = project_point(
                cal.ir1_to_ir2.transform_point(p_glass),
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            ) else {
                continue;
            };
            let v2_center = v2_proj.round() as isize;
            let mut best_ir2: Option<([f64; 2], f64)> = None;
            for dv in -2..=2 {
                let rr = v2_center + dv;
                if rr < 0 || rr >= h_usize as isize {
                    continue;
                }
                let dy = rr as f64 - v2_proj;
                for &u2_cand in &ir2_by_row[rr as usize] {
                    let dx = u2_cand - u2_proj;
                    let d2 = dx * dx + dy * dy;
                    if dx.abs() <= 2.6
                        && d2 <= 2.8 * 2.8
                        && best_ir2.is_none_or(|(_, bd2)| d2 < bd2)
                    {
                        best_ir2 = Some(([u2_cand, rr as f64], d2));
                    }
                }
            }
            let Some((ir2_cal_uv, _)) = best_ir2 else {
                continue;
            };

            let Some((plane, signed_err_mm)) = unique_glass_sheet(p_glass, &cal.laser_planes) else {
                continue;
            };
            let Some(p_tri) = crate::triangulate::intersect_ray_plane(ray1, plane) else {
                continue;
            };
            let depth_signed_error_mm = p_tri[2] - p_glass[2];

            samples.push(LaserBoardSample {
                plane_index: plane.index,
                ir1_cal_uv: [u1_cal, v1_cal],
                ir2_cal_uv,
                ir1_ray: ray1,
                glass_point_ir1_mm: p_glass,
                board_xy_mm: [p_board[0], p_board[1]],
                plane_signed_error_mm: signed_err_mm,
                depth_signed_error_mm,
            });
        }
    }

    let mut per_plane = Vec::with_capacity(cal.laser_planes.len());
    let mut all_off2 = 0.0f64;
    let mut all_dep2 = 0.0f64;
    for plane in &cal.laser_planes {
        let mut cnt = 0usize;
        let mut sum_off = 0.0f64;
        let mut sum_off2 = 0.0f64;
        let mut sum_dep = 0.0f64;
        let mut sum_dep2 = 0.0f64;
        for s in samples.iter().filter(|s| s.plane_index == plane.index) {
            cnt += 1;
            sum_off += s.plane_signed_error_mm;
            sum_off2 += s.plane_signed_error_mm.powi(2);
            sum_dep += s.depth_signed_error_mm;
            sum_dep2 += s.depth_signed_error_mm.powi(2);
        }
        all_off2 += sum_off2;
        all_dep2 += sum_dep2;
        if cnt > 0 {
            let n = cnt as f64;
            per_plane.push(LaserPlaneHealth {
                plane_index: plane.index,
                sample_count: cnt,
                mean_signed_offset_mm: sum_off / n,
                rms_offset_mm: (sum_off2 / n).sqrt(),
                mean_depth_error_mm: sum_dep / n,
                rms_depth_error_mm: (sum_dep2 / n).sqrt(),
            });
        } else {
            per_plane.push(LaserPlaneHealth {
                plane_index: plane.index,
                ..Default::default()
            });
        }
    }

    let (overall_rms_offset_mm, overall_rms_depth_mm) = if samples.is_empty() {
        (f64::NAN, f64::NAN)
    } else {
        let n = samples.len() as f64;
        ((all_off2 / n).sqrt(), (all_dep2 / n).sqrt())
    };

    LaserBoardEvaluation {
        samples,
        per_plane,
        overall_rms_offset_mm,
        overall_rms_depth_mm,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{ImuCalibration, StereoFrameMapping};

    const REAL_USER_CBR1_QR: &str = "0.0015 -0.0011 29.8583 0.3203 59.6918 0.3515 90.0870 0.1911 \
        120.1413 0.3471 149.8853 0.2848 180.0549 -0.0017 -0.0506 30.1062 29.7969 30.0952 59.9041 \
        30.5351 89.7480 30.4603 119.7527 30.4803 149.9556 30.4469 179.8885 30.3298 -0.2573 60.0984 \
        29.8822 60.0929 59.7539 60.4967 149.8162 60.3173 179.8034 60.3293 -0.2294 90.0607 29.7838 \
        90.1085 89.5797 90.3570 149.7637 90.3964 179.6860 90.2114 -0.4932 120.2895 29.8295 120.2266 \
        59.5046 120.3382 89.5017 120.4663 119.5456 120.4237 149.6536 120.3937 179.8851 120.3313 \
        -0.4020 150.3630 29.6200 150.4515 59.5837 150.5426 89.5495 150.4883 119.6548 150.4133 \
        149.6897 150.4757 179.6788 150.3292 -138.3585 -138.3946 -138.4095 -138.3802 BCDH741002Y";

    fn synthetic_raptor_calibration() -> ScannerCalibration {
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
        // 18° total stereo convergence (9° toe-in per camera), 131.27 mm baseline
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
                LaserPlane::with_curvature(p, 1.0, -0.004, -pz, -66.5, -1e-5)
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

    fn euler_pose(rx_deg: f64, ry_deg: f64, rz_deg: f64, t: [f64; 3]) -> RigidTransform {
        let (sx, cx) = rx_deg.to_radians().sin_cos();
        let (sy, cy) = ry_deg.to_radians().sin_cos();
        let (sz, cz) = rz_deg.to_radians().sin_cos();
        let rx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
        let ry = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];
        let rz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];
        RigidTransform {
            rotation: mat3_mul(&rz, &mat3_mul(&ry, &rx)),
            translation: t,
        }
    }

    /// Render the physical 3D CBR1 board (38 CMM 5 mm dots + 4 large 10 mm fiducials, plus
    /// optional 7 blue laser sheets) into raw V4L2 `(cam1, cam2)` 8-bit grayscale images with
    /// realistic smooth anti-aliased disk edges and `frame_mapping` applied.
    fn render_synthetic_cbr1_stereo(
        cal: &ScannerCalibration,
        board: &CalibrationBoard,
        board_to_ir1: &RigidTransform,
        with_laser: bool,
    ) -> (Vec<u8>, Vec<u8>) {
        let w = cal.ir1_intrinsics.width as usize;
        let h = cal.ir1_intrinsics.height as usize;
        let mut ir1_img = vec![18u8; w * h];
        let mut ir2_img = vec![18u8; w * h];

        let mut disks: Vec<([f64; 2], f64)> = board
            .points_mm
            .iter()
            .map(|&xy| (xy, 2.5))
            .collect();
        for &xy in &CBR1_LARGE_FIDUCIALS_MM {
            disks.push((xy, 5.0));
        }

        // Rasterize each physical 3D circle on the board plane by back-projecting bounding-box
        // pixels onto `Z_board = 0` so perspective foreshortening & lens distortion are 100% exact!
        let render_cam = |img: &mut [u8],
                          k: &CameraIntrinsics,
                          d: &BrownDistortion,
                          board_to_cam: &RigidTransform| {
            let cam_to_board = board_to_cam.inverse();
            let o_c = board_to_cam.translation;
            let n_c = [
                board_to_cam.rotation[0][2],
                board_to_cam.rotation[1][2],
                board_to_cam.rotation[2][2],
            ];
            let n_dot_o = n_c[0] * o_c[0] + n_c[1] * o_c[1] + n_c[2] * o_c[2];

            for &(xy, radius_mm) in &disks {
                let c_cam = board_to_cam.transform_point([xy[0], xy[1], 0.0]);
                let Some((uc, vc)) = project_point(c_cam, k, d) else {
                    continue;
                };
                let r_px = ((k.fx * radius_mm / c_cam[2]).ceil() as isize) + 6;
                let x0_i = (uc.floor() as isize - r_px).max(0);
                let x1_i = (uc.ceil() as isize + r_px).min(w as isize - 1);
                let y0_i = (vc.floor() as isize - r_px).max(0);
                let y1_i = (vc.ceil() as isize + r_px).min(h as isize - 1);
                if x0_i >= x1_i || y0_i >= y1_i {
                    continue;
                }
                let (x0, x1, y0, y1) = (x0_i as usize, x1_i as usize, y0_i as usize, y1_i as usize);
                for py in y0..=y1 {
                    for px in x0..=x1 {
                        let ray = undistort_pixel(px as f64, py as f64, k, d);
                        let den = n_c[0] * ray[0] + n_c[1] * ray[1] + n_c[2] * ray[2];
                        if den.abs() < 1e-6 {
                            continue;
                        }
                        let t = n_dot_o / den;
                        if t <= 0.0 {
                            continue;
                        }
                        let pb = cam_to_board.transform_point([t * ray[0], t * ray[1], t * ray[2]]);
                        let dist_mm = (pb[0] - xy[0]).hypot(pb[1] - xy[1]);
                        let px_mm = c_cam[2] / k.fx;
                        let edge = (radius_mm + 0.5 * px_mm - dist_mm) / px_mm;
                        if edge > 0.0 {
                            let alpha = edge.clamp(0.0, 1.0);
                            let val = (18.0 + alpha * 195.0).round() as u8;
                            let slot = &mut img[py * w + px];
                            *slot = (*slot).max(val);
                        }
                    }
                }
            }
        };

        let board_to_ir2 = RigidTransform {
            rotation: mat3_mul(&cal.ir1_to_ir2.rotation, &board_to_ir1.rotation),
            translation: cal.ir1_to_ir2.transform_point(board_to_ir1.translation),
        };
        render_cam(
            &mut ir1_img,
            &cal.ir1_intrinsics,
            &cal.ir1_distortion,
            board_to_ir1,
        );
        render_cam(
            &mut ir2_img,
            &cal.ir2_intrinsics,
            &cal.ir2_distortion,
            &board_to_ir2,
        );

        if with_laser {
            // Render all 7 laser sheets intersecting the physical glass board `[−5..185] × [−5..155]`.
            let o_b = board_to_ir1.translation;
            let n_b = [
                board_to_ir1.rotation[0][2],
                board_to_ir1.rotation[1][2],
                board_to_ir1.rotation[2][2],
            ];
            let n_dot_o = n_b[0] * o_b[0] + n_b[1] * o_b[1] + n_b[2] * o_b[2];

            for sy in -20..=620 {
                let yb = sy as f64 * 0.25;
                if !(-5.0..=155.0).contains(&yb) {
                    continue;
                }
                // Sweep along board X in fine 0.1 mm steps? Even simpler: for each row `v` in IR1,
                // solve exact intersection of `LaserPlane` with the board plane!
                // Line of intersection at board `yb`: `P(xb) = O + xb * rx + yb * ry`.
                let rx = [
                    board_to_ir1.rotation[0][0],
                    board_to_ir1.rotation[1][0],
                    board_to_ir1.rotation[2][0],
                ];
                let p0 = board_to_ir1.transform_point([0.0, yb, 0.0]);
                for plane in &cal.laser_planes {
                    // Find `xb` via 3 Newton steps on `laser_plane_signed_distance_mm(p0 + xb * rx, plane) = 0`.
                    let mut xb = 90.0f64;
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
                    if !ok || !(-5.0..=185.0).contains(&xb) {
                        continue;
                    }
                    let p_ir1 = [
                        p0[0] + xb * rx[0],
                        p0[1] + xb * rx[1],
                        p0[2] + xb * rx[2],
                    ];
                    let _ = n_dot_o;
                    if let Some((u1, v1)) =
                        project_point(p_ir1, &cal.ir1_intrinsics, &cal.ir1_distortion)
                    {
                        let row = v1.round() as isize;
                        if row >= 0 && row < h as isize {
                            for du in -4..=4 {
                                let col = u1.round() as isize + du;
                                if col >= 0 && col < w as isize {
                                    let dx = col as f64 - u1;
                                    let val =
                                        (18.0 + 225.0 * (-0.5 * (dx / 1.15).powi(2)).exp()) as u8;
                                    let slot = &mut ir1_img[row as usize * w + col as usize];
                                    *slot = (*slot).max(val);
                                }
                            }
                        }
                    }
                    if let Some((u2, v2)) = project_point(
                        cal.ir1_to_ir2.transform_point(p_ir1),
                        &cal.ir2_intrinsics,
                        &cal.ir2_distortion,
                    ) {
                        let row = v2.round() as isize;
                        if row >= 0 && row < h as isize {
                            for du in -4..=4 {
                                let col = u2.round() as isize + du;
                                if col >= 0 && col < w as isize {
                                    let dx = col as f64 - u2;
                                    let val =
                                        (18.0 + 225.0 * (-0.5 * (dx / 1.15).powi(2)).exp()) as u8;
                                    let slot = &mut ir2_img[row as usize * w + col as usize];
                                    *slot = (*slot).max(val);
                                }
                            }
                        }
                    }
                }
            }
        }

        let flip_img = |src: &[u8]| -> Vec<u8> {
            if !cal.frame_mapping.flip_x {
                return src.to_vec();
            }
            let mut dst = vec![0u8; w * h];
            for y in 0..h {
                for x in 0..w {
                    dst[y * w + (w - 1 - x)] = src[y * w + x];
                }
            }
            dst
        };

        let ir1_mapped = flip_img(&ir1_img);
        let ir2_mapped = flip_img(&ir2_img);
        if cal.frame_mapping.swap_cameras {
            (ir2_mapped, ir1_mapped)
        } else {
            (ir1_mapped, ir2_mapped)
        }
    }

    #[test]
    fn wizard_vertical_tilts_under_blue_light() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = synthetic_raptor_calibration();
        for pitch in [-16., 16.] {
            let mut pose = euler_pose(pitch, -9., 0., [0.;3]);
            let c = pose.transform_point([90.,75.,0.]);
            pose.translation = [22.-c[0], -c[1], 285.-c[2]];
            let (left,right) = render_synthetic_cbr1_stereo(&cal,&board,&pose,true);
            let ev = evaluate_cbr1_stereo_frame(&left,&right,1920,1200,&cal,&board);
            eprintln!("pitch={pitch} xy={:?} distance={} dots={} cmm={} reproj={}",ev.board_tilt_xy_deg, ev.board_distance_mm,ev.stereo_dots.len(),ev.cmm_rms_3d_mm,ev.stereo_reproj_rms_px);
            assert!(ev.stereo_dots.len() >= 12 && ev.cmm_rms_3d_mm <= 0.14 && ev.stereo_reproj_rms_px <= 0.45);
            assert!((ev.board_tilt_xy_deg[1]+pitch).abs() < 1.0);
            let board_pose = ev.board_to_ir1.as_ref().unwrap();
            let scanner = scanner_in_board(&cal, board_pose);
            let midpoint = board_pose.transform_point(scanner.translation);
            for (m, baseline) in midpoint.into_iter().zip(cal.ir1_to_ir2.inverse().translation) {
                assert!((m - baseline * 0.5).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn detects_all_38_cmm_dots_and_recovers_pose_under_tilt_and_both_handedness() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = synthetic_raptor_calibration();

        // Center the 180×150 mm board around the stereo convergence center (`x ≈ +45 mm, z ≈ 330 mm`)
        // so all 38 CMM dots lie comfortably inside both converging 1920×1200 cameras.
        for &(rx, ry, rz) in &[(14.0, -14.0, 18.0), (194.0, 12.0, -22.0)] {
            let mut true_pose = euler_pose(rx, ry, rz, [0.0, 0.0, 0.0]);
            let c_rot = true_pose.transform_point([90.0, 75.0, 0.0]);
            true_pose.translation = [55.0 - c_rot[0], -c_rot[1], 435.0 - c_rot[2]];
            // Verify both Laser-OFF measurement mode AND Laser-ON live framing immunity!
            for with_laser in [false, true] {
                let (cam1, cam2) =
                    render_synthetic_cbr1_stereo(&cal, &board, &true_pose, with_laser);
                let eval = evaluate_cbr1_stereo_frame(
                    &cam1,
                    &cam2,
                    cal.ir1_intrinsics.width,
                    cal.ir1_intrinsics.height,
                    &cal,
                    &board,
                );
                assert_eq!(
                    eval.stereo_dots.len(),
                    38,
                    "expected all 38 CMM dots for rx={rx} laser={with_laser}, got {}",
                    eval.stereo_dots.len(),
                );
                let max_rms = if with_laser { 0.08 } else { 0.03 };
                assert!(
                    eval.cmm_rms_3d_mm < max_rms,
                    "expected < {max_rms} mm 3D CMM RMS (laser={with_laser}), got {:.4} mm",
                    eval.cmm_rms_3d_mm
                );
                assert!(
                    eval.scale_error_180mm_mm.abs() < 0.08,
                    "expected < 0.08 mm scale error over 180 mm, got {:.4} mm",
                    eval.scale_error_180mm_mm
                );
                assert!(
                    eval.stereo_reproj_rms_px < 0.25,
                    "expected < 0.25 px stereo reprojection RMS, got {:.4} px",
                    eval.stereo_reproj_rms_px
                );
            }
        }
    }

    #[test]
    fn handles_close_range_partial_framing_at_175mm() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let cal = synthetic_raptor_calibration();
        // At ~175 mm distance, outer columns of the 180 mm board clip off the 1920×1200 sensor,
        // while the 4 central 10 mm fiducials (~11,500 px area!) + ~18 interior small dots remain visible.
        let pose = euler_pose(5.0, -9.0, 4.0, [-35.0, -72.0, 178.0]);
        let (cam1, cam2) = render_synthetic_cbr1_stereo(&cal, &board, &pose, false);
        let eval = evaluate_cbr1_stereo_frame(
            &cam1,
            &cam2,
            cal.ir1_intrinsics.width,
            cal.ir1_intrinsics.height,
            &cal,
            &board,
        );
        assert!(
            eval.stereo_dots.len() >= 10 && eval.stereo_dots.len() < 38,
            "expected partial close-range lock (10..37 dots), got {}",
            eval.stereo_dots.len()
        );
        assert!(
            eval.cmm_rms_3d_mm < 0.03,
            "partial close-up 3D CMM RMS too high: {:.4} mm",
            eval.cmm_rms_3d_mm
        );
    }

    #[test]
    fn detects_baseline_scale_bias_and_per_plane_laser_offset_accurately() {
        let board = CalibrationBoard::from_qr_payload(REAL_USER_CBR1_QR).unwrap();
        let true_cal = synthetic_raptor_calibration();
        let pose = euler_pose(10.0, -11.0, 6.0, [-38.0, -68.0, 325.0]);
        let (cam1_dots, cam2_dots) = render_synthetic_cbr1_stereo(&true_cal, &board, &pose, false);
        let (cam1_laser, cam2_laser) = render_synthetic_cbr1_stereo(&true_cal, &board, &pose, true);

        // Perturb calibration: +0.5% stereo baseline error (=> +0.90 mm over 180 mm) and
        // shift Laser Plane #3 by +0.42 mm (`d` -= 0.42 mm).
        let mut biased_cal = true_cal.clone();
        for t in &mut biased_cal.ir1_to_ir2.translation {
            *t *= 1.005;
        }
        let eval_biased = evaluate_cbr1_stereo_frame(
            &cam1_dots,
            &cam2_dots,
            biased_cal.ir1_intrinsics.width,
            biased_cal.ir1_intrinsics.height,
            &biased_cal,
            &board,
        );
        assert_eq!(eval_biased.stereo_dots.len(), 38);
        assert!(
            (eval_biased.scale_error_180mm_mm - 0.90).abs() < 0.06,
            "expected ~+0.90 mm scale error over 180 mm, got {:.3} mm",
            eval_biased.scale_error_180mm_mm
        );

        // Now verify laser plane health check on unbiased stereo pose with +0.42 mm offset on Plane 3.
        let eval_true = evaluate_cbr1_stereo_frame(
            &cam1_dots,
            &cam2_dots,
            true_cal.ir1_intrinsics.width,
            true_cal.ir1_intrinsics.height,
            &true_cal,
            &board,
        );
        let board_pose = eval_true.board_to_ir1.unwrap();
        let mut plane_biased_cal = true_cal.clone();
        plane_biased_cal.laser_planes[3].d += 0.42;

        let laser_eval = evaluate_cbr1_laser_on_board(
            &cam1_laser,
            &cam2_laser,
            plane_biased_cal.ir1_intrinsics.width,
            plane_biased_cal.ir1_intrinsics.height,
            &plane_biased_cal,
            &board,
            &board_pose,
        );
        let dense = evaluate_cbr1_laser_on_board_all_rows(
            &cam1_laser,
            &cam2_laser,
            plane_biased_cal.ir1_intrinsics.width,
            plane_biased_cal.ir1_intrinsics.height,
            &plane_biased_cal,
            &board,
            &board_pose,
        );
        assert!(dense.samples.len() > laser_eval.samples.len());
        let mut even = dense.samples.iter().filter(|s| s.ir1_cal_uv[1] % 2. == 0.);
        for old in &laser_eval.samples {
            let new = even.next().unwrap();
            assert_eq!(new.plane_index, old.plane_index);
            assert_eq!(new.ir1_cal_uv, old.ir1_cal_uv);
            assert_eq!(new.ir2_cal_uv, old.ir2_cal_uv);
        }
        assert!(even.next().is_none());
        for p in 0..7 {
            let h = &laser_eval.per_plane[p];
            assert!(
                h.sample_count >= 30,
                "plane {p} had only {} samples",
                h.sample_count
            );
            if p == 3 {
                assert!(
                    (h.mean_signed_offset_mm - 0.42).abs() < 0.04,
                    "expected ~+0.42 mm offset on plane 3, got {:.4} mm",
                    h.mean_signed_offset_mm
                );
            } else {
                assert!(
                    h.rms_offset_mm < 0.04,
                    "expected < 0.04 mm RMS on unbiased plane {p}, got {:.4} mm",
                    h.rms_offset_mm
                );
            }
        }
    }
}
