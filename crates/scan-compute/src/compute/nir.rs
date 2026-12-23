//! Modular NIR rectified stereo matching stage (Vulkan + CPU reference).

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use scan_cal::ScannerCalibration;
use scan_cal::triangulate::rectified_stereo_parameters;

use super::context::ComputeContext;
use super::profile::NirStereoConfig;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct NirParams {
    width: u32,
    height: u32,
    stride: u32,
    count: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    offset: f32,
    baseline: f32,
    zmin: f32,
    zmax: f32,
    min_zncc: f32,
    min_sep: f32,
    min_var: f32,
    max_rev_err: f32,
}

/// Filtered NIR stereo depth frame with organized 2D grid surface normals.
#[derive(Debug, Clone, Default)]
pub struct NirDepthFrame {
    pub points: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
}

pub trait StereoMatcher: Send + Sync {
    fn match_depth(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
        cfg: &NirStereoConfig,
    ) -> Result<Vec<[f64; 3]>, String>;

    /// Reconstruct 2D-filtered NIR points together with organized 2D grid surface normals
    /// (speckle connected-component removal + edge-preserving bilateral depth smoothing).
    fn match_depth_with_normals(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
        cfg: &NirStereoConfig,
    ) -> Result<NirDepthFrame, String> {
        let points = self.match_depth(left, right, width, height, cal, cfg)?;
        Ok(NirDepthFrame {
            normals: Vec::new(),
            points,
        })
    }
}

pub struct VulkanNirMatcher {
    ctx: Arc<ComputeContext>,
    pipeline: wgpu::ComputePipeline,
}

impl VulkanNirMatcher {
    pub fn new(ctx: Arc<ComputeContext>) -> Self {
        let pipeline =
            ctx.create_pipeline("scan-compute nir", include_str!("shaders/nir.wgsl"), "main");
        Self { ctx, pipeline }
    }

    fn dispatch_grid(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        stereo: [f64; 6],
        cfg: &NirStereoConfig,
    ) -> Result<(usize, usize, Vec<[f32; 4]>), String> {
        if width < 16
            || height < 16
            || cfg.stride < 2
            || left.len() != width as usize * height as usize
            || right.len() != left.len()
            || !left.len().is_multiple_of(4)
        {
            return Err("invalid stereo image dimensions".into());
        }
        if stereo.iter().any(|v| !v.is_finite())
            || stereo[0] <= 0.0
            || stereo[1] <= 0.0
            || stereo[5] <= 0.0
        {
            return Err("invalid rectified stereo calibration".into());
        }
        let cols = (width - 8).div_ceil(cfg.stride);
        let rows = (height - 8).div_ceil(cfg.stride);
        let count = cols * rows;
        let params = NirParams {
            width,
            height,
            stride: cfg.stride,
            count,
            fx: stereo[0] as f32,
            fy: stereo[1] as f32,
            cx: stereo[2] as f32,
            cy: stereo[3] as f32,
            offset: stereo[4] as f32,
            baseline: stereo[5] as f32,
            zmin: cfg.z_min_mm,
            zmax: cfg.z_max_mm,
            min_zncc: cfg.min_zncc,
            min_sep: cfg.min_separation,
            min_var: cfg.min_variance,
            max_rev_err: cfg.max_reverse_err_px,
        };
        let grid = self.ctx.dispatch_1d_slices(
            &self.pipeline,
            bytemuck::bytes_of(&params),
            &[left, right],
            count as usize,
            count,
        )?;
        Ok((cols as usize, rows as usize, grid))
    }

    pub fn match_with_params(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        stereo: [f64; 6],
        cfg: &NirStereoConfig,
    ) -> Result<Vec<[f64; 3]>, String> {
        let (cols, rows, grid) = self.dispatch_grid(left, right, width, height, stereo, cfg)?;
        // Use the same organized 2D speckle filter + bilateral smoothing as the live
        // `match_depth_with_normals` path so offline tools and live fusion consume
        // identical point clouds. The former unstructured "2 neighbours within 15 mm"
        // 3D filter gutted sparse but valid low-texture clouds (14 raw matches -> 6
        // points, below the 12-point registration floor) while the grid-aware CC
        // filter trims only isolated speckle spikes.
        Ok(postprocess_nir_grid(cols, rows, &grid, stereo, cfg.stride).points)
    }

    pub fn match_grid_with_normals(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        stereo: [f64; 6],
        cfg: &NirStereoConfig,
    ) -> Result<NirDepthFrame, String> {
        let (cols, rows, grid) = self.dispatch_grid(left, right, width, height, stereo, cfg)?;
        Ok(postprocess_nir_grid(cols, rows, &grid, stereo, cfg.stride))
    }
}

/// 2D organized depth post-processing for NIR structured light:
/// 1. 4-connected disparity/depth speckle filter (removes isolated specular blobs).
/// 2. 3×3 edge-preserving bilateral depth smoothing (reduces subpixel ZNCC noise).
/// 3. Organized 2D grid surface normal computation with depth-jump rejection.
pub(crate) fn postprocess_nir_grid(
    cols: usize,
    rows: usize,
    grid: &[[f32; 4]],
    stereo: [f64; 6],
    stride: u32,
) -> NirDepthFrame {
    let total = cols * rows;
    if total == 0 || grid.len() < total {
        return NirDepthFrame::default();
    }
    let [fx, fy, cx, cy, _, _] = stereo;
    let stride_f = stride.max(1) as f64;

    // 1. 2D connected-component speckle filter on depth map (5x5 neighborhood bridges
    //    natural 1-cell gaps between NIR speckles while still rejecting isolated blobs).
    let mut valid = vec![false; total];
    let mut z_raw = vec![0.0f64; total];
    for i in 0..total {
        if grid[i][3] > 0.5 && grid[i][2].is_finite() && grid[i][2] > 0.0 {
            valid[i] = true;
            z_raw[i] = grid[i][2] as f64;
        }
    }

    let max_cc_step_mm = (8.0 * (stride_f / 4.0)).clamp(6.0, 15.0);
    let valid_count = valid.iter().filter(|v| **v).count();
    // Speckle-spike rejection needs density context: on sparse low-texture grids
    // (e.g. 14 scattered matches over 2457 stride-20 cells) every component looks
    // isolated, and a fixed cell floor wiped the entire valid cloud — below the
    // 12-point registration floor, which killed tracking on start. Filter only
    // when at least 5% of grid cells match; sparse frames keep every cell and
    // TSDF noise pruning owns spike rejection there.
    let min_component_cells = if valid_count.saturating_mul(20) >= total { 5 } else { 1 };
    let mut visited = vec![false; total];
    let mut queue = Vec::with_capacity(256);
    let mut component = Vec::with_capacity(256);

    for start in 0..total {
        if !valid[start] || visited[start] {
            continue;
        }
        visited[start] = true;
        queue.clear();
        component.clear();
        queue.push(start);
        let mut head = 0usize;
        while head < queue.len() {
            let idx = queue[head];
            head += 1;
            component.push(idx);
            let gx = (idx % cols) as isize;
            let gy = (idx / cols) as isize;
            let z0 = z_raw[idx];
            for dy in -2isize..=2 {
                let ny = gy + dy;
                if ny < 0 || ny >= rows as isize {
                    continue;
                }
                for dx in -2isize..=2 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nx = gx + dx;
                    if nx < 0 || nx >= cols as isize {
                        continue;
                    }
                    let n_idx = (ny as usize) * cols + (nx as usize);
                    if valid[n_idx]
                        && !visited[n_idx]
                        && (z_raw[n_idx] - z0).abs() <= max_cc_step_mm
                    {
                        visited[n_idx] = true;
                        queue.push(n_idx);
                    }
                }
            }
        }
        if component.len() < min_component_cells {
            for &idx in &component {
                valid[idx] = false;
            }
        }
    }

    // 2. 3×3 edge-preserving bilateral depth smoothing + ray-consistent 3D back-projection
    let sigma_z = 2.5f64;
    let inv_two_sigma2 = 0.5 / (sigma_z * sigma_z);
    let max_bilat_dz = 6.0f64;
    let mut pts_grid = vec![[0.0f64; 3]; total];
    let mut z_smooth = vec![0.0f64; total];

    for gy in 0..rows {
        let y_px = 4.0 + (gy as f64) * stride_f;
        for gx in 0..cols {
            let idx = gy * cols + gx;
            if !valid[idx] {
                continue;
            }
            let z0 = z_raw[idx];
            let mut w_sum = 0.0f64;
            let mut wz_sum = 0.0f64;
            for dy in -1isize..=1 {
                let ny = gy as isize + dy;
                if ny < 0 || ny >= rows as isize {
                    continue;
                }
                for dx in -1isize..=1 {
                    let nx = gx as isize + dx;
                    if nx < 0 || nx >= cols as isize {
                        continue;
                    }
                    let n_idx = (ny as usize) * cols + (nx as usize);
                    if !valid[n_idx] {
                        continue;
                    }
                    let dz = z_raw[n_idx] - z0;
                    if dz.abs() > max_bilat_dz {
                        continue;
                    }
                    let w_spatial = match (dx != 0, dy != 0) {
                        (false, false) => 1.0,
                        (true, true) => 0.25,
                        _ => 0.5,
                    };
                    let w = w_spatial * (-dz * dz * inv_two_sigma2).exp();
                    w_sum += w;
                    wz_sum += w * z_raw[n_idx];
                }
            }
            let z = if w_sum > 1e-6 { wz_sum / w_sum } else { z0 };
            let x_px = 4.0 + (gx as f64) * stride_f;
            z_smooth[idx] = z;
            pts_grid[idx] = [(x_px - cx) * z / fx, (y_px - cy) * z / fy, z];
        }
    }

    // 3. Organized 2D grid surface normals with depth-jump rejection (searches ±1..=2 cells
    //    so 1-cell speckle gaps do not discard valid surface points).
    let max_normal_dz = (12.0 * (stride_f / 4.0)).clamp(8.0, 20.0);
    let mut points = Vec::with_capacity(total / 2);
    let mut normals = Vec::with_capacity(total / 2);

    let sub3 = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let valid_step = |i: usize, j: usize| -> bool {
        valid[j] && (z_smooth[j] - z_smooth[i]).abs() <= max_normal_dz
    };
    let find_x = |gx: usize, gy: usize, idx: usize, dir: isize| -> Option<usize> {
        for s in 1isize..=2 {
            let nx = gx as isize + dir * s;
            if nx >= 0 && nx < cols as isize {
                let n_idx = gy * cols + nx as usize;
                if valid_step(idx, n_idx) {
                    return Some(n_idx);
                }
            }
        }
        None
    };
    let find_y = |gx: usize, gy: usize, idx: usize, dir: isize| -> Option<usize> {
        for s in 1isize..=2 {
            let ny = gy as isize + dir * s;
            if ny >= 0 && ny < rows as isize {
                let n_idx = (ny as usize) * cols + gx;
                if valid_step(idx, n_idx) {
                    return Some(n_idx);
                }
            }
        }
        None
    };

    for gy in 0..rows {
        for gx in 0..cols {
            let idx = gy * cols + gx;
            if !valid[idx] {
                continue;
            }
            let p = pts_grid[idx];

            let tx = match (find_x(gx, gy, idx, -1), find_x(gx, gy, idx, 1)) {
                (Some(l), Some(r)) => Some(sub3(pts_grid[r], pts_grid[l])),
                (None, Some(r)) => Some(sub3(pts_grid[r], p)),
                (Some(l), None) => Some(sub3(p, pts_grid[l])),
                (None, None) => None,
            };
            let ty = match (find_y(gx, gy, idx, -1), find_y(gx, gy, idx, 1)) {
                (Some(u), Some(d)) => Some(sub3(pts_grid[d], pts_grid[u])),
                (None, Some(d)) => Some(sub3(pts_grid[d], p)),
                (Some(u), None) => Some(sub3(p, pts_grid[u])),
                (None, None) => None,
            };

            let n = if let (Some(dx), Some(dy)) = (tx, ty) {
                // Cross product dx × dy; orient toward camera origin (dot(p, n) < 0)
                let mut n = [
                    dx[1] * dy[2] - dx[2] * dy[1],
                    dx[2] * dy[0] - dx[0] * dy[2],
                    dx[0] * dy[1] - dx[1] * dy[0],
                ];
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                if len >= 1e-9 && len.is_finite() {
                    let inv_len = 1.0 / len;
                    n[0] *= inv_len;
                    n[1] *= inv_len;
                    n[2] *= inv_len;
                    if p[0] * n[0] + p[1] * n[1] + p[2] * n[2] > 0.0 {
                        n[0] = -n[0];
                        n[1] = -n[1];
                        n[2] = -n[2];
                    }
                    n
                } else {
                    [0.0, 0.0, -1.0]
                }
            } else {
                // Sparse border/speckle cell without orthogonal grid neighbor: keep point
                // with camera-facing fallback normal so working-distance and tracking stay alive.
                let plen = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-6);
                [-p[0] / plen, -p[1] / plen, -p[2] / plen]
            };
            points.push(p);
            normals.push(n);
        }
    }

    NirDepthFrame { points, normals }
}

impl StereoMatcher for VulkanNirMatcher {
    fn match_depth(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
        cfg: &NirStereoConfig,
    ) -> Result<Vec<[f64; 3]>, String> {
        let stereo = rectified_stereo_parameters(cal, width, height)
            .ok_or_else(|| "NIR requires active rectified stereo calibration".to_string())?;
        self.match_with_params(left, right, width, height, stereo, cfg)
    }

    fn match_depth_with_normals(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
        cfg: &NirStereoConfig,
    ) -> Result<NirDepthFrame, String> {
        let stereo = rectified_stereo_parameters(cal, width, height)
            .ok_or_else(|| "NIR requires active rectified stereo calibration".to_string())?;
        self.match_grid_with_normals(left, right, width, height, stereo, cfg)
    }
}

/// Deterministic CPU reference NIR stereo matcher.
#[derive(Debug, Default, Clone, Copy)]
pub struct CpuNirMatcher;

impl StereoMatcher for CpuNirMatcher {
    fn match_depth(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
        cfg: &NirStereoConfig,
    ) -> Result<Vec<[f64; 3]>, String> {
        if width < 16
            || height < 16
            || cfg.stride < 4
            || left.len() != width as usize * height as usize
            || right.len() != left.len()
        {
            return Err("invalid stereo image dimensions".into());
        }
        let _ = rectified_stereo_parameters(cal, width, height)
            .ok_or_else(|| "NIR requires active rectified stereo calibration".to_string())?;
        Ok(scan_cal::triangulate::stereo_speckle_to_points(
            left,
            right,
            width,
            height,
            cal,
            cfg.stride as usize,
            cfg.z_min_mm as f64,
            cfg.z_max_mm as f64,
            scan_cal::triangulate::SpeckleMatchGates {
                min_zncc: cfg.min_zncc as f64,
                min_separation: cfg.min_separation as f64,
                min_variance: cfg.min_variance as f64,
                max_reverse_err_px: cfg.max_reverse_err_px as f64,
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn postprocess_nir_grid_removes_speckle_blobs_smooths_and_computes_normals() {
        let cols = 20usize;
        let rows = 20usize;
        let stereo = [1000.0, 1000.0, 40.0, 40.0, 0.0, 50.0];
        let stride = 4u32;
        let mut grid = vec![[0.0f32; 4]; cols * rows];

        // Main planar surface at z ≈ 250 mm with ±0.4 mm checkerboard noise
        for gy in 2..12 {
            for gx in 2..12 {
                let z = 250.0 + if (gx + gy) % 2 == 0 { 0.4 } else { -0.4 };
                let x = (4.0 + gx as f32 * stride as f32 - 40.0) * z / 1000.0;
                let y = (4.0 + gy as f32 * stride as f32 - 40.0) * z / 1000.0;
                grid[gy * cols + gx] = [x, y, z, 1.0];
            }
        }
        // Isolated 3-cell specular mismatch blob at z = 180 mm (must be rejected by 2D CC filter)
        for gx in 15..18 {
            grid[15 * cols + gx] = [10.0, 10.0, 180.0, 1.0];
        }

        let frame = postprocess_nir_grid(cols, rows, &grid, stereo, stride);
        assert_eq!(frame.points.len(), frame.normals.len());
        assert_eq!(frame.points.len(), 100);
        for (p, n) in frame.points.iter().zip(&frame.normals) {
            // Isolated 180 mm speckle blob removed
            assert!(
                (p[2] - 250.0).abs() < 0.35,
                "expected smoothed z near 250 mm, got {}",
                p[2]
            );
            // Oriented toward camera (-Z)
            assert!(n[2] < -0.98, "expected camera-facing -Z normal, got {n:?}");
        }
    }

    #[test]
    fn sparse_grid_keeps_every_match_for_registration_floor() {
        // Low-texture baseline-capture shape: 14 scattered valid cells over a
        // 63x39 stride-20 grid (0.6% density). Every component looks "isolated",
        // so the density-gated CC filter must keep them all — a fixed floor once
        // wiped the cloud below the 12-point registration floor and killed
        // tracking on start.
        let cols = 63usize;
        let rows = 39usize;
        let stereo = [1681.0, 1681.0, 640.0, 400.0, 0.0, 131.0];
        let stride = 20u32;
        let mut grid = vec![[0.0f32; 4]; cols * rows];
        let spots = [
            (3, 5), (17, 9), (22, 30), (40, 12), (51, 25), (8, 33), (60, 4), (29, 19),
            (45, 36), (12, 22), (36, 7), (55, 15), (2, 28), (48, 2),
        ];
        for &(gx, gy) in &spots {
            let z = 270.0f32;
            let x = (4.0 + gx as f32 * stride as f32 - 640.0) * z / 1681.0;
            let y = (4.0 + gy as f32 * stride as f32 - 400.0) * z / 1681.0;
            grid[gy * cols + gx] = [x, y, z, 1.0];
        }
        let frame = postprocess_nir_grid(cols, rows, &grid, stereo, stride);
        assert_eq!(frame.points.len(), spots.len());
        assert_eq!(frame.normals.len(), spots.len());
    }
}
