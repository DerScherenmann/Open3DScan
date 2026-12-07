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
}

pub struct VulkanNirMatcher {
    ctx: Arc<ComputeContext>,
    pipeline: wgpu::ComputePipeline,
}

impl VulkanNirMatcher {
    pub fn new(ctx: Arc<ComputeContext>) -> Self {
        let pipeline = ctx.create_pipeline(
            "scan-compute nir",
            include_str!("shaders/nir.wgsl"),
            "main",
        );
        Self { ctx, pipeline }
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
        if width < 16
            || height < 16
            || cfg.stride < 4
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
        let count = (width - 8).div_ceil(cfg.stride) * (height - 8).div_ceil(cfg.stride);
        let mut input = left.to_vec();
        input.extend_from_slice(right);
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
        Ok(self
            .ctx
            .dispatch_1d(
                &self.pipeline,
                bytemuck::bytes_of(&params),
                &input,
                count as usize,
                count,
            )?
            .into_iter()
            .filter(|p| p[3] > 0.5)
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect())
    }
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
        ))
    }
}
