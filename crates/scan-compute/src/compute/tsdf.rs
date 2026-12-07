//! Modular sparse TSDF signed-distance sampling stage (Vulkan + CPU reference).

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};

use super::context::{ComputeContext, ComputeScratch};
use super::profile::TsdfConfig;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct TsdfParams {
    count: u32,
    voxel: f32,
    trunc_voxels: f32,
    _pad0: u32,
}

pub trait TsdfIntegrator: Send + Sync {
    fn compute_samples(
        &self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        cfg: &TsdfConfig,
    ) -> Result<Vec<[f32; 4]>, String>;
}

pub struct VulkanTsdfIntegrator {
    ctx: Arc<ComputeContext>,
    pipeline: wgpu::ComputePipeline,
    scratch: ComputeScratch,
}

impl VulkanTsdfIntegrator {
    pub fn new(ctx: Arc<ComputeContext>) -> Self {
        let pipeline = ctx.create_pipeline(
            "scan-compute tsdf",
            include_str!("shaders/tsdf.wgsl"),
            "main",
        );
        Self {
            ctx,
            pipeline,
            scratch: ComputeScratch::new(),
        }
    }
}

impl TsdfIntegrator for VulkanTsdfIntegrator {
    fn compute_samples(
        &self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        cfg: &TsdfConfig,
    ) -> Result<Vec<[f32; 4]>, String> {
        if points.len() != normals.len()
            || !cfg.voxel_size_mm.is_finite()
            || cfg.voxel_size_mm <= 0.0
            || !cfg.truncation_voxels.is_finite()
            || cfg.truncation_voxels <= 0.0
        {
            return Err("invalid TSDF input".into());
        }
        let mut input = Vec::with_capacity(points.len() * 8);
        for (p, n) in points.iter().zip(normals) {
            if p.iter().chain(n).any(|v| !v.is_finite()) {
                return Err("non-finite TSDF input".into());
            }
            input.extend([
                p[0] as f32,
                p[1] as f32,
                p[2] as f32,
                0.0,
                n[0] as f32,
                n[1] as f32,
                n[2] as f32,
                0.0,
            ]);
        }
        let params = TsdfParams {
            count: points.len() as u32,
            voxel: cfg.voxel_size_mm,
            trunc_voxels: cfg.truncation_voxels,
            _pad0: 0,
        };
        self.ctx.dispatch_1d_slices_with_scratch(
            &self.scratch,
            &self.pipeline,
            bytemuck::bytes_of(&params),
            &[bytemuck::cast_slice(&input)],
            points.len() * 125,
            points.len() as u32 * 125,
            false,
        )
    }
}

/// Deterministic CPU reference TSDF signed-distance sampler.
#[derive(Debug, Default, Clone, Copy)]
pub struct CpuTsdfIntegrator;

impl TsdfIntegrator for CpuTsdfIntegrator {
    fn compute_samples(
        &self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        cfg: &TsdfConfig,
    ) -> Result<Vec<[f32; 4]>, String> {
        if points.len() != normals.len()
            || !cfg.voxel_size_mm.is_finite()
            || cfg.voxel_size_mm <= 0.0
            || !cfg.truncation_voxels.is_finite()
            || cfg.truncation_voxels <= 0.0
        {
            return Err("invalid TSDF input".into());
        }
        let voxel = cfg.voxel_size_mm;
        let trunc = voxel * cfg.truncation_voxels;
        let max_tan2 = (voxel * 1.25) * (voxel * 1.25);
        let mut out = Vec::with_capacity(points.len() * 125);
        for (p, n) in points.iter().zip(normals) {
            if p.iter().chain(n).any(|v| !v.is_finite()) {
                return Err("non-finite TSDF input".into());
            }
            let p = [p[0] as f32, p[1] as f32, p[2] as f32];
            let n = [n[0] as f32, n[1] as f32, n[2] as f32];
            let base = [
                (p[0] / voxel).floor(),
                (p[1] / voxel).floor(),
                (p[2] / voxel).floor(),
            ];
            for cell in 0..125usize {
                let ox = (cell % 5) as f32 - 2.0;
                let oy = ((cell / 5) % 5) as f32 - 2.0;
                let oz = (cell / 25) as f32 - 2.0;
                let key = [base[0] + ox, base[1] + oy, base[2] + oz];
                let d = [
                    (key[0] + 0.5) * voxel - p[0],
                    (key[1] + 0.5) * voxel - p[1],
                    (key[2] + 0.5) * voxel - p[2],
                ];
                let d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                let sdf = d[0] * n[0] + d[1] * n[1] + d[2] * n[2];
                let d_perp2 = d2 - sdf * sdf;
                let val = if d_perp2 <= max_tan2 && sdf.abs() <= trunc {
                    sdf / trunc
                } else {
                    2.0
                };
                out.push([key[0], key[1], key[2], val]);
            }
        }
        Ok(out)
    }
}
