//! Modular laser stripe sub-pixel peak extraction stage (Vulkan + CPU reference).

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use scan_cal::triangulate::VerticalStripePeak;

use super::context::ComputeContext;
use super::profile::{StripeConfig, StripeOrientation};

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct StripeParams {
    width: u32,
    height: u32,
    stride: u32,
    threshold_offset: u32,
    rows_per_cam: u32,
    threshold_min: u32,
    min_width: u32,
    max_width: u32,
    max_peaks: u32,
    transpose: u32,
    _pad0: u32,
    _pad1: u32,
}

pub fn adaptive_threshold(gray: &[u8], cfg: &StripeConfig) -> u32 {
    let (sum, count) = gray
        .iter()
        .step_by(256)
        .fold((0u64, 0u64), |(s, n), &v| (s + v as u64, n + 1));
    let mean = sum.checked_div(count).unwrap_or(0);
    (mean as u32 + cfg.threshold_offset).clamp(cfg.threshold_min, cfg.threshold_max)
}

pub trait StripeExtractor: Send + Sync {
    fn extract_single(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<Vec<Vec<VerticalStripePeak>>, String>;

    fn extract_stereo(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String>;
}

pub struct VulkanStripeExtractor {
    ctx: Arc<ComputeContext>,
    pipeline: wgpu::ComputePipeline,
}

impl VulkanStripeExtractor {
    pub fn new(ctx: Arc<ComputeContext>) -> Self {
        let pipeline = ctx.create_pipeline(
            "scan-compute stripes",
            include_str!("shaders/stripes.wgsl"),
            "main",
        );
        Self { ctx, pipeline }
    }

    fn decode_rows(rows: &[[f32; 4]], max_peaks: usize) -> Vec<Vec<VerticalStripePeak>> {
        rows.chunks(max_peaks)
            .map(|row| {
                row.iter()
                    .copied()
                    .filter(|p| p[3] > 0.5)
                    .map(|p| VerticalStripePeak {
                        subpixel_col: p[0] as f64,
                        row: p[1].round() as u32,
                        peak_intensity: p[2] as u8,
                    })
                    .collect()
            })
            .collect()
    }

    fn run_stereo_pass(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
        transpose: bool,
    ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String> {
        let total_len = (left.len() + right.len()).next_multiple_of(4);
        let mut input = Vec::with_capacity(total_len);
        input.extend_from_slice(left);
        input.extend_from_slice(right);
        input.resize(total_len, 0);

        let outer = if transpose { width } else { height };
        let lines = outer.div_ceil(cfg.row_stride);
        let max_peaks = cfg.max_peaks_per_row.max(1);
        let params = StripeParams {
            width,
            height,
            stride: cfg.row_stride,
            threshold_offset: cfg.threshold_offset,
            rows_per_cam: lines,
            threshold_min: cfg.threshold_min,
            min_width: cfg.min_width_px,
            max_width: cfg.max_width_px,
            max_peaks,
            transpose: u32::from(transpose),
            _pad0: 0,
            _pad1: 0,
        };
        let per_cam = lines as usize * max_peaks as usize;
        let output = self.ctx.dispatch_1d(
            &self.pipeline,
            bytemuck::bytes_of(&params),
            &input,
            per_cam * 2,
            lines * 2,
        )?;
        let (l, r) = output.split_at(per_cam);
        Ok([
            Self::decode_rows(l, max_peaks as usize),
            Self::decode_rows(r, max_peaks as usize),
        ])
    }
}

impl StripeExtractor for VulkanStripeExtractor {
    fn extract_single(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<Vec<Vec<VerticalStripePeak>>, String> {
        if width == 0
            || height == 0
            || cfg.row_stride == 0
            || gray.len() != width as usize * height as usize
        {
            return Err("invalid image dimensions".into());
        }
        let mut input = gray.to_vec();
        input.resize(input.len().next_multiple_of(4), 0);
        let transpose = cfg.orientation == StripeOrientation::Horizontal;
        let outer = if transpose { width } else { height };
        let lines = outer.div_ceil(cfg.row_stride);
        let max_peaks = cfg.max_peaks_per_row.max(1);
        let params = StripeParams {
            width,
            height,
            stride: cfg.row_stride,
            threshold_offset: cfg.threshold_offset,
            rows_per_cam: 0,
            threshold_min: cfg.threshold_min,
            min_width: cfg.min_width_px,
            max_width: cfg.max_width_px,
            max_peaks,
            transpose: u32::from(transpose),
            _pad0: 0,
            _pad1: 0,
        };
        let output = self.ctx.dispatch_1d(
            &self.pipeline,
            bytemuck::bytes_of(&params),
            &input,
            lines as usize * max_peaks as usize,
            lines,
        )?;
        Ok(Self::decode_rows(&output, max_peaks as usize))
    }

    fn extract_stereo(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String> {
        if width == 0
            || height == 0
            || cfg.row_stride == 0
            || left.len() != width as usize * height as usize
            || right.len() != left.len()
        {
            return Err("invalid stereo image dimensions".into());
        }
        match cfg.orientation {
            StripeOrientation::Vertical => {
                self.run_stereo_pass(left, right, width, height, cfg, false)
            }
            StripeOrientation::Horizontal => {
                self.run_stereo_pass(left, right, width, height, cfg, true)
            }
            StripeOrientation::CrossGrid => {
                let [mut vl, mut vr] =
                    self.run_stereo_pass(left, right, width, height, cfg, false)?;
                let [hl, hr] = self.run_stereo_pass(left, right, width, height, cfg, true)?;
                vl.extend(hl);
                vr.extend(hr);
                Ok([vl, vr])
            }
        }
    }
}

/// Deterministic CPU reference stripe extractor.
#[derive(Debug, Default, Clone, Copy)]
pub struct CpuStripeExtractor;

impl CpuStripeExtractor {
    fn extract_pass(
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
        transpose: bool,
    ) -> Vec<Vec<VerticalStripePeak>> {
        let (w, h) = (width as usize, height as usize);
        let outer_limit = if transpose { w } else { h };
        let inner_limit = if transpose { h } else { w };
        if inner_limit == 0 {
            return Vec::new();
        }
        let max_i = inner_limit - 1;
        let mut out = Vec::new();
        for outer in (0..outer_limit).step_by(cfg.row_stride as usize) {
            let px = |i: usize| -> u32 {
                if transpose {
                    gray[i * w + outer] as u32
                } else {
                    gray[outer * w + i] as u32
                }
            };
            let local_bg = |i: usize| -> u32 {
                let left_v = px(i.saturating_sub(5))
                    .min(px(i.saturating_sub(9)))
                    .min(px(i.saturating_sub(13)));
                let right_v = px((i + 5).min(max_i))
                    .min(px((i + 9).min(max_i)))
                    .min(px((i + 13).min(max_i)));
                left_v.max(right_v)
            };
            let mut peaks = Vec::new();
            let mut inner = 0usize;
            while inner < inner_limit {
                let bg0 = local_bg(inner);
                let thr0 = (bg0 + cfg.threshold_offset).max(cfg.threshold_min);
                if px(inner) < thr0 {
                    inner += 1;
                    continue;
                }
                let start = inner;
                let mut sum = 0.0f64;
                let mut sum_pos = 0.0f64;
                let mut peak = 0u32;
                while inner < inner_limit {
                    let bg = local_bg(inner);
                    let thr = (bg + cfg.threshold_offset).max(cfg.threshold_min);
                    let v = px(inner);
                    if v < thr {
                        break;
                    }
                    let weight = (v - thr + 1) as f64;
                    sum += weight;
                    sum_pos += weight * inner as f64;
                    peak = peak.max(v);
                    inner += 1;
                }
                let span = (inner - start) as u32;
                if span >= cfg.min_width_px
                    && span <= cfg.max_width_px
                    && peaks.len() < cfg.max_peaks_per_row as usize
                {
                    if span == 1 {
                        let c_v = px(start);
                        let mut s_w = (c_v.saturating_sub(bg0)) as f64;
                        let mut s_p = s_w * start as f64;
                        if start > 0 {
                            let lv = px(start - 1);
                            if lv > bg0 {
                                let w = (lv - bg0) as f64;
                                s_w += w;
                                s_p += w * (start - 1) as f64;
                            }
                        }
                        if start + 1 < inner_limit {
                            let rv = px(start + 1);
                            if rv > bg0 {
                                let w = (rv - bg0) as f64;
                                s_w += w;
                                s_p += w * (start + 1) as f64;
                            }
                        }
                        if s_w > 0.0 {
                            sum = s_w;
                            sum_pos = s_p;
                        }
                    }
                    let centroid = sum_pos / sum;
                    peaks.push(VerticalStripePeak {
                        subpixel_col: if transpose { outer as f64 } else { centroid },
                        row: if transpose {
                            centroid.round() as u32
                        } else {
                            outer as u32
                        },
                        peak_intensity: peak as u8,
                    });
                }
            }
            out.push(peaks);
        }
        out
    }
}

impl StripeExtractor for CpuStripeExtractor {
    fn extract_single(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<Vec<Vec<VerticalStripePeak>>, String> {
        if width == 0
            || height == 0
            || cfg.row_stride == 0
            || gray.len() != width as usize * height as usize
        {
            return Err("invalid image dimensions".into());
        }
        let transpose = cfg.orientation == StripeOrientation::Horizontal;
        Ok(Self::extract_pass(gray, width, height, cfg, transpose))
    }

    fn extract_stereo(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
        cfg: &StripeConfig,
    ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String> {
        if width == 0
            || height == 0
            || cfg.row_stride == 0
            || left.len() != width as usize * height as usize
            || right.len() != left.len()
        {
            return Err("invalid stereo image dimensions".into());
        }
        match cfg.orientation {
            StripeOrientation::Vertical => Ok([
                Self::extract_pass(left, width, height, cfg, false),
                Self::extract_pass(right, width, height, cfg, false),
            ]),
            StripeOrientation::Horizontal => Ok([
                Self::extract_pass(left, width, height, cfg, true),
                Self::extract_pass(right, width, height, cfg, true),
            ]),
            StripeOrientation::CrossGrid => {
                let mut vl = Self::extract_pass(left, width, height, cfg, false);
                let mut vr = Self::extract_pass(right, width, height, cfg, false);
                vl.extend(Self::extract_pass(left, width, height, cfg, true));
                vr.extend(Self::extract_pass(right, width, height, cfg, true));
                Ok([vl, vr])
            }
        }
    }
}
