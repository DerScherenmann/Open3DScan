//! Modular reflective / NIR tracking marker detection and stereo triangulation stage.

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use scan_cal::ScannerCalibration;
use scan_cal::board::{
    CoarseBox, DetectedBlob, RetroDetectorTuning, TrackedStereoMatch, detect_nir_markers,
    detect_retro_markers, merge_adjacent_coarse_boxes, retro_marker_threshold,
    retro_markers_from_coarse_boxes, triangulate_nir_markers,
    triangulate_nir_markers_sized_tracked, triangulate_stereo_markers,
    triangulate_stereo_markers_sized_indexed,
};

use super::context::ComputeContext;
use super::profile::{MarkerConfig, StripeOrientation};

/// Maximum epipolar skew — reprojection distance in mm space — accepted for a stereo marker
/// pair. A former `epipolar_tol_px` config knob fed this gate in pixels (unit mismatch) and was
/// clamped to this value in the sized path the live backend uses; the named constant keeps both
/// triangulation paths on the same validated millimetre gate.
const MARKER_MAX_SKEW_MM: f64 = 0.6;

#[derive(Debug, Clone, Default)]
pub struct MarkerObservation {
    pub ir1_blobs: Vec<DetectedBlob>,
    pub ir2_blobs: Vec<DetectedBlob>,
    pub markers_3d: Vec<[f64; 3]>,
}

pub trait MarkerDetector: Send + Sync {
    /// `orientation` is the device laser stripe orientation; only the retro path uses it (the
    /// NIR modes never carry the blue laser). Ignore it in NIR implementations.
    fn detect_blobs(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
        cfg: &MarkerConfig,
        orientation: StripeOrientation,
    ) -> Vec<DetectedBlob>;

    fn triangulate_stereo(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<[f64; 3]>;

    /// Stereo triangulation with temporal pairing continuity. `ir1_ids`/`ir2_ids` are per-blob
    /// 2D track IDs (see `scan_slam::BlobTrackSet`); `prior` lists the previous frame's
    /// (IR1, IR2) track-ID pairs. Empty slices reduce this to the stateless triangulators.
    #[allow(clippy::too_many_arguments)]
    fn triangulate_stereo_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir1_ids: &[u32],
        ir2_blobs: &[DetectedBlob],
        ir2_ids: &[u32],
        prior: &[(u32, u32)],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<TrackedStereoMatch>;

    #[allow(clippy::too_many_arguments)]
    fn detect_and_triangulate(
        &self,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
        cfg: &MarkerConfig,
        orientation: StripeOrientation,
    ) -> MarkerObservation {
        let ir1_blobs = self.detect_blobs(ir1, width, height, cal, cfg, orientation);
        let ir2_blobs = self.detect_blobs(ir2, width, height, cal, cfg, orientation);
        let markers_3d = match cal {
            Some(c) if !ir1_blobs.is_empty() && !ir2_blobs.is_empty() => {
                self.triangulate_stereo(&ir1_blobs, &ir2_blobs, c, cfg)
            }
            _ => Vec::new(),
        };
        MarkerObservation {
            ir1_blobs,
            ir2_blobs,
            markers_3d,
        }
    }
}

#[derive(Debug, Default, Clone, Copy)]
pub struct CpuMarkerDetector;

impl MarkerDetector for CpuMarkerDetector {
    fn detect_blobs(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
        cfg: &MarkerConfig,
        orientation: StripeOrientation,
    ) -> Vec<DetectedBlob> {
        if cfg.use_nir_detector {
            detect_nir_markers(gray, width, height, cal, cfg.z_min_mm, cfg.z_max_mm)
        } else {
            detect_retro_markers(gray, width, height, &cfg.retro, orientation)
        }
    }

    fn triangulate_stereo(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<[f64; 3]> {
        if cfg.use_nir_detector {
            triangulate_nir_markers(ir1_blobs, ir2_blobs, cal, cfg.z_min_mm, cfg.z_max_mm)
        } else {
            triangulate_stereo_markers(
                ir1_blobs,
                ir2_blobs,
                cal,
                MARKER_MAX_SKEW_MM,
                cfg.z_min_mm,
                cfg.z_max_mm,
            )
        }
    }

    fn triangulate_stereo_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir1_ids: &[u32],
        ir2_blobs: &[DetectedBlob],
        ir2_ids: &[u32],
        prior: &[(u32, u32)],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<TrackedStereoMatch> {
        if cfg.use_nir_detector {
            triangulate_nir_markers_sized_tracked(
                ir1_blobs, ir1_ids, ir2_blobs, ir2_ids, prior, cal, cfg.z_min_mm, cfg.z_max_mm,
            )
        } else {
            triangulate_stereo_markers_sized_indexed(
                ir1_blobs,
                ir1_ids,
                ir2_blobs,
                ir2_ids,
                prior,
                cal,
                MARKER_MAX_SKEW_MM,
                cfg.z_min_mm,
                cfg.z_max_mm,
            )
        }
    }
}

/// Tile and fragment geometry of the WGSL coarse pass; must match `shaders/markers.wgsl`.
const TILE_W: u32 = 32;
const TILE_H: u32 = 8;
const K_COMP: usize = 16;
const REGION_WORDS: usize = 1 + 3 * K_COMP;
/// Hard cap on fragments merged per frame; merge is O(n²), so refuse the GPU path above it.
const MAX_FRAGMENTS: usize = 512;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MarkerUniform {
    width: u32,
    height: u32,
    hw: u32,
    hh: u32,
    threshold: u32,
    _pad: [u32; 3],
}

/// GPU-accelerated retro-marker detection: the Vulkan device performs coarse segmentation
/// (2×2 max-pool, threshold, laser-stripe suppression, per-tile connected components) and the
/// CPU merges cross-tile fragments and runs the shared full-resolution validation in
/// `scan_cal::retro_markers_from_coarse_boxes`, so results match `CpuMarkerDetector` exactly.
/// Falls back to CPU detection when the frame is too small, buffers are oversized, or the
/// kernel fails.
///
/// **Opt-in, not the default.** Benchmarked at 1920×1200 this is ~0.64× `CpuMarkerDetector`:
/// the synchronous round-trip (full-frame upload + sparse fragment readback + blocking poll)
/// costs ~2.1 ms, more than the ~1.3 ms CPU coarse segmentation it replaces (validation is
/// ~0.05 ms either way). `DepthPipeline::vulkan` therefore keeps markers on CPU. Enable this
/// via [`DepthPipeline::with_marker_detector`](crate::compute::DepthPipeline::with_marker_detector)
/// only once dispatch becomes async/pipelined or the frame is already GPU-resident.
pub struct VulkanMarkerDetector {
    ctx: Arc<ComputeContext>,
    pipeline: wgpu::ComputePipeline,
}

impl VulkanMarkerDetector {
    pub fn new(ctx: Arc<ComputeContext>) -> Self {
        let pipeline = ctx.create_pipeline(
            "scan-compute markers",
            include_str!("shaders/markers.wgsl"),
            "main",
        );
        Self { ctx, pipeline }
    }

    /// Decode per-tile fragments, merge touching ones, and validate at full resolution.
    fn coarse_fragments(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        tuning: &RetroDetectorTuning,
    ) -> Result<Vec<CoarseBox>, String> {
        if gray.len() < width as usize * height as usize {
            return Err("gray frame smaller than width*height".into());
        }
        let hw = width / 2;
        let hh = height / 2;
        if hw == 0 || hh == 0 || hw > 65535 || hh > 65535 {
            return Err("coarse dimensions exceed fragment packing".into());
        }
        let uniform = MarkerUniform {
            width,
            height,
            hw,
            hh,
            threshold: u32::from(retro_marker_threshold(gray, tuning)),
            _pad: [0; 3],
        };
        let grid_x = hw.div_ceil(TILE_W);
        let grid_y = hh.div_ceil(TILE_H);
        let out_words = grid_x as usize * grid_y as usize * REGION_WORDS;
        // The shader reads gray as little-endian u32 words; pad odd-length frames so the
        // final partial word is always inside the uploaded buffer.
        let padded;
        let input = if gray.len().is_multiple_of(4) {
            gray
        } else {
            padded = {
                let mut v = gray.to_vec();
                v.resize(v.len() + 4 - v.len() % 4, 0);
                v
            };
            &padded
        };
        let bytes = self
            .ctx
            .dispatch_2d(
                &self.pipeline,
                bytemuck::bytes_of(&uniform),
                input,
                out_words * 4,
                [grid_x, grid_y],
            )
            .map_err(|e| format!("marker coarse dispatch failed: {e}"))?;
        let words = bytemuck::cast_slice::<u8, u32>(&bytes);
        if words.len() < out_words {
            return Err("marker fragment readback too short".into());
        }
        let mut fragments = Vec::new();
        let mut tiles = 0usize;
        while tiles < words.len() / REGION_WORDS {
            let base = tiles * REGION_WORDS;
            if words[base] > K_COMP as u32 {
                return Err("shader wrote more fragments than K_COMP".into());
            }
            for j in 0..words[base] as usize {
                let lo_min = words[base + 1 + 3 * j];
                let lo_max = words[base + 2 + 3 * j];
                let area = words[base + 3 + 3 * j];
                fragments.push(CoarseBox {
                    min_x: (lo_min & 0xFFFF) as usize,
                    min_y: (lo_min >> 16) as usize,
                    max_x: (lo_max & 0xFFFF) as usize,
                    max_y: (lo_max >> 16) as usize,
                    area: area as usize,
                });
            }
            tiles += 1;
        }
        if fragments.len() > MAX_FRAGMENTS {
            return Err(format!(
                "marker fragments exceed merge budget: {}",
                fragments.len()
            ));
        }
        let mut merged = merge_adjacent_coarse_boxes(&fragments);
        // Same component-area filter the CPU coarse pass applies at flood time: a merged box
        // is one component (or a touch-merged pair), so its summed area must land in 3..=1500.
        merged.retain(|b| (3..=1500).contains(&b.area));
        Ok(merged)
    }
}

impl MarkerDetector for VulkanMarkerDetector {
    fn detect_blobs(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
        cfg: &MarkerConfig,
        orientation: StripeOrientation,
    ) -> Vec<DetectedBlob> {
        if cfg.use_nir_detector || width < 1280 || height < 800 {
            return CpuMarkerDetector.detect_blobs(gray, width, height, cal, cfg, orientation);
        }
        match self.coarse_fragments(gray, width, height, &cfg.retro) {
            Ok(boxes) => retro_markers_from_coarse_boxes(
                gray,
                width,
                height,
                retro_marker_threshold(gray, &cfg.retro),
                &boxes,
                orientation,
            ),
            Err(_) => detect_retro_markers(gray, width, height, &cfg.retro, orientation),
        }
    }

    fn triangulate_stereo(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<[f64; 3]> {
        CpuMarkerDetector.triangulate_stereo(ir1_blobs, ir2_blobs, cal, cfg)
    }

    fn triangulate_stereo_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir1_ids: &[u32],
        ir2_blobs: &[DetectedBlob],
        ir2_ids: &[u32],
        prior: &[(u32, u32)],
        cal: &ScannerCalibration,
        cfg: &MarkerConfig,
    ) -> Vec<TrackedStereoMatch> {
        CpuMarkerDetector
            .triangulate_stereo_sized(ir1_blobs, ir1_ids, ir2_blobs, ir2_ids, prior, cal, cfg)
    }
}
