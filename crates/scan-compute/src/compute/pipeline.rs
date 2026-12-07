//! Composable depth reconstruction, marker detection, and TSDF compute pipeline.
//!
//! Each stage is backed by a trait object (`StripeExtractor`, `StereoMatcher`,
//! `MarkerDetector`, `TsdfIntegrator`) driven by a per-scanner [`ComputeProfile`].
//! Individual stages can be swapped per scanner model or replaced with CPU reference
//! implementations for deterministic offline replay and testing.

use std::sync::Arc;

use scan_api::ScanMode;
use scan_cal::ScannerCalibration;
use scan_cal::board::{DetectedBlob, StereoMarker3D};
use scan_cal::triangulate::{
    TriangulatedLaserPoint, VerticalStripePeak, triangulate_stereo_laser_masked,
    triangulate_stereo_laser_masked_labeled,
};

use super::context::ComputeContext;
use super::markers::{CpuMarkerDetector, MarkerDetector, MarkerObservation};
use super::nir::{CpuNirMatcher, StereoMatcher, VulkanNirMatcher};
use super::profile::ComputeProfile;
use super::stripes::{CpuStripeExtractor, StripeExtractor, VulkanStripeExtractor};
use super::tsdf::{CpuTsdfIntegrator, TsdfIntegrator, VulkanTsdfIntegrator};

pub struct DepthPipeline {
    pub profile: ComputeProfile,
    stripes: Box<dyn StripeExtractor>,
    nir: Box<dyn StereoMatcher>,
    markers: Box<dyn MarkerDetector>,
    tsdf: Arc<dyn TsdfIntegrator>,
}

impl DepthPipeline {
    /// Build a Vulkan-accelerated pipeline using the given [`ComputeContext`] and [`ComputeProfile`].
    pub fn vulkan(ctx: Arc<ComputeContext>, profile: ComputeProfile) -> Self {
        Self {
            profile,
            stripes: Box::new(VulkanStripeExtractor::new(Arc::clone(&ctx))),
            nir: Box::new(VulkanNirMatcher::new(Arc::clone(&ctx))),
            markers: Box::new(CpuMarkerDetector),
            tsdf: Arc::new(VulkanTsdfIntegrator::new(ctx)),
        }
    }

    /// Build a deterministic CPU-only pipeline (no Vulkan device required).
    pub fn cpu_reference(profile: ComputeProfile) -> Self {
        Self {
            profile,
            stripes: Box::new(CpuStripeExtractor),
            nir: Box::new(CpuNirMatcher),
            markers: Box::new(CpuMarkerDetector),
            tsdf: Arc::new(CpuTsdfIntegrator),
        }
    }

    pub fn with_stripe_extractor(mut self, ext: Box<dyn StripeExtractor>) -> Self {
        self.stripes = ext;
        self
    }

    pub fn with_stereo_matcher(mut self, matcher: Box<dyn StereoMatcher>) -> Self {
        self.nir = matcher;
        self
    }

    pub fn with_marker_detector(mut self, det: Box<dyn MarkerDetector>) -> Self {
        self.markers = det;
        self
    }

    pub fn with_tsdf_integrator(mut self, tsdf: Box<dyn TsdfIntegrator>) -> Self {
        self.tsdf = Arc::from(tsdf);
        self
    }

    /// Share the active TSDF sampler so background fusion workers can run GPU/CPU
    /// TSDF sampling off the capture/tracking thread.
    pub fn tsdf_integrator(&self) -> Arc<dyn TsdfIntegrator> {
        Arc::clone(&self.tsdf)
    }

    pub fn extract_stripes_single(
        &self,
        gray: &[u8],
        width: u32,
        height: u32,
    ) -> Result<Vec<Vec<VerticalStripePeak>>, String> {
        self.stripes
            .extract_single(gray, width, height, &self.profile.stripes)
    }

    pub fn extract_stripes_stereo(
        &self,
        left: &[u8],
        right: &[u8],
        width: u32,
        height: u32,
    ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String> {
        self.stripes
            .extract_stereo(left, right, width, height, &self.profile.stripes)
    }

    pub fn detect_blobs(&self, gray: &[u8], width: u32, height: u32) -> Vec<DetectedBlob> {
        self.markers
            .detect_blobs(gray, width, height, &self.profile.markers)
    }

    pub fn triangulate_markers(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
    ) -> Vec<[f64; 3]> {
        self.markers
            .triangulate_stereo(ir1_blobs, ir2_blobs, cal, &self.profile.markers)
    }

    pub fn triangulate_markers_sized(
        &self,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
    ) -> Vec<StereoMarker3D> {
        self.markers
            .triangulate_stereo_sized(ir1_blobs, ir2_blobs, cal, &self.profile.markers)
    }

    pub fn detect_and_triangulate_markers(
        &self,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        cal: Option<&ScannerCalibration>,
    ) -> MarkerObservation {
        self.markers
            .detect_and_triangulate(ir1, ir2, width, height, cal, &self.profile.markers)
    }

    /// Reconstruct 3D points in the IR1 camera frame (mm) according to the active [`ScanMode`].
    pub fn reconstruct_depth(
        &self,
        mode: ScanMode,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        cal: &ScannerCalibration,
    ) -> Result<Vec<[f64; 3]>, String> {
        self.reconstruct_depth_masked(mode, ir1, ir2, width, height, &[], &[], cal, 100.0, 550.0)
    }

    /// Reconstruct 3D points while masking out retro-reflective marker blobs (preventing
    /// marker pointcloud discs) and using configurable `[z_min_mm, z_max_mm]` bounds for
    /// near/far working-distance telemetry.
    #[allow(clippy::too_many_arguments)]
    pub fn reconstruct_depth_masked(
        &self,
        mode: ScanMode,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        z_min_mm: f64,
        z_max_mm: f64,
    ) -> Result<Vec<[f64; 3]>, String> {
        match mode {
            ScanMode::BlueLaser7Line | ScanMode::BlueLaserCrossLines => {
                let [left, right] = self.extract_stripes_stereo(ir1, ir2, width, height)?;
                Ok(triangulate_stereo_laser_masked(
                    &left, &right, ir1_blobs, ir2_blobs, cal, z_min_mm, z_max_mm,
                ))
            }
            ScanMode::NirStructuredLight | ScanMode::NirBinned => self
                .nir
                .match_depth(ir1, ir2, width, height, cal, &self.profile.nir),
        }
    }

    /// Reconstruct 3D blue-laser points tagged with their calibrated `plane_index` and IR1 `row`.
    #[allow(clippy::too_many_arguments)]
    pub fn reconstruct_laser_points_masked(
        &self,
        ir1: &[u8],
        ir2: &[u8],
        width: u32,
        height: u32,
        ir1_blobs: &[DetectedBlob],
        ir2_blobs: &[DetectedBlob],
        cal: &ScannerCalibration,
        z_min_mm: f64,
        z_max_mm: f64,
    ) -> Result<Vec<TriangulatedLaserPoint>, String> {
        let [left, right] = self.extract_stripes_stereo(ir1, ir2, width, height)?;
        Ok(triangulate_stereo_laser_masked_labeled(
            &left, &right, ir1_blobs, ir2_blobs, cal, z_min_mm, z_max_mm,
        ))
    }

    pub fn tsdf_samples(
        &self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
    ) -> Result<Vec<[f32; 4]>, String> {
        self.tsdf
            .compute_samples(points, normals, &self.profile.tsdf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::compute::profile::{NirStereoConfig, StripeConfig, StripeOrientation};

    struct FixedStripeExtractor;
    impl StripeExtractor for FixedStripeExtractor {
        fn extract_single(
            &self,
            _gray: &[u8],
            _width: u32,
            _height: u32,
            _cfg: &StripeConfig,
        ) -> Result<Vec<Vec<VerticalStripePeak>>, String> {
            Ok(vec![vec![VerticalStripePeak {
                subpixel_col: 42.5,
                row: 0,
                peak_intensity: 250,
            }]])
        }

        fn extract_stereo(
            &self,
            left: &[u8],
            right: &[u8],
            width: u32,
            height: u32,
            cfg: &StripeConfig,
        ) -> Result<[Vec<Vec<VerticalStripePeak>>; 2], String> {
            Ok([
                self.extract_single(left, width, height, cfg)?,
                self.extract_single(right, width, height, cfg)?,
            ])
        }
    }

    #[test]
    fn cpu_pipeline_supports_custom_profile_and_stage_override() {
        let mut profile = ComputeProfile::default();
        profile.stripes.min_width_px = 3;
        profile.stripes.row_stride = 4;
        let pipeline = DepthPipeline::cpu_reference(profile);

        // 2-pixel stripe should be rejected when min_width_px == 3
        let mut gray = vec![0u8; 64 * 16];
        for y in 0..16 {
            gray[y * 64 + 20] = 200;
            gray[y * 64 + 21] = 200;
        }
        let peaks = pipeline.extract_stripes_single(&gray, 64, 16).unwrap();
        assert!(peaks.iter().all(Vec::is_empty));

        // 3-pixel stripe should be accepted
        for y in 0..16 {
            gray[y * 64 + 22] = 200;
        }
        let peaks = pipeline.extract_stripes_single(&gray, 64, 16).unwrap();
        assert_eq!(peaks[0].len(), 1);
        assert!((peaks[0][0].subpixel_col - 21.0).abs() < 1e-6);

        // Per-scanner stage override replaces extractor cleanly
        let overridden = pipeline.with_stripe_extractor(Box::new(FixedStripeExtractor));
        let custom = overridden.extract_stripes_single(&gray, 64, 16).unwrap();
        assert_eq!(custom[0][0].subpixel_col, 42.5);
    }

    #[test]
    fn cpu_tsdf_samples_match_exact_geometry() {
        let mut profile = ComputeProfile::default();
        profile.tsdf.voxel_size_mm = 1.0;
        profile.tsdf.truncation_voxels = 2.0;
        let pipeline = DepthPipeline::cpu_reference(profile);
        let samples = pipeline.tsdf_samples(&[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]]).unwrap();
        assert_eq!(samples.len(), 125);
        for [x, y, z, sdf] in samples {
            let d = [x + 0.5, y + 0.5, z + 0.5];
            let d_perp2 = d[0] * d[0] + d[1] * d[1];
            let valid = d_perp2 <= 1.25 * 1.25 && d[2].abs() <= 2.0;
            if valid {
                assert!((sdf - d[2] / 2.0).abs() < 1e-6);
            } else {
                assert_eq!(sdf, 2.0);
            }
        }
    }

    #[test]
    fn cpu_cross_grid_orientation_runs_both_passes() {
        let mut profile = ComputeProfile::default();
        profile.stripes.orientation = StripeOrientation::CrossGrid;
        let pipeline = DepthPipeline::cpu_reference(profile);
        let mut img = vec![0u8; 32 * 32];
        for i in 0..32 {
            for w in 10..13 {
                img[i * 32 + w] = 220; // vertical stripe
                img[w * 32 + i] = 220; // horizontal stripe
            }
        }
        let [l, r] = pipeline.extract_stripes_stereo(&img, &img, 32, 32).unwrap();
        assert_eq!(l.len(), 16); // 8 horizontal rows + 8 vertical cols
        assert_eq!(r.len(), 16);
        assert!(l.iter().any(|row| !row.is_empty()));
    }

    #[test]
    fn dark_surface_dim_stripes_extracted_next_to_bright_table_without_step_edge_artifacts() {
        let pipeline = DepthPipeline::cpu_reference(ComputeProfile::default());
        let (w, h) = (160usize, 16usize);
        let mut gray = vec![6u8; w * h];
        for y in 0..h {
            // Bright white table on the right half (x >= 90): must not raise threshold on the dark object
            // and must not produce a false stripe at the x = 90 step edge.
            for x in 90..w {
                gray[y * w + x] = 200;
            }
            // Dim 3-px blue laser line on matte black object (peak 42 DN over 6 DN background)
            gray[y * w + 30] = 20;
            gray[y * w + 31] = 42;
            gray[y * w + 32] = 28;
            // Very dim 1-px core laser line on matte black object (peak 30 DN, asymmetric shoulders)
            gray[y * w + 65] = 16;
            gray[y * w + 66] = 30;
            gray[y * w + 67] = 11;
            // Bright laser line on the white table (peak 250 DN over 200 DN background)
            gray[y * w + 125] = 235;
            gray[y * w + 126] = 250;
            gray[y * w + 127] = 235;
        }
        let peaks = pipeline.extract_stripes_single(&gray, w as u32, h as u32).unwrap();
        assert_eq!(peaks[0].len(), 3, "expected 3 true stripes, got {:?}", peaks[0]);
        assert!((peaks[0][0].subpixel_col - 31.1).abs() < 0.25, "{:?}", peaks[0][0]);
        assert_eq!(peaks[0][0].peak_intensity, 42);
        // 1-px core should be sub-pixel shifted slightly left of 66.0 due to brighter left shoulder (16 vs 11)
        assert!(
            peaks[0][1].subpixel_col > 65.5 && peaks[0][1].subpixel_col < 66.0,
            "{:?}",
            peaks[0][1]
        );
        assert_eq!(peaks[0][1].peak_intensity, 30);
        assert!((peaks[0][2].subpixel_col - 126.0).abs() < 1e-6, "{:?}", peaks[0][2]);
    }

    #[test]
    #[ignore = "requires a Vulkan device"]
    fn vulkan_pipeline_matches_cpu_reference_and_reuses_buffers() {
        let ctx = Arc::new(pollster::block_on(ComputeContext::new_vulkan()).unwrap());
        let profile = ComputeProfile {
            nir: NirStereoConfig {
                stride: 8,
                ..Default::default()
            },
            ..Default::default()
        };
        let gpu = DepthPipeline::vulkan(Arc::clone(&ctx), profile.clone());
        let cpu = DepthPipeline::cpu_reference(profile);

        // Odd image sizes exercise packed bytes across camera boundary
        let (w, h) = (65usize, 17usize);
        let mut left = vec![0u8; w * h];
        let mut right = vec![100u8; w * h];
        for y in 0..h {
            for x in 20..24 {
                left[y * w + x] = 200;
                right[y * w + x + 8] = 220;
            }
        }
        let gpu_stripes = gpu
            .extract_stripes_stereo(&left, &right, w as u32, h as u32)
            .unwrap();
        let cpu_stripes = cpu
            .extract_stripes_stereo(&left, &right, w as u32, h as u32)
            .unwrap();
        for cam in 0..2 {
            assert_eq!(gpu_stripes[cam].len(), cpu_stripes[cam].len());
            for (g_row, c_row) in gpu_stripes[cam].iter().zip(&cpu_stripes[cam]) {
                assert_eq!(g_row.len(), c_row.len());
                for (gp, cp) in g_row.iter().zip(c_row) {
                    assert!((gp.subpixel_col - cp.subpixel_col).abs() < 0.001);
                    assert_eq!(gp.row, cp.row);
                }
            }
        }
        let capacity = ctx.output_buffer_capacity().unwrap();
        let empty = gpu
            .extract_stripes_stereo(&[0; 64 * 8], &[0; 64 * 8], 64, 8)
            .unwrap();
        assert!(empty.iter().flatten().all(Vec::is_empty));
        assert_eq!(ctx.output_buffer_capacity().unwrap(), capacity);

        // NIR stereo parity
        let k = scan_cal::CameraIntrinsics {
            width: 128,
            height: 64,
            fx: 100.0,
            fy: 100.0,
            cx: 64.0,
            cy: 32.0,
        };
        let cal = scan_cal::ScannerCalibration {
            ir1_intrinsics: k,
            ir2_intrinsics: scan_cal::CameraIntrinsics { cx: 72.0, ..k },
            rgb_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: scan_cal::RigidTransform {
                translation: [-20.0, 0.0, 0.0],
                ..Default::default()
            },
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        };
        let mut seed = 17u32;
        let left_nir: Vec<u8> = (0..128 * 64)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed >> 24) as u8
            })
            .collect();
        let mut right_nir = vec![0u8; 128 * 64];
        for y in 0..64 {
            for x in 2..128 {
                right_nir[y * 128 + x - 2] = left_nir[y * 128 + x];
            }
        }
        let gpu_pts = gpu
            .reconstruct_depth(
                ScanMode::NirStructuredLight,
                &left_nir,
                &right_nir,
                128,
                64,
                &cal,
            )
            .unwrap();
        let cpu_pts = cpu
            .reconstruct_depth(
                ScanMode::NirStructuredLight,
                &left_nir,
                &right_nir,
                128,
                64,
                &cal,
            )
            .unwrap();
        assert_eq!(gpu_pts.len(), cpu_pts.len());
        assert!(gpu_pts.len() > 50);
        for (a, e) in gpu_pts.iter().zip(&cpu_pts) {
            for i in 0..3 {
                assert!((a[i] - e[i]).abs() < 0.01, "{a:?} {e:?}");
            }
        }

        // TSDF parity
        let gpu_tsdf = gpu.tsdf_samples(&[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]]).unwrap();
        let cpu_tsdf = cpu.tsdf_samples(&[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]]).unwrap();
        assert_eq!(gpu_tsdf.len(), cpu_tsdf.len());
        for (a, e) in gpu_tsdf.iter().zip(&cpu_tsdf) {
            for i in 0..4 {
                assert!((a[i] - e[i]).abs() < 1e-6);
            }
        }
    }
}
