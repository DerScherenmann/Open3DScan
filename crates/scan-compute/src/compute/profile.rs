//! Per-scanner & per-mode compute profiles and quirk configurations.

use scan_cal::board::RetroDetectorTuning;

// Laser stripe geometry lives in scan-cal so the marker mask cleanup shares the same type.
pub use scan_cal::model::StripeOrientation;

#[derive(Debug, Clone)]
pub struct StripeConfig {
    pub row_stride: u32,
    pub threshold_offset: u32,
    pub threshold_min: u32,
    pub threshold_max: u32,
    pub min_width_px: u32,
    pub max_width_px: u32,
    pub max_peaks_per_row: u32,
    pub orientation: StripeOrientation,
}

impl Default for StripeConfig {
    fn default() -> Self {
        Self {
            row_stride: 4,
            threshold_offset: 8,
            threshold_min: 16,
            threshold_max: 145,
            min_width_px: 1,
            max_width_px: 22,
            max_peaks_per_row: 32,
            orientation: StripeOrientation::Vertical,
        }
    }
}

#[derive(Debug, Clone)]
pub struct NirStereoConfig {
    pub stride: u32,
    /// Depth-search envelope of the NIR matcher, in mm. Wider than the 150–400 mm optimal
    /// working range (canonical: `scan_api::capabilities.working_distance_mm`, mirrored by
    /// `scan_slam::distance`): the matcher must keep searching while the HUD reports TOO FAR.
    pub z_min_mm: f32,
    pub z_max_mm: f32,
    pub min_zncc: f32,
    pub min_separation: f32,
    pub min_variance: f32,
    pub max_reverse_err_px: f32,
}

impl Default for NirStereoConfig {
    fn default() -> Self {
        Self {
            stride: 20,
            z_min_mm: 150.0,
            z_max_mm: 650.0,
            min_zncc: 0.8,
            min_separation: 0.08,
            min_variance: 200.0,
            max_reverse_err_px: 1.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct MarkerConfig {
    pub use_nir_detector: bool,
    /// Stereo-triangulation validity envelope, in mm. Wider than the 150–400 mm optimal
    /// working range (canonical: `scan_api::capabilities.working_distance_mm`, mirrored by
    /// `scan_slam::distance`): markers outside the optimal zone are still valid observations,
    /// they only change the HUD zone classification.
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub map_tol_mm: f64,
    /// Retro-path segmentation knobs (threshold offset + clamp); defaults are the validated
    /// Raptor values. The NIR detector derives its gates physically and needs no tuning.
    pub retro: RetroDetectorTuning,
}

impl Default for MarkerConfig {
    fn default() -> Self {
        Self {
            use_nir_detector: false,
            z_min_mm: 100.0,
            z_max_mm: 550.0,
            map_tol_mm: 2.5,
            retro: RetroDetectorTuning::default(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct TsdfConfig {
    pub voxel_size_mm: f32,
    pub truncation_voxels: f32,
    pub max_voxels: usize,
    pub prune_noise_voxels: bool,
}

impl Default for TsdfConfig {
    fn default() -> Self {
        Self {
            voxel_size_mm: 0.5,
            truncation_voxels: 2.0,
            max_voxels: scan_api::max_voxels_for_ram_mb(scan_api::DEFAULT_FUSION_RAM_MB),
            prune_noise_voxels: true,
        }
    }
}

impl TsdfConfig {
    /// Single source of truth for `(min_weight, min_obs_frames, min_component_tris)` shared by
    /// live viewport extraction, final surface publication, marker hole filling, and noise pruning.
    pub fn surface_filter(&self) -> (f32, u16, usize) {
        if self.prune_noise_voxels {
            (2.0, 2, 12)
        } else {
            (1.0, 1, 0)
        }
    }
}

#[derive(Debug, Clone)]
pub struct ScannerQuirks {
    pub world_origin_mm: [f64; 3],
    pub stereo_pair_tolerance_us: u64,
    pub marker_pose_max_age_us: i64,
    pub rgb_max_age_us: u64,
    pub imu_invert_y: bool,
}

impl Default for ScannerQuirks {
    fn default() -> Self {
        Self {
            world_origin_mm: [66.8, 0.0, 275.0],
            stereo_pair_tolerance_us: 5_000,
            marker_pose_max_age_us: 40_000,
            rgb_max_age_us: 100_000,
            imu_invert_y: true,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct ComputeProfile {
    pub stripes: StripeConfig,
    pub nir: NirStereoConfig,
    pub markers: MarkerConfig,
    pub tsdf: TsdfConfig,
    pub quirks: ScannerQuirks,
}
