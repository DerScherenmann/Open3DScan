//! Pure data structures shared between the `raptor-app` UI/viewport and backend implementations.

use std::path::PathBuf;

mod paint;
pub use paint::*;

use crate::resolution::ResolutionMode;

/// Stable identifier for a discovered physical or virtual 3D scanner.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ScannerId(pub String);

impl std::fmt::Display for ScannerId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

/// Unique handle for a point cloud, mesh, CAD reference, primitive, or cross-section in the scene.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SceneNodeId(pub u64);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanMode {
    BlueLaser7Line,
    BlueLaserCrossLines,
    NirStructuredLight,
    NirBinned,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingMode {
    Marker,
    Geometry,
    Texture,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingHealth {
    Idle,
    Locked,
    Degraded,
    Lost,
}

/// Specific reason the latest frame failed to register, mirroring the reference
/// SDK's per-frame tracking-failure taxonomy (`OBScanTrackingStatus`: ambiguous
/// plane, insufficient valid points, textureless, markerless, moving too fast).
/// `None` while tracking is healthy, or when the loss cause is already reported
/// through the error log (fusion/pipeline errors).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackingIssue {
    /// Too few points, or too few verified correspondences, to register.
    InsufficientPoints,
    /// The scene offers no speckle/texture for ZNCC to match (dark, glossy or
    /// featureless field of view).
    Textureless,
    /// Marker tracking is required but no marker pose could be derived.
    Markerless,
    /// The visible surface does not constrain all 6 DoF (planar or sliding).
    AmbiguousPlane,
    /// A good fit exists but the scanner moved further than the per-frame step
    /// budget allows.
    MovingTooFast,
}

/// Aggregate working-distance advice derived from the visible stereo markers —
/// the reference SDK reports this per marker (`OBScanMarkerStatus`:
/// NORMAL / TOO_CLOSE / TOO_FAR) and color-codes the rendered markers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MarkerDistanceAdvice {
    #[default]
    Unknown,
    Normal,
    TooClose,
    TooFar,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanSessionState {
    Disconnected,
    Ready,
    Scanning,
    Paused,
}

/// Hardware feature & operating envelope descriptor reported by a scanner driver.
#[derive(Debug, Clone, PartialEq)]
pub struct ScannerCapabilities {
    pub supported_modes: Vec<ScanMode>,
    pub supported_tracking: Vec<TrackingMode>,
    pub has_imu: bool,
    pub has_rgb: bool,
    pub has_physical_buttons: bool,
    pub laser_power_supported: bool,
    pub exposure_range_us: (u32, u32),
    /// Safe auto-exposure `[min_us, max_us]` window in blue-laser modes.
    pub ae_laser_range_us: (u32, u32),
    /// Safe auto-exposure maximum (µs) in NIR structured-light modes.
    pub ae_nir_max_us: u32,
    /// IR camera sensor gain range (V4L2 units, e.g. `1000..=15000` for `1.0x..=15.0x`).
    pub gain_range: (u32, u32),
    /// Optimal working distance `[min_mm, max_mm]` (e.g. `[150.0, 400.0]` for Raptor).
    /// Defaults mirror the canonical compile-time range in `scan_slam::distance`
    /// (`OPTIMAL_MIN_MM`/`OPTIMAL_MAX_MM`, `HIST_MIN_MM`/`HIST_MAX_MM`); these runtime values
    /// are what backend telemetry and the distance HUD derive from.
    pub working_distance_mm: [f32; 2],
    /// Distance histogram bar bounds `[min_mm, max_mm]` (e.g. `[100.0, 500.0]`).
    pub distance_bar_range_mm: [f32; 2],
    /// Per-mode optimal working distance `[min_mm, max_mm]` overrides from the device profile.
    pub mode_working_distance_mm: Vec<(ScanMode, [f32; 2])>,
    /// Distance (mm) from the stereo optical baseline plane to the scanner's front glass/housing.
    pub optical_to_front_mm: f32,
}

impl ScannerCapabilities {
    /// Update active `working_distance_mm` and `distance_bar_range_mm` for `mode` if the
    /// scanner profile defines mode-specific depth bounds.
    pub fn apply_mode_distance_bounds(&mut self, mode: ScanMode) {
        if let Some(&(_, [lo, hi])) = self.mode_working_distance_mm.iter().find(|(m, _)| *m == mode)
        {
            self.working_distance_mm = [lo, hi];
            self.distance_bar_range_mm = [(lo - 50.0).max(50.0), hi + 100.0];
        }
    }
}

impl Default for ScannerCapabilities {
    fn default() -> Self {
        Self {
            supported_modes: vec![
                ScanMode::BlueLaser7Line,
                ScanMode::NirStructuredLight,
                ScanMode::NirBinned,
            ],
            supported_tracking: vec![
                TrackingMode::Marker,
                TrackingMode::Geometry,
                TrackingMode::Texture,
            ],
            has_imu: true,
            has_rgb: true,
            has_physical_buttons: true,
            laser_power_supported: false,
            exposure_range_us: (100, 12000),
            ae_laser_range_us: (1000, 3000),
            ae_nir_max_us: 3000,
            gain_range: (1000, 15000),
            working_distance_mm: [150.0, 400.0],
            distance_bar_range_mm: [100.0, 500.0],
            mode_working_distance_mm: Vec::new(),
            optical_to_front_mm: 0.0,
        }
    }
}

/// Summary of a discovered scanner exposed to the UI for multi-scanner selection.
#[derive(Debug, Clone, PartialEq)]
pub struct DiscoveredScannerInfo {
    pub id: ScannerId,
    pub driver_id: String,
    pub product_name: String,
    pub usb_speed_mbps: String,
    pub verified: bool,
    pub capabilities: ScannerCapabilities,
}

/// Estimated memory footprint per sparse TSDF voxel in `HashMap<[i32; 3], Voxel>` (bytes).
pub const BYTES_PER_TSDF_VOXEL: usize = 64;
/// Default TSDF fusion RAM budget in MiB (2 GiB -> ~33.6M voxels).
pub const DEFAULT_FUSION_RAM_MB: u32 = 2048;
/// Minimum configurable TSDF fusion RAM budget in MiB (256 MiB -> ~4.2M voxels).
pub const FUSION_RAM_MIN_MB: u32 = 256;
/// Manual input bound; actual allocation is constrained by system headroom.
pub const FUSION_RAM_MAX_MB: u32 = u32::MAX;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum NoiseFilter { Off, #[default] Classic, Adaptive, Strict }

impl NoiseFilter {
    pub fn thresholds(self) -> (f32,u16,usize) {
        match self {
            Self::Off => (1.,1,0),
            Self::Classic => (2.,2,12),
            Self::Adaptive => (2.,2,0), // local support; no face threshold for point clouds
            Self::Strict => (3.,3,12),
        }
    }
}

/// Convert a fusion RAM budget in MiB to a maximum TSDF voxel count.
pub fn max_voxels_for_ram_mb(ram_mb: u32) -> usize {
    let clamped = ram_mb.clamp(FUSION_RAM_MIN_MB, FUSION_RAM_MAX_MB) as usize;
    clamped.saturating_mul(1024 * 1024 / BYTES_PER_TSDF_VOXEL)
}

/// Operator guidance when manual exposure is under- or over-exposed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ExposureHint {
    #[default]
    Optimal,
    TooDark,
    TooBright,
}

#[test]
fn p6_filter_thresholds_and_large_budget() {
    assert_eq!(NoiseFilter::Adaptive.thresholds(),(2.0,2,0));
    assert_eq!(NoiseFilter::Classic.thresholds(),(2.0,2,12));
    assert_eq!(NoiseFilter::Strict.thresholds(),(3.0,3,12));
    assert_eq!(NoiseFilter::Off.thresholds(),(1.0,1,0));
    assert!(max_voxels_for_ram_mb(16384)>max_voxels_for_ram_mb(8192));
}

/// Configurable action bound to a physical CR-Scan Raptor button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScannerButtonAction {
    ToggleDetail,
    DetailOnly,
    BaseOnly,
    None,
    StartPauseScan,
    StopScan,
    ExposureUp,
    ExposureDown,
    GainUp,
    GainDown,
    MarkerSensitivityUp,
    MarkerSensitivityDown,
    LaserSensitivityUp,
    LaserSensitivityDown,
    ToggleAutoExposure,
    AutoExposeOnce,
    ZoomIn,
    ZoomOut,
}

impl ScannerButtonAction {
    pub const ALL: [Self; 18] = [
        Self::ToggleDetail, Self::DetailOnly, Self::BaseOnly,
        Self::None,
        Self::StartPauseScan,
        Self::StopScan,
        Self::ExposureUp,
        Self::ExposureDown,
        Self::GainUp,
        Self::GainDown,
        Self::MarkerSensitivityUp,
        Self::MarkerSensitivityDown,
        Self::LaserSensitivityUp,
        Self::LaserSensitivityDown,
        Self::ToggleAutoExposure,
        Self::AutoExposeOnce,
        Self::ZoomIn,
        Self::ZoomOut,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::None => "Disabled",
            Self::StartPauseScan => "Start / Pause Scan",
            Self::StopScan => "Stop / Finish Scan",
            Self::ExposureUp => "Exposure +",
            Self::ExposureDown => "Exposure −",
            Self::GainUp => "Gain +500",
            Self::GainDown => "Gain −500",
            Self::MarkerSensitivityUp => "Marker Threshold +10",
            Self::MarkerSensitivityDown => "Marker Threshold −10",
            Self::LaserSensitivityUp => "Laser Threshold +5",
            Self::LaserSensitivityDown => "Laser Threshold −5",
            Self::ToggleAutoExposure => "Toggle Auto-Exposure",
            Self::AutoExposeOnce => "One-Shot Auto-Exposure (1×)",
            Self::ZoomIn => "Viewport Zoom In",
            Self::ZoomOut => "Viewport Zoom Out",
            Self::ToggleDetail => "Voxel: Umschalten",
            Self::DetailOnly => "Voxel: Detail",
            Self::BaseOnly => "Voxel: Grundgröße",
        }
    }

    pub fn as_key(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::StartPauseScan => "start_pause",
            Self::StopScan => "stop_scan",
            Self::ExposureUp => "exposure_up",
            Self::ExposureDown => "exposure_down",
            Self::GainUp => "gain_up",
            Self::GainDown => "gain_down",
            Self::MarkerSensitivityUp => "marker_up",
            Self::MarkerSensitivityDown => "marker_down",
            Self::LaserSensitivityUp => "laser_up",
            Self::LaserSensitivityDown => "laser_down",
            Self::ToggleAutoExposure => "toggle_ae",
            Self::AutoExposeOnce => "ae_once",
            Self::ZoomIn => "zoom_in",
            Self::ZoomOut => "zoom_out",
            Self::ToggleDetail => "toggle_detail",
            Self::DetailOnly => "detail_only",
            Self::BaseOnly => "base_only",
        }
    }

    pub fn from_key(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|a| a.as_key() == s)
    }
}

/// User-configurable mapping for the CR-Scan Raptor's 5 physical buttons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonMappingConfig {
    pub center_short: ScannerButtonAction,
    /// Triggered by the scanner's hardware long-press HID event (`action == 2`, ~1.5–2 s).
    pub center_long: ScannerButtonAction,
    pub brightness_up: ScannerButtonAction,
    pub brightness_down: ScannerButtonAction,
    pub zoom_in: ScannerButtonAction,
    pub zoom_out: ScannerButtonAction,
    /// Step size in microseconds for `ExposureUp` / `ExposureDown` (`50..=1000`).
    pub exposure_step_us: u32,
    /// Optional software double-press on the center button to stop the scan.
    pub center_double_press_stop: bool,
    /// Maximum gap between two short presses (ms, `250..=1000`) to count as double-press.
    pub double_press_ms: u32,
}

impl Default for ButtonMappingConfig {
    fn default() -> Self {
        Self {
            center_short: ScannerButtonAction::StartPauseScan,
            center_long: ScannerButtonAction::StopScan,
            brightness_up: ScannerButtonAction::ExposureUp,
            brightness_down: ScannerButtonAction::ExposureDown,
            zoom_in: ScannerButtonAction::ZoomIn,
            zoom_out: ScannerButtonAction::ZoomOut,
            exposure_step_us: 200,
            center_double_press_stop: false,
            double_press_ms: 450,
        }
    }
}

/// Live marker, laser-stripe, and voxel sensitivity tuning (adjustable during armed preview).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectionTuning {
    /// Minimum IR brightness (DN, `16..=220`) for retro-reflective marker detection.
    /// Raise to suppress false markers on shiny/bright part surfaces.
    pub marker_threshold_min: u8,
    /// Local contrast offset (DN, `4..=80`) above background for retro-marker detection.
    pub marker_threshold_offset: u8,
    /// Minimum IR brightness (DN, `8..=120`) for blue-laser stripe extraction.
    pub laser_threshold_min: u32,
    /// Local contrast offset (DN, `4..=40`) above row median for laser stripes.
    pub laser_threshold_offset: u32,
    /// Live TSDF fusion voxel size in mm (`0.02..=2.00` via `scan_api::resolution`;
    /// values below 0.10 mm are experimental and capped by the voxel memory budget).
    pub live_voxel_mm: f32,
}

impl Default for DetectionTuning {
    fn default() -> Self {
        Self {
            marker_threshold_min: 28,
            marker_threshold_offset: 14,
            laser_threshold_min: 16,
            laser_threshold_offset: 8,
            live_voxel_mm: 0.5,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct LiveAdaptiveStats {
    pub shift_rejections: usize,
    pub coarse_mm: f32,
    pub fine_mm: f32,
    pub coarse_cells: usize,
    pub fine_cells: usize,
    pub retained_points: usize,
    pub reduced_points: usize,
    pub cached_points: usize,
    pub capacity_limited: bool,
}

/// Indexed by the current global map slot, not a persistent marker identity.
#[derive(Debug, Clone)]
pub struct MarkerAssessment {
    pub trusted: bool,
    pub score: Option<u8>,
    pub samples: u32,
    pub position_rms_mm: Option<f64>,
    pub spacing_rms_mm: Option<f64>,
    pub reprojection_rms_px: Option<f64>,
    pub views: u32,
}

/// IR2 block-alignment check, not a general scanner accuracy rating.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StereoIntegrity {
    #[default]
    Idle,
    Stable,
    Corrected,
    Invalid,
}

/// A validated idle read. Keep firmware slot indices; optional zeros mean no reading.
#[derive(Debug, Clone)]
pub struct IdleTemperature {
    pub at: std::time::Instant,
    pub slots_c: [f32; 10],
}

#[derive(Debug, Clone)]
pub struct DeviceStatus {
    pub manual_mode: bool,
    pub detail_active: bool,
    pub live_resolution: ResolutionMode,
    pub live_adaptive_stats: Option<LiveAdaptiveStats>,
    pub live_voxels: Option<LiveVoxelPreview>,
    pub connected: bool,
    pub active_scanner_id: Option<ScannerId>,
    /// Loaded mode, factory geometry and any applied CBR1 differences. Empty if unavailable.
    pub factory_calibration_text: String,
    pub driver_id: String,
    pub product_name: String,
    pub firmware_version: String,
    pub hardware_version: String,
    pub sdk_version: String,
    pub usb_speed_mbps: String,
    pub capabilities: ScannerCapabilities,
    pub scan_mode: ScanMode,
    pub tracking_mode: TrackingMode,
    pub color_mapping: bool,
    pub session_state: ScanSessionState,
    pub idle_start_enabled: bool,
    pub quiet_fan: bool,
    /// Only present while the quiet-mode safety monitor is running.
    pub idle_temperatures: Option<std::sync::Arc<Vec<IdleTemperature>>>,
    /// Aiming may already be illuminated; no fresh decoded stereo pair yet.
    pub waiting_for_stereo: bool,
    pub tracking_health: TrackingHealth,
    pub marker_assessments: Vec<MarkerAssessment>,
    pub hybrid_tracking: bool,
    pub hybrid_bridges: u64,
    pub hybrid_checks: u64,
    pub hybrid_vetoes: u64,
    pub laser_enabled: bool,
    /// Low seven bits select calibrated planes for preview and fusion, not emission.
    pub blue_line_mask: u8,
    /// None follows tracking mode.
    pub blue_marker_light: Option<bool>,
    /// `0..=4`
    pub laser_power: u8,
    /// `0..=6`
    pub led_level: u8,
    /// 12 white illumination/texture LEDs (`0` = off, `1..=4` = brightness)
    pub white_led_level: u8,
    /// Automatic closed-loop exposure & gain control (enabled by default).
    pub auto_exposure: bool,
    /// Live exposure metering hint (surfaced to the operator when manual exposure is active).
    pub exposure_hint: ExposureHint,
    /// Exposure in microseconds (`100..=12000`)
    pub exposure_us: u32,
    /// IR sensor gain in V4L2 units (`1000..=15000`, where `1000` = `1.0x`)
    pub gain: u32,
    pub fusion_ram_auto: bool,
    pub reserve_pct: u8,
    pub volume_budget_mb: u32,
    pub available_mb: u64,
    pub process_rss_mb: u64,
    pub memory_blocked: bool,
    pub noise_filter: NoiseFilter,
    /// User-entered manual limit in MiB.
    pub fusion_ram_mb: u32,
    /// Periodically evict stale single-hit (`weight < 2`) noise voxels during fusion
    pub prune_noise_voxels: bool,
    /// Live marker/laser/voxel sensitivity tuning.
    pub tuning: DetectionTuning,
    /// Physical scanner button mappings.
    pub button_config: ButtonMappingConfig,
    pub fps: f32,
    pub dropped_packets: u64,
    pub rejected_frames: u64,
    pub ir1_missing_estimate: u64,
    pub skipped_fusion: u64,
    pub unpaired_frames: u64,
    pub stereo_integrity: StereoIntegrity,
    pub ir2_corrected: u64,
    pub stereo_blocked: u64,
    /// Median target distance in mm (optimal Raptor range: 150..400 mm)
    pub working_distance_mm: Option<f32>,
    /// Why the latest frame failed to register (see [`TrackingIssue`]); cleared
    /// whenever registration succeeds.
    pub tracking_issue: Option<TrackingIssue>,
    /// Working-distance guidance from the visible stereo markers (see
    /// [`MarkerDistanceAdvice`]).
    pub marker_distance_advice: MarkerDistanceAdvice,
    /// 16-bin normalized distance histogram across the scanner's distance bar range
    pub distance_histogram: [f32; 16],
    pub total_points: usize,
    pub detected_markers: usize,
    pub imu_temp_c: Option<f32>,
}

impl DeviceStatus {
    pub fn set_memory_policy(&mut self, automatic: bool, manual_mb: u32, reserve_pct: u8) {
        self.fusion_ram_auto = automatic;
        self.fusion_ram_mb = manual_mb.max(FUSION_RAM_MIN_MB);
        self.reserve_pct = reserve_pct.clamp(10,40);
    }
}

impl Default for DeviceStatus {
    fn default() -> Self {
        Self {
            connected: false,
            active_scanner_id: None,
            factory_calibration_text: String::new(),
            driver_id: "creality-raptor".into(),
            product_name: "CR-Scan Raptor".into(),
            firmware_version: "—".into(),
            hardware_version: "—".into(),
            sdk_version: "—".into(),
            usb_speed_mbps: "—".into(),
            capabilities: ScannerCapabilities::default(),
            scan_mode: ScanMode::BlueLaser7Line,
            tracking_mode: TrackingMode::Marker,
            color_mapping: false,
            session_state: ScanSessionState::Disconnected,
            idle_start_enabled: false,
            quiet_fan: false,
            idle_temperatures: None,
            waiting_for_stereo: false,
            tracking_health: TrackingHealth::Idle,
            laser_enabled: false,
            blue_line_mask: 0x7f,
            marker_assessments: Vec::new(),
            hybrid_tracking: false,
            hybrid_bridges: 0,
            hybrid_checks: 0,
            hybrid_vetoes: 0,
            blue_marker_light: None,
            laser_power: 4,
            led_level: 0,
            white_led_level: 0,
            auto_exposure: true,
            exposure_hint: ExposureHint::Optimal,
            exposure_us: 2403,
            gain: 1000,
            fusion_ram_auto: true,
            reserve_pct: 20,
            volume_budget_mb: DEFAULT_FUSION_RAM_MB,
            available_mb: 0,
            process_rss_mb: 0,
            memory_blocked: false,
            noise_filter: NoiseFilter::default(),
            fusion_ram_mb: DEFAULT_FUSION_RAM_MB,
            prune_noise_voxels: true,
            tuning: DetectionTuning::default(),
            manual_mode: false,
            detail_active: false,
            live_resolution: ResolutionMode::Fixed { voxel_mm: 0.5 },
            live_adaptive_stats: None,
            live_voxels: None,
            button_config: ButtonMappingConfig::default(),
            fps: 0.0,
            dropped_packets: 0,
            rejected_frames: 0,
            ir1_missing_estimate: 0,
            skipped_fusion: 0,
            unpaired_frames: 0,
            stereo_integrity: StereoIntegrity::Idle,
            ir2_corrected: 0,
            stereo_blocked: 0,
            working_distance_mm: None,
            tracking_issue: None,
            marker_distance_advice: MarkerDistanceAdvice::default(),
            distance_histogram: [0.0; 16],
            total_points: 0,
            detected_markers: 0,
            imu_temp_c: None,
        }
    }
}

/// RGBA8 camera thumbnail for the live IR1 / IR2 / RGB picture-in-picture panel.
#[derive(Debug, Clone)]
pub struct CameraPreviewFrame {
    pub width: u32,
    pub height: u32,
    pub rgba8: Vec<u8>,
    pub timestamp_us: i64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneNodeKind {
    PointCloud,
    Mesh,
    CadReference,
    FittedPrimitive,
    CrossSection,
}

#[derive(Debug, Clone)]
pub struct SceneNode {
    pub id: SceneNodeId,
    pub name: String,
    pub kind: SceneNodeKind,
    pub visible: bool,
    pub locked: bool,
    pub vertex_count: usize,
    pub triangle_count: usize,
    /// `[min_xyz, max_xyz]` in millimeters.
    pub bounds_mm: [[f32; 3]; 2],
    /// Column-major 4x4 model matrix.
    pub transform: [[f32; 4]; 4],
}

impl SceneNode {
    /// World +Z expressed in the rigid node frame (column-major Rᵀ · Z).
    /// Translation cancels: floor picks, distances and stored planes stay local.
    pub fn floor_up_local(&self) -> [f32; 3] {
        [self.transform[0][2], self.transform[1][2], self.transform[2][2]]
    }
}

/// Flat GPU-ready point cloud buffers (zero-copy upload to `wgpu` storage/vertex buffers).
#[derive(Debug, Clone, Default)]
pub struct PointCloudBuffer {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors_rgba: Vec<[u8; 4]>,
    /// Optional signed deviation in mm for Scan-to-CAD heatmap rendering.
    pub deviation_mm: Option<Vec<f32>>,
    /// Optional per-point scan quality/confidence in `0.0..=1.0` (light blue -> orange).
    pub quality: Option<Vec<f32>>,
    /// Per-point selection flags (highlighted in red in the 3D viewport).
    pub selected: Vec<bool>,
    /// Per-scan 3D tracking markers in the cloud's coordinate frame.
    pub markers: Vec<DetectedMarker>,
    /// Nominal spacing between adjacent points in mm (e.g. TSDF `voxel_size_mm`), or `0.0` if unknown.
    pub point_spacing_mm: f32,
    /// Number of leading points guaranteed bit-identical to `revision - 1` (enables incremental GPU upload).
    pub unchanged_prefix_len: usize,
    /// Incremented whenever buffers mutate so the renderer knows when to re-upload.
    pub revision: u64,
}

impl PointCloudBuffer {
    /// Only index quality by point when the two arrays belong to the same layout.
    pub fn aligned_quality(&self) -> Option<&[f32]> {
        self.quality
            .as_deref()
            .filter(|q| q.len() == self.positions.len())
    }
}

/// Flat GPU-ready triangle/quad mesh buffers.
#[derive(Debug, Clone, Default)]
pub struct MeshBuffer {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors_rgba: Vec<[u8; 4]>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<[u32; 3]>,
    /// Optional quad faces (direct dual-grid output). The renderer triangulates
    /// quads on upload; exporters write them as quad faces where supported.
    pub quad_indices: Option<Vec<[u32; 4]>>,
    pub deviation_mm: Option<Vec<f32>>,
    pub revision: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum SelectionTool {
    #[default]
    None,
    Box,
    Lasso,
    ConnectedBody,
    Brush {
        radius_px: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShadingMode {
    Solid,
    Wireframe,
    VertexColor,
    Textured,
    Matcap,
    DeviationHeatmap,
    #[default]
    ScanQuality,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshParams {
    /// Voxel resolution mode for TSDF fusion: fixed 0.02–2.00 mm via
    /// `scan_api::resolution`, or adaptive bounds (interfaces prepared, fusion not yet
    /// implemented — backends refuse adaptive requests explicitly instead of silently
    /// falling back). Mesh names, logs, and metadata must report the *effective*
    /// resolution, not the requested one.
    pub resolution: ResolutionMode,
    /// Require one closed, outward oriented, intersection-free volume or fail.
    pub watertight: bool,
    /// Legacy preset data only; the fixed TSDF route is not Poisson meshing.
    pub poisson_depth: u32,
}

impl Default for MeshParams {
    fn default() -> Self {
        Self {
            resolution: ResolutionMode::Fixed { voxel_mm: 0.1 },
            watertight: false,
            poisson_depth: 9,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoleFillParams {
    pub max_perimeter_mm: f32,
    pub curvature_continuous: bool,
}

impl Default for HoleFillParams {
    fn default() -> Self {
        Self {
            max_perimeter_mm: 40.0,
            curvature_continuous: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DecimateParams {
    /// Fraction of triangles to keep (`0.01..=1.0`).
    pub keep_ratio: f32,
    pub preserve_sharp_edges: bool,
}

impl Default for DecimateParams {
    fn default() -> Self {
        Self {
            keep_ratio: 0.5,
            preserve_sharp_edges: true,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlignMethod {
    AutoFeature,
    MarkerBased,
    ManualThreePoint,
    GlobalBundleRefine,
}

/// Coordinate system alignment operation baked into a point cloud or mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CoordAlignAction {
    /// CAD PCA: longest axis along X, thinnest along Z.
    AutoPcaXy { place_on_xy: bool, center_xy: bool },
    /// Picked plane to Z=0, P1→P2 along X. Orient toward world +Z before flipping.
    PlaneToXy {
        points: [[f32; 3]; 3],
        flip_up: bool,
        center_xy: bool,
    },
    /// Translate only Z to put the lowest point on the XY plane.
    PlaceOnXyPlane,
    /// Translate X and Y to center the bounding box on the Z axis.
    CenterOnZAxis,

    // Legacy Y-up project actions: retain their original semantics on replay.
    /// PCA auto-align: longest axis -> X, second -> Z, height -> Y.
    AutoPca { place_on_xz: bool, center_xz: bool },
    /// Place a 3-point plane flat onto the world X-Z plane (`Y = 0`), optionally centering Y-axis.
    PlaneToXz {
        points: [[f32; 3]; 3],
        flip_up: bool,
        center_xz: bool,
    },
    /// Translate Y so the bottom of the object rests on the X-Z plane (`min Y = 0`).
    PlaceOnXzPlane,
    /// Translate X and Z so the Y axis passes through the object's center (`center X = 0, Z = 0`).
    CenterOnYAxis,
    /// Translate X, Y, Z so the object's bounding-box center sits at `(0, 0, 0)`.
    CenterOrigin,
    /// Rotate by Euler angles (degrees around bounding-box center) and translate (mm).
    Transform {
        rot_deg: [f32; 3],
        translate_mm: [f32; 3],
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExportFormat {
    StepSolid,
    Ply,
    Stl,
    Obj,
    ThreeMf,
    Glb,
    E57,
    DxfCrossSection,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrimitiveKind {
    Plane,
    Cylinder,
    Sphere,
    Cone,
}

/// Result of a Gauß cylinder measurement (AP 1b first slice): the fitted
/// element with its support and residual figures. All values in mm, f64,
/// computed on the unedited source revision of the measured node.
///
/// `span_mm` is the peak-to-peak residual (a form-deviation indicator, NOT a
/// minimum-zone check); `sigma_mm` (RMS) is NOT a diameter uncertainty; a
/// Gauß diameter is not a guaranteed fit diameter.
/// Stable handle of a project datum plane. Never reused within a session.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DatumId(pub u64);

/// Project-scoped reference plane (matrix row 16, DZCam-style datum object).
/// Geometry lives in the LOCAL frame of `node`; cross-node use transforms it
/// via the current composed world transform and records the chain.
#[derive(Debug, Clone, PartialEq)]
pub struct DatumPlane {
    pub id: DatumId,
    /// Display-only label. Renaming never bumps `geometry_revision`.
    pub name: String,
    /// Scene node whose local frame `point`/`normal` are expressed in.
    pub node: SceneNodeId,
    /// Geometry revision of `node` at fit time; 0 for manual datums.
    pub source_revision: u64,
    /// Point on the plane, node-local mm.
    pub point: [f64; 3],
    /// Unit normal (guaranteed by construction).
    pub normal: [f64; 3],
    /// Bumped ONLY on geometry change (move/reorient), never on rename.
    pub geometry_revision: u64,
    pub provenance: DatumProvenance,
    pub geometry_sha256: [u8; 32],
    pub needs_recompute: bool,
    pub used: std::sync::Arc<[u32]>,
    pub rms_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FreeCylinderFit {
    pub center_mm: [f64; 3],
    pub axis: [f64; 3],
    pub radius_mm: f64,
    pub rms_mm: f64,
}

/// Where a datum plane came from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DatumProvenance {
    /// Least-squares plane fitted from a clicked seed on the node (matrix row 1).
    FittedFromSeed { seed_mm: [f32; 3] },
    /// Manually placed by the user.
    Manual,
}

/// Axis constraint of a cylinder fit (matrix rows 14/15).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AxisConstraint {
    /// Project X, Y, Z (0, 1, 2), independent of local node rotation.
    WorldAxis(u8),
    /// Cylinder axis perpendicular to a project datum plane.
    PerpendicularToDatum(DatumId),
    /// Cylinder axis parallel to the axis of a previous measurement.
    ParallelToMeasurement { report_index: usize },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FeatureShape {
    Plane { point: [f64; 3], normal: [f64; 3] },
    Cylinder { point: [f64; 3], axis: [f64; 3], radius: f64 },
}

#[derive(Debug, Clone)]
pub struct FeatureRegion {
    pub shape: FeatureShape,
    pub rms_mm: f64,
    pub count: usize,
}

#[derive(Debug, Clone)]
pub struct FeatureMap {
    pub source: SceneNodeId,
    pub hash: [u8; 32],
    pub regions: Vec<FeatureRegion>,
    /// One-based region IDs, zero means protected or unknown.
    pub labels: std::sync::Arc<[u8]>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeatureRecipe {
    pub source: SceneNodeId,
    pub hash: [u8; 32],
    pub disabled: u64,
    pub plane_strength: f32,
    pub cylinder_strength: f32,
    pub limit_mm: f32,
    pub import_mm: f32,
}

impl FeatureRecipe {
    /// Same bounded displacement for the preview and extracted mesh.
    pub fn proposal(&self, map: &FeatureMap, index: usize, p: [f32; 3]) -> Option<([f32; 3], [f64; 3], f32)> {
        if index >= 64 || self.disabled & (1u64 << index) != 0 { return None; }
        let pos = p.map(f64::from);
        let dot = |a: [f64;3], b: [f64;3]| (0..3).map(|k| a[k]*b[k]).sum::<f64>();
        let (normal, error, strength) = match map.regions.get(index)?.shape {
            FeatureShape::Plane { point, normal } => {
                (normal, dot(pos,normal)-dot(point,normal), self.plane_strength)
            }
            FeatureShape::Cylinder { point, axis, radius } => {
                let t = dot(pos,axis)-dot(point,axis);
                let radial = std::array::from_fn(|k| pos[k]-point[k]-t*axis[k]);
                let length = dot(radial,radial).sqrt();
                if length < 1e-10 { return None; }
                (radial.map(|v| v/length), length-radius, self.cylinder_strength)
            }
        };
        if strength <= 0. || !error.is_finite() { return None; }
        let shift = (error as f32 * strength).clamp(-self.limit_mm, self.limit_mm);
        Some((std::array::from_fn(|k| p[k]-shift*normal[k] as f32),normal,error as f32))
    }

    pub fn new(map: &FeatureMap) -> Self {
        Self { source: map.source, hash: map.hash, disabled: 0, plane_strength: 0.5,
            cylinder_strength: 0.25, limit_mm: 0.025, import_mm: 0.5 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeatureMesh {
    pub recipe: FeatureRecipe,
    pub result: SceneNodeId,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrecisionAction { Preview, Save, Mesh }

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrecisionRecipe {
    pub import_mm: f32,
    pub report: usize,
    pub sigma: f32,
    pub inset: [f32; 2],
    pub strength: f32,
    pub limit_mm: f32,
    pub goals: MeshGoals,
    pub topology: MeshOutputTopology,
    pub method: ReconstructionMethod,
}

impl Default for PrecisionRecipe {
    fn default() -> Self {
        Self { report: 0, sigma: 0., inset: [0.; 2], strength: 0.5, limit_mm: 0.025, import_mm: 0.5,
            goals: MeshGoals::METROLOGY, topology: Default::default(), method: Default::default() }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrecisionRevision {
    pub recipe: PrecisionRecipe,
    pub result: Option<SceneNodeId>,
}

#[derive(Debug, Clone)]
pub struct PrecisionPreview {
    pub recipe: PrecisionRecipe,
    pub revision: u64,
    pub diameter: f64,
    pub rms_mm: f64,
    pub robust: bool,
    pub wall_axis: bool,
    pub used: usize,
    pub samples: std::sync::Arc<[([f32; 3], [f32; 3], Option<f32>)]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CylinderMeasurementReport {
    pub node: SceneNodeId,
    /// Ordered local positions and normals; display revision changes are irrelevant.
    pub geometry_sha256: [u8; 32],
    pub region: std::sync::Arc<[u32]>,
    pub used: std::sync::Arc<[u32]>,
    pub window_inset_mm: Option<[f32; 2]>,
    pub sigma_factor: f32,
    pub support_mm: f64,
    /// Revision of the measured node's geometry at fit time.
    pub source_revision: u64,
    /// Midpoint of the axial extents of the region.
    pub center_mm: [f64; 3],
    /// Unit axis direction.
    pub axis: [f64; 3],
    pub radius_mm: f64,
    /// Axial support length of the whole region.
    pub length_mm: f64,
    pub sigma_mm: f64,
    pub residual_min_mm: f64,
    pub residual_max_mm: f64,
    pub span_mm: f64,
    /// Angular coverage of the used points around the axis.
    pub coverage_deg: f64,
    pub used_points: usize,
    pub excluded_points: usize,
    pub region_points: usize,
    /// Radius held at this nominal value (known bore), if any.
    pub held_radius_mm: Option<f64>,
    /// With a held radius: what the same used points give when free.
    pub free_radius_mm: Option<f64>,
    /// Whether the axial evaluation window trimmed the fitted set.
    pub window_applied: bool,
    /// Whether the damped Gauss–Newton reported convergence.
    pub refine_converged: bool,
    /// 1-sigma axis direction uncertainty (deg) from the fit covariance
    /// `(JᵀJ)⁻¹σ²`. Dominated by the axial support length: a short
    /// evaluation window leaves the axis weakly determined and that is
    /// reported, never sharpened.
    pub axis_uncertainty_deg: f64,
    /// 1-sigma radius uncertainty (mm); 0 when the radius is held.
    pub radius_uncertainty_mm: f64,
    /// Condition of the normal matrix — numerical determinacy.
    pub fit_condition: f64,
    /// Conservative determinacy verdict (axis > 1°, free radius > 5 % of R,
    /// or condition > 1e8). True means the figures deserve caution.
    pub poorly_determined: bool,
    /// Axis constraint this fit was computed under (matrix rows 14/15).
    /// `None` for free fits.
    pub axis_constraint: Option<AxisConstraint>,
    /// On exactly the same ordered support; uncertainties describe this free fit.
    pub free_fit: Option<FreeCylinderFit>,
    /// Constraint source changed after this fit — recompute needed before
    /// the figures are trusted again. Set by datum geometry changes
    /// (transitively along the dependency chain), never by renames.
    pub needs_recompute: bool,
}

#[derive(Debug, Clone)]
pub struct JobProgress {
    pub label: String,
    /// `0.0..=1.0`, or `None` for indeterminate.
    pub fraction: Option<f32>,
}

#[derive(Debug, Clone)]
pub struct LogEntry {
    pub level: LogLevel,
    pub message: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Warn,
    Error,
}

/// Live reflective tracking marker observed by the scanner for 2D camera and 3D viewport overlays.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectedMarker {
    /// Normalized 2D image coordinates `[0..1, 0..1]` in the IR1 preview frame.
    pub image_uv: [f32; 2],
    /// 3D marker position in world coordinates (mm) for 3D viewport rendering.
    pub position_mm: [f32; 3],
    /// Unit surface normal of the 3D marker disc in world coordinates.
    pub normal: [f32; 3],
    /// Local quadratic surface curvature `[a, b, c]` (`z = a*x^2 + b*x*y + c*y^2`, mm^-1)
    /// in the marker's deterministic tangent basis `(u, v)`. Zero for flat markers.
    pub curvature: [f32; 3],
    /// Optical distance from scanner in mm (`<150` Red, `150..=400` Green, `>400` Blue).
    pub distance_mm: f32,
    /// Classified physical inner reflective diameter in mm (`3.0` or `6.0`).
    pub diameter_mm: f32,
    /// Whether this marker is currently visible to the scanner (unseen markers render white).
    pub visible: bool,
}

/// Live 6-DoF pose of the scanner's laser origin in viewport world coordinates (mm).
#[derive(Debug, Clone, Copy)]
pub struct ScannerCameraPose {
    /// 3D position of the laser emitter origin in world space (mm).
    pub eye_mm: [f32; 3],
    /// 3D target point along the laser optical axis (~275 mm ahead) in world space (mm).
    pub target_mm: [f32; 3],
    /// Unit camera-up vector in world space (preserves full 3-axis roll/pitch/yaw).
    pub up_mm: [f32; 3],
    /// True during Armed preview and active Scanning; false when Paused/Stopped (detaches camera).
    pub attach_viewport: bool,
}

/// A 3D laser stripe or aiming guide segment in viewport world coordinates (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserLineSegment {
    pub start_mm: [f32; 3],
    pub end_mm: [f32; 3],
    /// RGBA color in `0.0..=1.0`.
    pub color: [f32; 4],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LaserSummary {
    /// Full-resolution counts by calibrated plane (before preview sampling).
    pub counts: [u32; 7],
    pub marker_rms_mm: Option<f64>,
    pub camera_mm: [f64; 3],
}

#[derive(Debug, Clone)]
pub struct ScanStep {
    pub parent: usize,
    pub timestamp_us: i64,
    pub laser: Option<LaserSummary>,
    pub sample: Vec<[f32;3]>,
}

#[derive(Debug, Clone)]
pub struct ScanTimeline {
    pub node: SceneNodeId,
    pub cursor: usize,
    pub frames: usize,
    pub steps: std::sync::Arc<Vec<ScanStep>>,
    pub voxel_mm: f32,
    pub noise: NoiseFilter,
}

/// A read-only child of one working node, never an editable scene target.
#[derive(Debug, Clone, Copy)]
pub struct CloudOriginalInfo {
    pub node: SceneNodeId,
    pub points: usize,
    /// False for older projects, compact copies and derived geometry.
    pub from_scan: bool,
}

/// Sizes for one save dialog, excluding external capture files.
#[derive(Debug, Clone, Copy)]
pub struct ProjectSizes {
    pub request: u64,
    pub full_bytes: u64,
    pub compact_bytes: u64,
}

/// Availability of retained fields, not a claim about raw camera data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CloudSourceKind { Original, Smoothed, Imported, Mixed, Derived }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CloudSourceInfo {
    pub retained_fields: usize,
    pub node: SceneNodeId,
    pub revision: u64,
    pub kind: CloudSourceKind,
    pub oriented_import: bool,
    pub has_selection: bool,
}

/// Source of marker coordinates for one acquisition, independent of geometry assistance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MarkerMode {
    #[default]
    Local,
    /// Use the fixed setup without learning additional landmarks.
    Reference,
    /// Learn additional tracking landmarks in the setup's coordinate frame.
    Hybrid,
}

/// Only object markers may participate in cross-scan registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkerRole {
    Reference,
    Local,
    Object,
}

#[test]
fn new_session_does_not_inherit_a_fixture_or_alignment_targets() {
    let mut snapshot = AppStateSnapshot::default();
    assert_eq!(snapshot.marker_mode, MarkerMode::Local);
    assert_eq!(snapshot.reference_count, 0);
    assert!(snapshot.marker_roles.is_empty());
    snapshot.marker_mode = MarkerMode::Hybrid;
    assert_eq!(snapshot.scan_marker_mode, MarkerMode::Local);
}

/// Per-copy quality decisions. Stored separately from RGB and CAD deviation.
#[derive(Debug, Clone)]
pub struct OverlapMap {
    pub seam: Option<std::sync::Arc<SeamRule>>,
    pub replayable: bool,
    pub source_revision: u64,
    pub node: SceneNodeId,
    pub source: SceneNodeId,
    pub epoch: u64,
    pub mesh: std::sync::Weak<MeshBuffer>,
    pub revision: u64,
    pub tolerance_mm: f32,
    pub counts: [usize; 3],
    pub classes: std::sync::Arc<[u8]>,
}

impl OverlapMap {
    pub fn matches(&self, id: SceneNodeId, mesh: &MeshBuffer) -> bool {
        self.node == id && self.revision == mesh.revision
            && std::ptr::eq(self.mesh.as_ptr(), mesh)
            && self.classes.len() == mesh.positions.len()
    }

    pub fn color(class: u8) -> [u8; 3] {
        match class {
            1 => [44, 203, 148],
            2 => [255, 179, 47],
            3 => [255, 73, 89],
            _ => [148, 162, 181],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CloudFilterKind {
    Outliers,
    Islands,
    Quality,
}

impl CloudFilterKind {
    pub fn range(self) -> std::ops::RangeInclusive<f32> {
        match self {
            Self::Outliers => 0.2..=10.0,
            Self::Islands => 0.01..=0.9,
            Self::Quality => 0.0..=1.0,
        }
    }
}

/// Historical rigid fit, independent of later movement of the reference.
#[derive(Clone, Debug, PartialEq)]
pub struct RegistrationFit {
    /// A prerequisite changed after the fit. Do not silently solve again.
    pub needs_review: bool,
    pub reference: SceneNodeId,
    pub method: AlignMethod,
    pub rotation: [[f64; 3]; 3],
    pub translation_mm: [f64; 3],
}

#[derive(Clone, Debug, PartialEq)]
pub struct FloorCut {
    /// Immutable fit followed by the editable Transform in `orientation`.
    pub registration: Option<std::sync::Arc<RegistrationFit>>,
    pub orientation: Option<CoordAlignAction>,
    pub filter: Option<(CloudFilterKind, f32)>,
    /// Sorted original indices: filter domain if a filter is present, exclusion otherwise.
    pub original_ids: Option<std::sync::Arc<[u32]>>,
    pub plane_normal: [f32; 3],
    pub plane_d: f32,
    pub distance_mm: f32,
    pub remove_below: bool,
    pub enabled: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CutHistory {
    pub target: SceneNodeId,
    pub revision: u64,
    pub steps: Vec<FloorCut>,
}

impl Default for CutHistory {
    fn default() -> Self {
        Self { target: SceneNodeId(0), revision: 0, steps: Vec::new() }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MergeRecipe {
    pub target: SceneNodeId,
    pub revision: u64,
    pub sources: Vec<SceneNodeId>,
    pub voxel_mm: f32,
    pub stale: bool,
    pub edited: bool,
}

/// Automatic recording policy for High-End sessions; does not change camera cadence.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RecordingMode {
    Standard,
    #[default]
    Full,
    Diagnostics,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RecordingSettings {
    pub mode: RecordingMode,
    /// Requested maximum. Zero selects the automatic limit.
    pub buffer_mib: u32,
}

impl RecordingSettings {
    pub fn validate(self) -> Result<(), String> {
        if matches!(self.buffer_mib, 0 | 256 | 512 | 1024 | 2048 | 4096) {
            Ok(())
        } else {
            Err("Invalid RAW buffer limit".into())
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RecordingStats {
    pub queued_bytes: u64,
    pub peak_bytes: u64,
    pub budget_bytes: u64,
    pub write_mbps: f32,
    pub incomplete: bool,
}

/// Complete read-only UI state snapshot polled each frame by `egui`.
#[derive(Debug, Clone, Default)]
pub struct AppStateSnapshot {
    pub merges: Vec<MergeRecipe>,
    pub cuts: Vec<CutHistory>,
    pub overlap_maps: Vec<OverlapMap>,
    pub parametric: Vec<ParametricMesh>,
    pub rebuild_preview: Option<RebuildPreview>,
    /// Next new acquisition only. Continue uses the selected scan's own mode.
    pub marker_mode: MarkerMode,
    pub reference_count: usize,
    /// RMS of all template marker heights when using the turntable datum.
    pub turntable_plane_rms_mm: Option<f64>,
    pub scan_marker_mode: MarkerMode,
    /// Same order as `markers`; not an index into the reusable setup.
    pub marker_roles: Vec<MarkerRole>,
    /// Includes selection changes. Valid only for the active working cloud.
    pub active_cloud_revision: Option<u64>,
    pub fusion_preview: Option<std::sync::Arc<FusionPreview>>,
    pub smoothing_preview: Option<SmoothingPreview>,
    pub active_oriented_import: bool,
    pub project_sizes: Option<ProjectSizes>,
    pub cloud_sources: Vec<CloudSourceInfo>,
    pub cloud_originals: Vec<CloudOriginalInfo>,
    pub timelines: Vec<ScanTimeline>,
    /// Local display only. Never used for saving, editing or further integration.
    pub timeline_preview: Option<(SceneNodeId, std::sync::Arc<PointCloudBuffer>)>,
    pub device: DeviceStatus,
    pub available_scanners: Vec<DiscoveredScannerInfo>,
    pub recording_raw: bool,
    pub recording: RecordingSettings,
    pub recording_stats: RecordingStats,
    /// Session setting: record laser provenance in eligible timeline steps.
    pub laser_plus: bool,
    /// Automatic post-seal capture inspection; None until a capture finishes.
    pub capture_integrity_report: Option<String>,
    pub project_path: Option<PathBuf>,
    /// Monotonic backend-local generation, advanced only by successful New/Open.
    pub project_epoch: u64,
    pub scene: Vec<SceneNode>,
    pub active_node: Option<SceneNodeId>,
    pub selection_tool: SelectionTool,
    pub shading_mode: ShadingMode,
    /// Shared requested TSDF resolution (experimental adaptive replay is opt-in).
    pub mesh_resolution: ResolutionMode,
    /// Bounded inspection sample of the latest measured reconstruction only.
    pub voxel_preview: Option<VoxelPreview>,
    pub can_undo: bool,
    pub can_redo: bool,
    pub active_job: Option<JobProgress>,
    /// Per-operation signal. Never reuse this handle for another job or capture.
    pub job_cancel: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
    pub logs: Vec<LogEntry>,
    pub markers: Vec<DetectedMarker>,
    pub scanner_pose: Option<ScannerCameraPose>,
    pub laser_lines: Vec<LaserLineSegment>,
    /// Actual selected archived or latest goal-reconstruction report (8-axis
    /// profile → saved recipe → measured quality), owned by `mesh_report_node`.
    pub mesh_report: Option<MeshQualityReport>,
    /// Actual report owner, independent of the current scene selection.
    pub mesh_report_node: Option<SceneNodeId>,
    pub selected_archived_variant: Option<ArchivedVariantSelection>,
    /// Last successfully applied paired view request, for exact UI acknowledgement.
    /// Transient view state, not persisted reconstruction metadata.
    pub archived_variant_show: Option<ArchivedVariantShow>,
    /// Only the selected record's bounded typed metadata; never TSDF payloads.
    pub selected_archive_detail: Option<ArchivedVariantDetail>,
    /// Cylinder measurements of the session (AP 1b first slice). Kept separate
    /// from CAD construction; fits are recomputed on demand, never smoothed.
    pub cylinder_measurements: Vec<CylinderMeasurementReport>,
    pub precision_preview: Option<PrecisionPreview>,
    pub precision_history: Vec<PrecisionRevision>,
    pub feature_maps: Vec<std::sync::Arc<FeatureMap>>,
    pub feature_meshes: Vec<FeatureMesh>,
    /// Project datum planes of the session (matrix row 16). Renaming is
    /// display-only; geometry changes mark dependent measurements.
    pub datums: Vec<DatumPlane>,
    pub datum_high_water: u64,
    /// Lightweight persisted-variant metadata for explicit current-project comparison.
    /// Frozen TSDF bytes are deliberately never published here.
    pub archived_variants: Vec<ArchivedVariantSummary>,
}

/// A Studio result links to its immediate cloud. An optional integration
/// request links that cloud to a replayable parent; never infer one by name.
#[derive(Debug, Clone, PartialEq)]
pub struct ParametricMesh {
    /// Session revision of a rebuilt merge awaiting explicit mesh preview.
    pub pending_merge: Option<u64>,
    pub paint: PaintPlan,
    /// Direct fusion surface without Studio postprocessing.
    pub direct: bool,
    /// Freeze the fallback grid for clouds without a retained field.
    pub import_mm: Option<f32>,
    pub target: SceneNodeId,
    pub version: u64,
    pub source: SceneNodeId,
    pub goals: MeshGoals,
    pub method: ReconstructionMethod,
    pub topology: MeshOutputTopology,
    pub max_perimeter_mm: f32,
    pub solid: bool,
    pub main_only: bool,
    pub fusion: Option<FusionRequest>,
    pub enabled: bool,
}

/// Compact vertex diagnostics for transient previews (not part of project files).
pub mod detail_status {
    pub const OUTSIDE: u8 = 0;
    pub const SUPPORTED: u8 = 1;
    pub const NO_HIT: u8 = 2;
    pub const UNRELIABLE: u8 = 3;
    pub const NORMAL: u8 = 4;
    pub const MULTIPLE: u8 = 5;
    pub const UNSTABLE: u8 = 6;
    pub const FOLD: u8 = 7;
    pub const INVALID: u8 = 8;
    pub const FRAMES: u8 = 9;
    pub const COUNT: usize = 10;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RebuildAction {
    /// Preview the draft and compare feature sizes for one winning layer.
    ProbeDetail(usize),
    /// Static triangle copy from a reviewed direct-fusion draft.
    AdaptiveCopy,
    Preview,
    Apply,
    Variant,
    Discard,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RebuildPreview {
    /// Region index and (feature mm, accepted vertices, selected vertices).
    pub detail_probe: Option<usize>,
    pub detail_scores: Vec<(f32, usize, usize)>,
    /// Per vertex: see `detail_status`. All codes >= 2 mean unchanged.
    pub detail_status: std::sync::Arc<[u8]>,
    pub displacement: std::sync::Arc<[f32]>,
    pub draft: ParametricMesh,
    pub vertices: usize,
    pub triangles: usize,
    pub open_edges: usize,
    pub overfull_edges: usize,
    pub old_open_edges: usize,
    pub old_overfull_edges: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusionV2 {
    /// Opt-in, original measurement replay with extent and memory preflight.
    pub ultra: bool,
    /// Blend radial and uniform votes using local plane support.
    pub supported: bool,
    pub radius_mm: f32,
    pub isolated: bool,
    pub outliers: bool,
}

/// Conservative ODS T13 policy, not a sensor accuracy claim. Use the longest
/// original side before clipping, and available (not installed) RAM in bytes.
pub fn ultra_minimum_um(length_um: u64, available_bytes: u64) -> Option<u64> {
    if available_bytes <= 8_000_000_000 || length_um == 0 {
        return None;
    }
    // Interpolate directly in 10 µm steps to avoid double rounding.
    let steps = match length_um {
        ..=100_000 => 2,
        100_001..=180_000 => 2 + (length_um - 100_000).div_ceil(20_000),
        180_001..=300_000 => 6 + (length_um - 180_000).div_ceil(30_000),
        300_001..=500_000 => 10,
        500_001..=800_000 => 10 + (length_um - 500_000).div_ceil(30_000),
        _ => 20,
    };
    Some((steps * 10).max(if available_bytes <= 16_000_000_000 { 100 } else { 20 }))
}

impl FusionV2 {
    pub fn valid_for(self, voxel_mm: f32) -> bool {
        (0.05..=1.).contains(&self.radius_mm) && self.radius_mm <= 8. * voxel_mm
    }
}

impl Default for FusionV2 {
    fn default() -> Self {
        Self { ultra: false, supported: false, radius_mm: 0.35, isolated: true, outliers: true }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusionRequest {
    pub source: SceneNodeId,
    pub epoch: u64,
    /// Zero explicitly requests an oriented import, never a scan replay.
    pub cursor: usize,
    pub revision: u64,
    /// Dimensions in mm; zero output raster means no thinning.
    pub voxel: f32,
    pub band: f32,
    pub support: u16,
    pub filter: bool,
    pub raster: f32,
    pub optimize: bool,
    /// Offline multi-frame plane fitting; retain viewing rays for evidence.
    pub local_normals: bool,
    /// None is the original V1 path. V2 always estimates local normals.
    pub v2: Option<FusionV2>,
    /// Huber residuals, not calibrated per-point uncertainty.
    pub robust: bool,
    /// At most one contribution per voxel per frame.
    pub balance: bool,
}
#[derive(Debug, Clone)]
pub struct FusionPreview {
    pub request: FusionRequest,
    /// Per-observation V2 exclusions. Overlaps count only as isolated.
    pub isolated_removed: usize,
    pub outliers_removed: usize,
    pub cloud: std::sync::Arc<PointCloudBuffer>,
    pub full: usize,
    pub frames: usize,
    pub bytes: usize,
    pub rms: Option<f64>,
    pub pairs: usize,
    pub quality: f32,
    pub evidence: [f32; 4],
}

/// A cube in reconstruction-local millimetres. `fine` distinguishes adaptive leaves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoxelDisplayCell {
    pub min_mm: [f32; 3],
    pub size_mm: f32,
    pub fine: bool,
}

/// Maximum number of actual live leaves transferred per surface refresh.
pub const LIVE_CELL_LIMIT: usize = 512;

#[derive(Debug, Clone, Copy)]
pub struct LiveVoxelDiagnostic {
    pub cell: VoxelDisplayCell,
    pub complexity: f32,
    pub sigma_mm: Option<f32>,
    pub frames: u32,
    pub reason: &'static str,
}

#[derive(Debug, Clone)]
pub struct LiveVoxelPreview {
    pub project_epoch: u64,
    pub node: SceneNodeId,
    pub cells: std::sync::Arc<[LiveVoxelDiagnostic]>,
}

#[derive(Debug, Clone, Copy)]
pub struct ReplayFrames {
    pub used: usize,
    pub untracked: usize,
    pub correlated: usize,
}

#[derive(Debug, Clone)]
pub struct VoxelPreview {
    pub replay_frames: Option<ReplayFrames>,
    pub method: crate::ReplayMethod,
    /// Actual grid extrema, not requested limits or a precision estimate.
    pub effective_mm: [f32; 2],
    pub rejected: Option<u64>,
    pub project_epoch: u64,
    pub node: SceneNodeId,
    pub cells: std::sync::Arc<[VoxelDisplayCell]>,
}

/// Explicit view-only intent; IDs alone are not safe across project replacement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArchivedVariantSelection {
    pub project_epoch: u64,
    pub result_node: SceneNodeId,
    pub iteration_id: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArchivedDeviationPolicy {
    ApproximateMissingCornerFillCropIgnored,
}

/// Atomic, project-bound view switch. Only these partners' visibility changes.
/// Does not control scanner-follow; consumers must gate unsupported live views.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArchivedVariantShow {
    pub selection: ArchivedVariantSelection,
    pub peer: Option<ArchivedVariantSelection>,
    /// Caller-generated correlation identity; never reuse within a UI session.
    pub request_id: u64,
}

/// Saved repair settings, including defaults and every actually attempted retry.
#[derive(Debug, Clone, PartialEq)]
pub struct ArchivedRepairParams {
    pub smooth_iterations_flat: u32,
    pub smooth_iterations_round: u32,
    pub smooth_lambda: f32,
    pub round_strength: f32,
    pub artifact_extra_iterations: u32,
    pub edge_angle_deg: f32,
    pub flat_tolerance_deg: f32,
    pub cluster_tolerance_deg: f32,
    pub artifact_residual: f32,
    pub artifact_view_diversity: f32,
    pub spike_sigma: f32,
    pub spike_abs_mm: f32,
    pub spike_max_pull_mm: f32,
    pub sharpen_iterations: u32,
    pub sharpen_max_snap_mm: f32,
    pub sharpen_snap_range_mm: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ArchivedVariantSettings {
    pub goals: MeshGoals,
    pub voxel_mm: f32,
    pub method: ReconstructionMethod,
    pub topology: MeshOutputTopology,
    pub requested: MeshRecipe,
    pub effective: MeshRecipe,
    pub requested_repair: ArchivedRepairParams,
    pub applied_repair: Option<ArchivedRepairParams>,
    pub repair_attempts: Vec<ArchivedRepairParams>,
    pub safety_budget_mm: f32,
    pub deviation_policy: ArchivedDeviationPolicy,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ArchivedVariantDetail {
    pub detail_version: u8,
    pub result_node: SceneNodeId,
    pub iteration_id: u64,
    pub source_node: SceneNodeId,
    pub source_revision: Option<u64>,
    /// Stored monotonic microseconds, NOT a calendar timestamp.
    pub created_monotonic_us: i64,
    pub algorithm: String,
    pub algorithm_version: String,
    /// Literal historical value; unknown is never replaced by current device data.
    pub calibration_ref: String,
    pub source_raw: Option<String>,
    pub input_sha256: [u8; 32],
    pub parameter_sha256: [u8; 32],
    pub result_sha256: [u8; 32],
    pub settings: ArchivedVariantSettings,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ArchivedVariantSummary {
    pub iteration_id: u64,
    pub result_node: SceneNodeId,
    pub source_node: SceneNodeId,
    pub input_sha256: [u8; 32],
    pub voxel_mm: f32,
    pub observed_count: usize,
    pub unknown_count: usize,
    pub deviation_rms_mm: f32,
}

// ---------------------------------------------------------------------------
// Goal-directed meshing: 8 user-facing target axes → derived recipe → metrics.
// ---------------------------------------------------------------------------

/// Face topology produced by goal-directed reconstruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MeshOutputTopology {
    /// Standard triangle output (two triangles per sign-changing grid edge).
    #[default]
    Triangles,
    /// Direct quad output: one quad per sign-changing grid edge, no intermediate
    /// triangulation.
    Quads,
}

/// Dual-surface reconstruction strategy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ReconstructionMethod {
    /// Surface Nets: mass-point vertex placement. Fast, very smooth.
    #[default]
    SurfaceNets,
    /// Dual Contouring: Hermite edge data + per-cell QEF with in-cell clamp.
    /// Reconstructs sharp edges and corners burr-free at higher compute cost.
    DualContouring,
}

/// The eight user-adjustable target axes of goal-directed meshing, each in `0.0..=1.0`.
/// Higher is *more* of the named property (e.g. more edge sharpness, more smoothing).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshGoals {
    /// Kantenschärfe — sharp-edge reconstruction (QEF snap strength).
    pub edge_sharpness: f32,
    /// Flächenglättung — smoothing strength on planar regions.
    pub surface_smoothness: f32,
    /// Grat- und Spitzenunterdrückung — burr/spike suppression aggressiveness.
    pub burr_suppression: f32,
    /// Detailerhalt — keep fine detail (limits smoothing & filtering).
    pub detail_preservation: f32,
    /// Maß- und Formtreue — dimensional accuracy (limits repair displacement).
    pub dimensional_accuracy: f32,
    /// Gleichmäßige Rundungen — uniform rounds (round-region smoothing).
    pub roundness: f32,
    /// Konturschließung — hole filling perimeter budget.
    pub contour_closing: f32,
    /// Mesh-Vereinfachung — triangle/quad budget reduction.
    pub simplification: f32,
}

impl Default for MeshGoals {
    fn default() -> Self {
        Self::BALANCED
    }
}

impl MeshGoals {
    pub const METROLOGY: Self = Self {
        edge_sharpness: 0.90,
        surface_smoothness: 0.25,
        burr_suppression: 0.80,
        detail_preservation: 0.80,
        dimensional_accuracy: 0.95,
        roundness: 0.50,
        contour_closing: 0.30,
        simplification: 0.05,
    };
    pub const BALANCED: Self = Self {
        edge_sharpness: 0.60,
        surface_smoothness: 0.55,
        burr_suppression: 0.60,
        detail_preservation: 0.60,
        dimensional_accuracy: 0.70,
        roundness: 0.60,
        contour_closing: 0.50,
        simplification: 0.30,
    };
    pub const ORGANIC: Self = Self {
        edge_sharpness: 0.25,
        surface_smoothness: 0.85,
        burr_suppression: 0.70,
        detail_preservation: 0.40,
        dimensional_accuracy: 0.60,
        roundness: 0.85,
        contour_closing: 0.80,
        simplification: 0.30,
    };
    pub const PREVIEW: Self = Self {
        edge_sharpness: 0.40,
        surface_smoothness: 0.50,
        burr_suppression: 0.50,
        detail_preservation: 0.30,
        dimensional_accuracy: 0.50,
        roundness: 0.50,
        contour_closing: 0.60,
        simplification: 0.85,
    };

    /// Axis order around the radar diagram: short label, full name, value accessor.
    pub const AXIS_COUNT: usize = 8;

    pub fn get(&self, axis: usize) -> f32 {
        match axis {
            0 => self.edge_sharpness,
            1 => self.surface_smoothness,
            2 => self.burr_suppression,
            3 => self.detail_preservation,
            4 => self.dimensional_accuracy,
            5 => self.roundness,
            6 => self.contour_closing,
            _ => self.simplification,
        }
    }

    pub fn set(&mut self, axis: usize, value: f32) {
        let v = value.clamp(0.0, 1.0);
        match axis {
            0 => self.edge_sharpness = v,
            1 => self.surface_smoothness = v,
            2 => self.burr_suppression = v,
            3 => self.detail_preservation = v,
            4 => self.dimensional_accuracy = v,
            5 => self.roundness = v,
            6 => self.contour_closing = v,
            _ => self.simplification = v,
        }
    }

    pub fn axis_label(axis: usize) -> &'static str {
        [
            "Kantenschärfe",
            "Flächenglättung",
            "Gratunterdrückung",
            "Detailerhalt",
            "Maß- & Formtreue",
            "Gleichm. Rundungen",
            "Konturschließung",
            "Vereinfachung",
        ][axis.min(7)]
    }

    pub fn axis_short(axis: usize) -> &'static str {
        [
            "Kante", "Fläche", "Grat", "Detail", "Maß", "Rundung", "Kontur", "Vereinf.",
        ][axis.min(7)]
    }
}

/// Concrete algorithm parameters derived from [`MeshGoals`] plus mesh context.
/// The backend maps this onto scan-slam `ExtractOptions` and scan-geom `RepairParams`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshRecipe {
    pub method: ReconstructionMethod,
    pub min_weight: f32,
    pub min_obs_frames: u16,
    pub smooth_iterations_flat: u32,
    pub smooth_iterations_round: u32,
    pub smooth_lambda: f32,
    pub round_strength: f32,
    pub edge_angle_deg: f32,
    pub sharpen_iterations: u32,
    pub sharpen_max_snap_mm: f32,
    pub spike_sigma: f32,
    pub spike_abs_mm: f32,
    pub spike_max_pull_mm: f32,
    pub artifact_residual: f32,
    pub hole_fill_max_perimeter_mm: f32,
    pub decimate_keep_ratio: f32,
}

/// In the part workflow edge_sharpness controls only the local rounding pass.
/// Varying classification or snapping at the same time can move the same
/// corner in opposite directions and cause discontinuous repair retries.
pub fn derive_part_recipe(goals: &MeshGoals, voxel_mm: f32) -> MeshRecipe {
    let mut recipe = derive_mesh_recipe(goals, voxel_mm);
    recipe.edge_angle_deg = 34.;
    recipe.sharpen_iterations = 0;
    recipe.sharpen_max_snap_mm = 0.;
    recipe
}

/// Derive the concrete reconstruction/repair recipe from the eight goal axes.
/// `voxel_mm` is the scan-time TSDF voxel size (scales all absolute thresholds).
pub fn derive_mesh_recipe(goals: &MeshGoals, voxel_mm: f32) -> MeshRecipe {
    let g = goals;
    // Route through the central resolution domain (0.02–2.00 mm, non-finite fallback)
    // instead of a silent local clamp.
    let voxel = crate::resolution::normalize_voxel_mm(voxel_mm).effective_mm;
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t.clamp(0.0, 1.0);
    MeshRecipe {
        // Dual Contouring pays off when sharp edges matter; Surface Nets is the
        // fast default for smooth/organic profiles.
        method: if g.edge_sharpness > 0.55 {
            ReconstructionMethod::DualContouring
        } else {
            ReconstructionMethod::SurfaceNets
        },
        // A precision goal limits displacement, not which observations exist.
        // Explicit support requirements belong to the saved fusion request.
        min_weight: 1.0,
        min_obs_frames: 1,
        smooth_iterations_flat: (lerp(0.0, 12.0, g.surface_smoothness) * (1.0 - 0.4 * g.detail_preservation)).round() as u32,
        smooth_iterations_round: (lerp(0.0, 9.0, g.roundness) * (1.0 - 0.3 * g.detail_preservation)).round() as u32,
        smooth_lambda: lerp(0.35, 0.62, g.surface_smoothness),
        round_strength: lerp(0.45, 0.85, g.roundness),
        // More edge sharpness → detect shallower dihedrals as edges.
        edge_angle_deg: lerp(46.0, 34.0, g.edge_sharpness),
        sharpen_iterations: lerp(0.0, 4.0, g.edge_sharpness).round() as u32,
        sharpen_max_snap_mm: (0.35 * voxel * lerp(0.5, 1.5, g.edge_sharpness)).clamp(0.02, 0.5),
        // More suppression → lower outlier threshold and stronger pull.
        spike_sigma: lerp(5.0, 2.8, g.burr_suppression),
        spike_abs_mm: (0.12 * voxel).max(0.05),
        spike_max_pull_mm: (0.5 * voxel * lerp(0.4, 1.2, g.burr_suppression)).clamp(0.05, 1.0),
        artifact_residual: lerp(0.38, 0.18, g.burr_suppression),
        hole_fill_max_perimeter_mm: lerp(2.0, 140.0, g.contour_closing.powf(1.3)),
        decimate_keep_ratio: if g.simplification < 0.05 {
            1.0
        } else {
            lerp(1.0, 0.08, g.simplification)
        },
    }
}

/// Measured outcome metrics of the last goal-directed reconstruction.
#[derive(Debug, Clone, Default)]
pub struct MeshQualityReport {
    /// Radar priorities remain user requests, never overwritten by safety retries.
    pub requested_goals: MeshGoals,
    pub requested_recipe: Option<MeshRecipe>,
    pub effective_recipe: Option<MeshRecipe>,
    /// Measured stage attempts, including rejected candidates and rollbacks.
    pub safety_attempts: Vec<MeshSafetyAttempt>,
    pub deviation_observed_count: usize,
    pub deviation_unknown_count: usize,
    /// Name of the source node the mesh was reconstructed from.
    pub source_name: String,
    /// True when reconstructed directly from the retained scan-time TSDF volume
    /// (with full quality fields); false for the point-cloud fallback.
    pub used_retained_volume: bool,
    pub method: ReconstructionMethod,
    pub topology: MeshOutputTopology,
    pub voxel_mm: f32,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub quad_count: usize,
    // Region classification (flat / round / edge / artifact vertex counts).
    pub flat_count: usize,
    pub round_count: usize,
    pub edge_count: usize,
    pub artifact_count: usize,
    pub spikes_suppressed: usize,
    pub holes_filled: usize,
    /// Mean dihedral angle across classified edges after repair (deg).
    pub edge_dihedral_deg: f32,
    // Deviation of the result against the original scan surface (mm).
    pub deviation_mean_mm: f32,
    pub deviation_rms_mm: f32,
    pub deviation_p95_mm: f32,
    pub deviation_max_mm: f32,
    /// Triangle-count ratio after simplification (1.0 = untouched).
    pub decimated_to_ratio: f32,
}

#[derive(Debug, Clone, Default)]
pub struct MeshSafetyAttempt {
    pub stage: String,
    pub attempt: usize,
    pub accepted: bool,
    pub reason: String,
    pub vertices: usize,
    pub faces: usize,
    pub max_edge_mm: f32,
    pub max_aspect: f32,
    pub invalid: usize,
    pub degenerate: usize,
    pub parameter: f32,
}

/// Single offline step on retained measured TSDF samples, not a meshing preset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusionRecipe {
    pub flat: f32,
    pub round: f32,
    pub edge: f32,
    pub detail: f32,
    pub anchor: f32,
    pub limit_mm: f32,
}

impl Default for FusionRecipe {
    fn default() -> Self {
        Self { flat: 0.65, round: 0.35, edge: 0.9, detail: 0.75, anchor: 0.7, limit_mm: 0.05 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FusionAction {
    Preview,
    Apply(u64),
    Discard,
}

#[derive(Debug, Clone)]
pub struct SmoothingPreview {
    pub source: SceneNodeId,
    pub project_epoch: u64,
    pub source_revision: u64,
    pub recipe: FusionRecipe,
    /// False colors show displacement in mm; never write them as scan colors.
    pub cloud: std::sync::Arc<PointCloudBuffer>,
    pub changed_voxels: usize,
    pub supported: usize,
    pub peak_mm: f32,
    pub rms_mm: f32,
}
