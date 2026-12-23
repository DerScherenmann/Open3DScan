//! Pure data structures shared between the `raptor-app` UI/viewport and backend implementations.

use std::path::PathBuf;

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
/// Maximum configurable TSDF fusion RAM budget in MiB (8 GiB -> ~134.2M voxels).
pub const FUSION_RAM_MAX_MB: u32 = 8192;

/// Convert a fusion RAM budget in MiB to a maximum TSDF voxel count.
pub fn max_voxels_for_ram_mb(ram_mb: u32) -> usize {
    let clamped = ram_mb.clamp(FUSION_RAM_MIN_MB, FUSION_RAM_MAX_MB) as usize;
    clamped * (1024 * 1024 / BYTES_PER_TSDF_VOXEL)
}

/// Operator guidance when manual exposure is under- or over-exposed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ExposureHint {
    #[default]
    Optimal,
    TooDark,
    TooBright,
}

/// Configurable action bound to a physical CR-Scan Raptor button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScannerButtonAction {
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
    pub const ALL: [Self; 15] = [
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
    /// Live TSDF fusion voxel size in mm (`0.2..=2.0`).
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

#[derive(Debug, Clone)]
pub struct DeviceStatus {
    pub connected: bool,
    pub active_scanner_id: Option<ScannerId>,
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
    pub tracking_health: TrackingHealth,
    pub laser_enabled: bool,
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
    /// TSDF fusion volume RAM limit in MiB (`256..=8192`)
    pub fusion_ram_mb: u32,
    /// Periodically evict stale single-hit (`weight < 2`) noise voxels during fusion
    pub prune_noise_voxels: bool,
    /// Live marker/laser/voxel sensitivity tuning.
    pub tuning: DetectionTuning,
    /// Physical scanner button mappings.
    pub button_config: ButtonMappingConfig,
    pub fps: f32,
    /// Median target distance in mm (optimal Raptor range: 150..400 mm)
    pub working_distance_mm: Option<f32>,
    /// 16-bin normalized distance histogram across the scanner's distance bar range
    pub distance_histogram: [f32; 16],
    pub total_points: usize,
    pub detected_markers: usize,
    pub imu_temp_c: Option<f32>,
}

impl Default for DeviceStatus {
    fn default() -> Self {
        Self {
            connected: false,
            active_scanner_id: None,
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
            tracking_health: TrackingHealth::Idle,
            laser_enabled: false,
            laser_power: 4,
            led_level: 0,
            white_led_level: 0,
            auto_exposure: true,
            exposure_hint: ExposureHint::Optimal,
            exposure_us: 2403,
            gain: 1000,
            fusion_ram_mb: DEFAULT_FUSION_RAM_MB,
            prune_noise_voxels: true,
            tuning: DetectionTuning::default(),
            button_config: ButtonMappingConfig::default(),
            fps: 0.0,
            working_distance_mm: None,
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

/// Flat GPU-ready triangle mesh buffers.
#[derive(Debug, Clone, Default)]
pub struct MeshBuffer {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors_rgba: Vec<[u8; 4]>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<[u32; 3]>,
    pub deviation_mm: Option<Vec<f32>>,
    pub revision: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum SelectionTool {
    #[default]
    None,
    Box,
    Lasso,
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
    /// Target voxel / point spacing in mm (`0.02..=2.0`).
    pub resolution_mm: f32,
    pub watertight: bool,
    pub poisson_depth: u32,
}

impl Default for MeshParams {
    fn default() -> Self {
        Self {
            resolution_mm: 0.1,
            watertight: true,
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
#[derive(Debug, Clone, Copy)]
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

/// Complete read-only UI state snapshot polled each frame by `egui`.
#[derive(Debug, Clone, Default)]
pub struct AppStateSnapshot {
    pub device: DeviceStatus,
    pub available_scanners: Vec<DiscoveredScannerInfo>,
    pub recording_raw: bool,
    pub project_path: Option<PathBuf>,
    pub scene: Vec<SceneNode>,
    pub active_node: Option<SceneNodeId>,
    pub selection_tool: SelectionTool,
    pub shading_mode: ShadingMode,
    pub can_undo: bool,
    pub can_redo: bool,
    pub active_job: Option<JobProgress>,
    pub logs: Vec<LogEntry>,
    pub markers: Vec<DetectedMarker>,
    pub scanner_pose: Option<ScannerCameraPose>,
    pub laser_lines: Vec<LaserLineSegment>,
}
