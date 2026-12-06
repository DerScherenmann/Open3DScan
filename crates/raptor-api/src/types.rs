//! Pure data structures shared between the `raptor-app` UI/viewport and backend implementations.

use std::path::PathBuf;

/// Unique handle for a point cloud, mesh, CAD reference, primitive, or cross-section in the scene.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SceneNodeId(pub u64);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanMode {
    BlueLaser7Line,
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

#[derive(Debug, Clone)]
pub struct DeviceStatus {
    pub connected: bool,
    pub product_name: String,
    pub firmware_version: String,
    pub hardware_version: String,
    pub sdk_version: String,
    pub usb_speed_mbps: String,
    pub scan_mode: ScanMode,
    pub tracking_mode: TrackingMode,
    pub session_state: ScanSessionState,
    pub tracking_health: TrackingHealth,
    pub laser_enabled: bool,
    /// `0..=4`
    pub laser_power: u8,
    /// `0..=6`
    pub led_level: u8,
    /// Exposure in microseconds (`100..=6000`)
    pub exposure_us: u32,
    pub fps: f32,
    /// Median target distance in mm (optimal Raptor range: 150..400 mm)
    pub working_distance_mm: Option<f32>,
    /// 16-bin normalized distance histogram across 100..500 mm for the live HUD bar
    pub distance_histogram: [f32; 16],
    pub total_points: usize,
    pub detected_markers: usize,
    pub imu_temp_c: Option<f32>,
}

impl Default for DeviceStatus {
    fn default() -> Self {
        Self {
            connected: false,
            product_name: "CR-Scan Raptor".into(),
            firmware_version: "—".into(),
            hardware_version: "—".into(),
            sdk_version: "—".into(),
            usb_speed_mbps: "—".into(),
            scan_mode: ScanMode::BlueLaser7Line,
            tracking_mode: TrackingMode::Marker,
            session_state: ScanSessionState::Disconnected,
            tracking_health: TrackingHealth::Idle,
            laser_enabled: false,
            laser_power: 4,
            led_level: 0,
            exposure_us: 2403,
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
    /// Incremented whenever buffers mutate so the renderer knows when to re-upload.
    pub revision: u64,
}

/// Flat GPU-ready triangle mesh buffers.
#[derive(Debug, Clone, Default)]
pub struct MeshBuffer {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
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
    Brush { radius_px: f32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ShadingMode {
    #[default]
    Solid,
    Wireframe,
    VertexColor,
    Textured,
    Matcap,
    DeviationHeatmap,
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

/// Complete read-only UI state snapshot polled each frame by `egui`.
#[derive(Debug, Clone, Default)]
pub struct AppStateSnapshot {
    pub device: DeviceStatus,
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
}
