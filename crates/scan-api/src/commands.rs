//! Domain-grouped command and event enums decoupling UI panels from backend execution.

use std::path::PathBuf;

use super::types::{
    AlignMethod, ButtonMappingConfig, CoordAlignAction, DecimateParams, DetectionTuning,
    ExportFormat, HoleFillParams, MeshParams, PrimitiveKind, ScanMode, ScannerId, SceneNodeId,
    SelectionTool, ShadingMode, TrackingMode,
};

/// Top-level command envelope routed by domain.
#[derive(Debug, Clone)]
pub enum UiCommand {
    Capture(CaptureCmd),
    Scene(SceneCmd),
    Edit(EditCmd),
    Mesh(MeshCmd),
    Metrology(MetrologyCmd),
    Project(ProjectCmd),
}

/// Hardware discovery, scan modes, laser/LED parameters, and capture session controls.
#[derive(Debug, Clone)]
pub enum CaptureCmd {
    RefreshDevice,
    SelectScanner(ScannerId),
    SetScanMode(ScanMode),
    SetTrackingMode(TrackingMode),
    SetColorMapping(bool),
    SetLaserEnabled(bool),
    SetLaserPower(u8),
    SetLedLevel(u8),
    /// 12 white texture/illumination LEDs (`0` = off, `1..=4` = brightness).
    SetWhiteLedLevel(u8),
    SetAutoExposure(bool),
    /// One-shot auto-exposure (Pentax Green Button): meter the live IR frame once,
    /// apply optimal exposure/gain, and lock into manual mode.
    AutoExposeOnce,
    SetExposureUs(u32),
    SetGain(u32),
    SetFusionRamMb(u32),
    SetPruneNoiseVoxels(bool),
    SetDetectionTuning(DetectionTuning),
    SetButtonConfig(ButtonMappingConfig),
    StartScan,
    PauseScan,
    StopScan,
    ToggleRawRecording(Option<PathBuf>),
    StartBoardCalibration { qr_payload: Option<String> },
    SaveGlobalMarkers(PathBuf),
    LoadGlobalMarkers(PathBuf),
}

/// Scene tree, viewport shading, selection tool, and undo/redo controls.
#[derive(Debug, Clone)]
pub enum SceneCmd {
    SelectNode(Option<SceneNodeId>),
    SetNodeVisible(SceneNodeId, bool),
    DeleteNode(SceneNodeId),
    RenameNode(SceneNodeId, String),
    SetSelectionTool(SelectionTool),
    SetShadingMode(ShadingMode),
    Undo,
    Redo,
}

/// Point cloud cleanup and multi-scan alignment commands.
#[derive(Debug, Clone)]
pub enum EditCmd {
    SelectPoints {
        target: SceneNodeId,
        indices: Vec<u32>,
        additive: bool,
        deselect: bool,
    },
    InvertSelection {
        target: SceneNodeId,
    },
    ClearSelection {
        target: SceneNodeId,
    },
    DeleteSelectedPoints,
    AutoRemoveFloor {
        target: SceneNodeId,
        distance_mm: f32,
    },
    RemoveFloorPlane {
        target: SceneNodeId,
        plane_normal: [f32; 3],
        plane_d: f32,
        distance_mm: f32,
        remove_below: bool,
    },
    DeleteMarkers {
        target: SceneNodeId,
        indices: Vec<usize>,
    },
    RemoveOutliers {
        target: SceneNodeId,
        std_ratio: f32,
    },
    RemoveIsolatedComponents {
        target: SceneNodeId,
        min_ratio: f32,
    },
    RemoveLowQualityPoints {
        target: SceneNodeId,
        /// Minimum scan quality in `0.0..=1.0` required to keep a point.
        min_quality: f32,
    },
    PreviewCleanup {
        target: SceneNodeId,
        std_ratio: Option<f32>,
        min_island_ratio: Option<f32>,
        min_quality: Option<f32>,
    },
    AlignToCoordSystem {
        target: SceneNodeId,
        action: CoordAlignAction,
    },
    AlignScans {
        sources: Vec<SceneNodeId>,
        method: AlignMethod,
    },
    AlignPairByPoints {
        reference: SceneNodeId,
        moving: SceneNodeId,
        /// `(reference_point_mm, moving_point_mm)` correspondence pairs (at least 3).
        pairs: Vec<([f32; 3], [f32; 3])>,
        refine_icp: bool,
    },
    MergeScans {
        sources: Vec<SceneNodeId>,
        voxel_mm: f32,
    },
}

/// Surface reconstruction, mesh repair, decimation, and UV texture mapping commands.
#[derive(Debug, Clone)]
pub enum MeshCmd {
    FuseAndMesh {
        source: SceneNodeId,
        params: MeshParams,
    },
    FillHoles {
        target: SceneNodeId,
        params: HoleFillParams,
    },
    SmoothMesh {
        target: SceneNodeId,
        iterations: u32,
        lambda: f32,
    },
    DecimateMesh {
        target: SceneNodeId,
        params: DecimateParams,
    },
    ComputeTexture {
        target: SceneNodeId,
    },
}

/// Pro reverse-engineering and metrology inspection commands.
#[derive(Debug, Clone)]
pub enum MetrologyCmd {
    ImportCadStep(PathBuf),
    FitPrimitive {
        target: SceneNodeId,
        kind: PrimitiveKind,
    },
    DatumAlign321 {
        target: SceneNodeId,
    },
    ComputeDeviationMap {
        scan: SceneNodeId,
        reference: SceneNodeId,
    },
    SliceCrossSection {
        target: SceneNodeId,
        plane_normal: [f32; 3],
        offset_mm: f32,
    },
}

/// Project persistence and 3D/CAD file export commands.
#[derive(Debug, Clone)]
pub enum ProjectCmd {
    NewProject,
    OpenProject(PathBuf),
    SaveProject(PathBuf),
    ExportNode {
        target: SceneNodeId,
        format: ExportFormat,
        path: PathBuf,
    },
}

/// Asynchronous notifications emitted by [`super::ScannerBackend`] for toasts, dialogs, and redraws.
#[derive(Debug, Clone)]
pub enum BackendEvent {
    ToastInfo(String),
    ToastWarning(String),
    ToastError(String),
    NodeCreated(SceneNodeId),
    ViewportZoom(f32),
    NodeUpdated(SceneNodeId),
    CameraFrameUpdated,
}
