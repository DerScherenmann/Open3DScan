//! Domain-grouped command and event enums decoupling UI panels from backend execution.

use std::path::PathBuf;

use super::types::{
    AlignMethod, DecimateParams, ExportFormat, HoleFillParams, MeshParams, PrimitiveKind, ScanMode,
    ScannerId, SceneNodeId, SelectionTool, ShadingMode, TrackingMode,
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
    SetLaserEnabled(bool),
    SetLaserPower(u8),
    SetLedLevel(u8),
    SetAutoExposure(bool),
    SetExposureUs(u32),
    SetGain(u32),
    SetFusionRamMb(u32),
    SetPruneNoiseVoxels(bool),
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
    SelectPoints { target: SceneNodeId, indices: Vec<u32>, additive: bool },
    InvertSelection { target: SceneNodeId },
    ClearSelection { target: SceneNodeId },
    DeleteSelectedPoints,
    AutoRemoveFloor { target: SceneNodeId, distance_mm: f32 },
    RemoveOutliers { target: SceneNodeId, std_ratio: f32 },
    RemoveIsolatedComponents { target: SceneNodeId, min_ratio: f32 },
    AlignScans { sources: Vec<SceneNodeId>, method: AlignMethod },
}

/// Surface reconstruction, mesh repair, decimation, and UV texture mapping commands.
#[derive(Debug, Clone)]
pub enum MeshCmd {
    FuseAndMesh { source: SceneNodeId, params: MeshParams },
    FillHoles { target: SceneNodeId, params: HoleFillParams },
    SmoothMesh { target: SceneNodeId, iterations: u32, lambda: f32 },
    DecimateMesh { target: SceneNodeId, params: DecimateParams },
    ComputeTexture { target: SceneNodeId },
}

/// Pro reverse-engineering and metrology inspection commands.
#[derive(Debug, Clone)]
pub enum MetrologyCmd {
    ImportCadStep(PathBuf),
    FitPrimitive { target: SceneNodeId, kind: PrimitiveKind },
    DatumAlign321 { target: SceneNodeId },
    ComputeDeviationMap { scan: SceneNodeId, reference: SceneNodeId },
    SliceCrossSection { target: SceneNodeId, plane_normal: [f32; 3], offset_mm: f32 },
}

/// Project persistence and 3D/CAD file export commands.
#[derive(Debug, Clone)]
pub enum ProjectCmd {
    NewProject,
    OpenProject(PathBuf),
    SaveProject(PathBuf),
    ExportNode { target: SceneNodeId, format: ExportFormat, path: PathBuf },
}

/// Asynchronous notifications emitted by [`super::ScannerBackend`] for toasts, dialogs, and redraws.
#[derive(Debug, Clone)]
pub enum BackendEvent {
    ToastInfo(String),
    ToastWarning(String),
    ToastError(String),
    NodeCreated(SceneNodeId),
    NodeUpdated(SceneNodeId),
    CameraFrameUpdated,
}
