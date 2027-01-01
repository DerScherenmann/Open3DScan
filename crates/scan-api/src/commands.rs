//! Domain-grouped command and event enums decoupling UI panels from backend execution.

use std::path::PathBuf;

use super::resolution::ResolutionMode;
use super::types::{
    AlignMethod, ButtonMappingConfig, CoordAlignAction, DatumId, DecimateParams,
    DetectionTuning, ExportFormat, HoleFillParams, MeshGoals, MeshOutputTopology, MeshParams,
    PrimitiveKind, ReconstructionMethod, ScanMode, ScannerId, SceneNodeId, SelectionTool,
    ShadingMode, TrackingMode,
};

/// Top-level command envelope routed by domain.
#[derive(Debug, Clone)]
pub enum UiCommand {
    /// Explicit, revision-checked source for offline mesh generation and fusion only.
    WithCloudSource {
        source: SceneNodeId,
        project_epoch: u64,
        revision: u64,
        command: Box<UiCommand>,
    },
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
    SetRecording(crate::RecordingSettings),
    SetMarkerMode(crate::MarkerMode),
    /// Change the registration eligibility of scan-local markers only.
    SetMarkerRole {
        epoch: u64,
        node: SceneNodeId,
        expected: Vec<crate::DetectedMarker>,
        indices: Vec<usize>,
        role: crate::MarkerRole,
    },
    /// Remove selected tracking references, not geometry. Reject stale index lists
    /// if the project, active scan or ordered marker snapshot changed.
    DeleteScanMarkers {
        epoch: u64,
        node: SceneNodeId,
        expected: Vec<super::types::DetectedMarker>,
        indices: Vec<usize>,
    },
    /// Query passive device presence without opening the scanner.
    RefreshPresence,
    RefreshDevice,
    SelectScanner(ScannerId),
    /// Read local preferences only for the already active, disarmed scanner.
    ReloadScannerProfile(ScannerId),
    SetScanMode(ScanMode),
    SetTrackingMode(TrackingMode),
    /// Software-only geometry assistance for 7-line marker scans, disarmed only.
    SetHybridTracking(bool),
    SetColorMapping(bool),
    SetLaserEnabled(bool),
    SetLaserPower(u8),
    /// Software plane selection and optional binary marker illumination override.
    SetBlueOptions { mask: u8, marker_light: Option<bool> },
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
    SetMemoryPolicy { automatic: bool, manual_mb: u32, reserve_pct: u8 },
    SetNoiseFilter(crate::NoiseFilter),
    SetPruneNoiseVoxels(bool),
    SetDetectionTuning(DetectionTuning),
    SetLiveResolution(ResolutionMode),
    /// Manual two-level volume: coarse edge in mm, detail is exactly half.
    SetManualResolution(f32),
    SetButtonConfig(ButtonMappingConfig),
    ListenForStart(ScannerId),
    /// Explicit, session-local idle cooling request. Never persisted.
    SetQuietFan { scanner: ScannerId, quiet: bool },
    CancelStartListener,
    StartScan,
    /// Resume the chosen retained marker scan, never a new node.
    ContinueScan { node: SceneNodeId, epoch: u64 },
    /// One-based journal ID; archived suffixes remain addressable.
    SeekScan { node: SceneNodeId, epoch: u64, frame: usize },
    /// Offline reconstruction of the selected journal branch as a separate cloud.
    BalanceScan { node: SceneNodeId, epoch: u64, cursor: usize, cap: u8 },
    PauseScan,
    /// Same semantics as the physical scanner Start button: armed → active scanning,
    /// scanning → pause, paused → resume. Lets the user drive pause/resume from the UI
    /// without grabbing the scanner.
    ToggleScan,
    StopScan,
    ToggleRawRecording(Option<PathBuf>),
    StartBoardCalibration { qr_payload: Option<String> },
    SaveGlobalMarkers(PathBuf),
    LoadGlobalMarkers(PathBuf),
    ClearGlobalMarkers,
    /// Level the reusable template for new acquisitions, never a stored scan.
    SetTurntablePlane(bool),
    /// Suspend or resume idle physical scanner button polling (e.g. while the dedicated
    /// CBR1 Calibration Wizard owns the USB scanner).
    SetIdleButtonsSuspended(bool),
}

/// Scene tree, viewport shading, selection tool, and undo/redo controls.
#[derive(Debug, Clone)]
pub enum SceneCmd {
    SelectNode(Option<SceneNodeId>),
    /// Restore the exact archived report without reconstruction. Changes active_node;
    /// scanner-follow camera policy remains the consumer's responsibility.
    SelectArchivedVariant(crate::ArchivedVariantSelection),
    /// Validate both partners before changing report, selection or visibility.
    ShowArchivedVariant(crate::ArchivedVariantShow),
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
    ReviseCut {
        epoch: u64,
        history: crate::CutHistory,
        index: usize,
        step: crate::FloorCut,
    },
    /// Run one point filter on the explicit, revision-bound selection only.
    OnSelection { target: SceneNodeId, epoch: u64, revision: u64, command: Box<EditCmd> },
    SelectBody {
        target: SceneNodeId,
        epoch: u64,
        revision: u64,
        seed: u32,
        gap_mm: f32,
        additive: bool,
        deselect: bool,
    },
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
    RebuildMerge {
        project_epoch: u64,
        recipe: crate::MergeRecipe,
        sources: Vec<(SceneNodeId, u64)>,
        voxel_mm: f32,
        variant: bool,
    },
    /// Studio merge binds each chosen source to the reviewed revision.
    MergeCloudInputs {
        project_epoch: u64,
        sources: Vec<(SceneNodeId, u64)>,
        voxel_mm: f32,
    },
    MergeScans {
        sources: Vec<SceneNodeId>,
        voxel_mm: f32,
    },
}

/// Explicit offline processing only. Never infer a method from file contents.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ReplayMethod {
    #[default]
    Ray,
    Surface,
    Huber,
    Restore(SceneNodeId),
    Legacy,
}

/// Surface reconstruction, mesh repair, decimation, and UV texture mapping commands.
#[derive(Debug, Clone)]
pub enum MeshCmd {
    QualityMerge {
        source: SceneNodeId,
        tolerance_mm: f32,
        seam: Option<std::sync::Arc<crate::SeamRule>>,
    },
    Rebuild {
        project_epoch: u64,
        expected: Box<crate::ParametricMesh>,
        draft: Box<crate::ParametricMesh>,
        action: crate::RebuildAction,
    },
    SmoothFusion {
        source: SceneNodeId,
        project_epoch: u64,
        recipe: crate::FusionRecipe,
        action: crate::FusionAction,
    },
    SolidCopy {
        target: SceneNodeId, project_epoch: u64, grid_mm: f32, base_mm: f32,
        trim_mm: f32, keep: f32, gap_mm: f32, preserve: bool, pca: bool, end_arc: bool,
    },
    /// Studio part workflow. Solid is a strict, single-shell volume contract.
    PartMesh {
        source: SceneNodeId,
        goals: MeshGoals,
        method: ReconstructionMethod,
        topology: MeshOutputTopology,
        max_perimeter_mm: f32,
        solid: bool,
        /// Explicitly omit minor disconnected islands. Never used for solids.
        main_only: bool,
    },
    RepairCopy { target: SceneNodeId, project_epoch: u64 },
    /// Explicit meshing override. Zero disables filling; not applicable to edits.
    WithHoleLimit { max_perimeter_mm: f32, command: Box<MeshCmd> },
    DetectFeatures { source: SceneNodeId, project_epoch: u64 },
    FeatureMesh { recipe: crate::FeatureRecipe, project_epoch: u64 },
    RemoveFeatures { source: SceneNodeId, project_epoch: u64 },
    DetachPrecision { project_epoch: u64, index: usize, expected: crate::PrecisionRevision },
    Precision { project_epoch: u64, recipe: crate::PrecisionRecipe, action: crate::PrecisionAction },
    /// Store the shared mesh resolution mode (persisted with scan profiles; displayed
    /// in the meshing panel and reported with every generated mesh).
    SetResolution {
        mode: ResolutionMode,
    },
    ReconstructMeasured {
        method: ReplayMethod,
        raw: PathBuf,
        derived: PathBuf,
        mode: ResolutionMode,
        project_epoch: u64,
    },
    FusionPreview(crate::FusionRequest, std::sync::Arc<std::sync::atomic::AtomicBool>),
    FusionApply(crate::FusionRequest),
    /// Publish this exact preview and its full-resolution triangle surface together.
    FusionModel(crate::FusionRequest, u64),
    FusionCancel,
    FuseAndMesh {
        source: SceneNodeId,
        params: MeshParams,
    },
    /// Goal-directed reconstruction from the retained scan-time TSDF volume (falls
    /// back to re-integrating the point cloud for imported nodes). The eight goal
    /// axes drive extraction method, topology, quality-adaptive smoothing, burr
    /// suppression, edge sharpening, hole filling, and decimation; the result
    /// carries a per-vertex deviation map against the original scan surface.
    GoalMesh {
        source: SceneNodeId,
        goals: MeshGoals,
        /// Optional user override of the recipe-derived face topology.
        topology: Option<MeshOutputTopology>,
        /// Optional user override of the recipe-derived reconstruction method.
        method: Option<ReconstructionMethod>,
    },
    /// Recompute the per-vertex deviation map of an existing mesh against a
    /// reference (retained TSDF volume preferred, reference cloud otherwise).
    AnalyzeDeviation {
        mesh: SceneNodeId,
        reference: SceneNodeId,
    },
    FillHoles {
        target: SceneNodeId,
        params: HoleFillParams,
    },
    /// Apply only the explicitly previewed rim on the same project and mesh revision.
    FillSelectedHole {
        target: SceneNodeId,
        project_epoch: u64,
        revision: u64,
        rim: Vec<(u32, [f32; 3])>,
        max_perimeter_mm: f32,
        follow: f32,
        preview_center: Option<[f32; 3]>,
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
    /// Cancel the currently running background mesh job, if any.
    CancelJob,
}

/// Pro reverse-engineering and metrology inspection commands.
#[derive(Debug, Clone)]
pub enum MetrologyCmd {
    /// Full-resolution picks on one immutable source revision. Never recolors the source.
    FitSurface {
        target: SceneNodeId, project_epoch: u64, revision: u64,
        seeds: Vec<[f32; 3]>, automatic: u8, plane: bool,
        constraint: Option<super::types::AxisConstraint>, sigma_factor: f32,
        held_radius_mm: Option<f32>, window_inset_mm: Option<[f32; 2]>,
    },
    PickPrecision { target: SceneNodeId, project_epoch: u64, seed_mm: [f32; 3] },
    ImportCadStep(PathBuf),
    FitPrimitive {
        target: SceneNodeId,
        kind: PrimitiveKind,
    },
    /// Free Gauß cylinder measurement from a clicked seed point (AP 1b first
    /// slice): nearest source point → robust patch estimate → region growing
    /// → clipped best fit → signed residual map + report. Same fit service as
    /// [`MetrologyCmd::FitPrimitive`] and brush selections; computed on the
    /// unedited source revision, never on smoothed or decimated previews.
    FitCylinderFromPoint {
        target: SceneNodeId,
        /// Seed position in the node's local frame (mm); the nearest point wins.
        seed_mm: [f32; 3],
        /// Sigma-exclusion factor of the final fit (0 = use all points).
        sigma_factor: f32,
        /// Hold the radius at this nominal value (known bore), mm.
        held_radius_mm: Option<f32>,
        /// Axial evaluation window `[inset_lo, inset_hi]` in mm from the
        /// region's two axial ends (excludes e.g. chamfer, counterbore, bottom).
        window_inset_mm: Option<[f32; 2]>,
    },
    FitConstrainedCylinderFromPoint {
        target: SceneNodeId, project_epoch: u64, seed_mm: [f32; 3],
        sigma_factor: f32, held_radius_mm: Option<f32>, window_inset_mm: Option<[f32; 2]>,
        constraint: super::types::AxisConstraint,
    },
    /// Re-evaluate the exact original selection, appending a new measurement.
    RefitCylinder {
        report_index: usize,
        project_epoch: u64,
        sigma_factor: f32,
        held_radius_mm: Option<f32>,
        window_inset_mm: Option<[f32; 2]>,
    },
    /// Fit a project datum plane from a clicked seed (matrix row 16):
    /// least-squares plane (row 1) over the deterministic nearest patch of
    /// the node's unedited source revision. Creates a named, persistent
    /// datum object.
    AddDatumFromSeed {
        target: SceneNodeId,
        /// Seed position in the node's local frame (mm); the nearest point wins.
        seed_mm: [f32; 3],
        name: String,
    },
    /// Display-only rename of a datum. Never bumps the geometry revision
    /// and never marks dependents stale.
    RenameDatum {
        datum: DatumId,
        name: String,
    },
    /// Geometry change of a datum (move/reorient): bumps `geometry_revision`
    /// and marks dependent measurements as needing recomputation —
    /// transitively along the dependency chain (B parallel to A, A
    /// perpendicular to this datum ⇒ both stale).
    MoveDatum {
        datum: DatumId,
        point: [f64; 3],
        /// New normal; stored normalized. Zero length is refused.
        normal: [f64; 3],
    },
    /// Delete a datum. Refused while measurements depend on it unless
    /// `force` — dependents are marked stale, never silently deleted.
    DeleteDatum {
        datum: DatumId,
        force: bool,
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


#[derive(Debug, Clone)]
pub enum ProjectCmd {
    NewProject,
    /// Explicitly confirmed discard. Never apply to a different project generation.
    DiscardProject { epoch: u64 },
    OpenProject(PathBuf),
    SaveProject(PathBuf),
    /// Activate a new working node from the read-only source child of `node`.
    CloneOriginal { node: SceneNodeId, epoch: u64 },
    /// Materialize only the selected working points as a new independent region.
    ExtractSelection { node: SceneNodeId, epoch: u64, revision: u64 },
    /// Count serialized project bytes on the worker, without writing a file.
    EstimateProject { request: u64, epoch: u64 },
    /// Create a new standalone working-state copy without rebinding quick save.
    SaveCompactCopy { path: PathBuf, epoch: u64 },
    ExportNode {
        target: SceneNodeId,
        format: ExportFormat,
        path: PathBuf,
    },
    /// Portable archive export (T11): saves the current project, bundles it
    /// with the listed raw/derived side files, and writes one relocatable
    /// archive with per-entry CRC32 integrity checks.
    ExportPortable {
        out: PathBuf,
        extras: Vec<PathBuf>,
    },
}

/// Asynchronous notifications emitted by [`super::ScannerBackend`] for toasts, dialogs, and redraws.
#[derive(Debug, Clone)]
pub enum BackendEvent {
    /// Once after a successful Stop and final surface/recording drain, never on pause or load.
    ScanFinalized { epoch: u64, node: SceneNodeId, revision: u64, cursor: usize },
    ToastInfo(String),
    ToastWarning(String),
    ToastError(String),
    NodeCreated(SceneNodeId),
    ViewportZoom(f32),
    NodeUpdated(SceneNodeId),
    CameraFrameUpdated,
}
