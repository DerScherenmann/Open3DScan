//! Shared interactive 3D picking, clickable marker selection, coordinate preview,
//! and split-screen multi-scan alignment state between UI panels and the 3D viewport.

use egui::Color32;
use scan_api::SceneNodeId;
mod surface;
pub(crate) use surface::axis_name;

/// A 3D point picked by clicking a marker or surface point in the viewport.
#[derive(Debug, Clone, Copy)]
pub struct PickedPoint {
    pub pos_mm: [f32; 3],
    /// If snapped to a 3D marker, its index in the cloud's marker list.
    pub marker_index: Option<usize>,
}

/// Active 3D click-picking mode in the single main viewport.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SinglePickMode {
    #[default]
    None,
    /// Click up to 3 points or markers to define a floor removal plane.
    FloorThreePoint,
    /// Click 3D markers to toggle marker selection in Edit mode.
    SelectMarkers,
    /// Click up to 3 points or markers to define the X-Z base plane in Coordinate System Align.
    CoordThreePoint,
    /// Single or staged surface picks; surface.plane selects a datum fit.
    MetrologyCyl,
    PrecisionWall,
}

/// State for the split-screen two-scan marker/point-pair alignment workflow.
#[derive(Debug)]
pub struct SplitAlignState {
    pub active: bool,
    pub left_node: Option<SceneNodeId>,
    pub right_node: Option<SceneNodeId>,
    /// Completed correspondence pairs `(left_reference_point, right_moving_point)`.
    pub pairs: Vec<(PickedPoint, PickedPoint)>,
    /// User clicked Left scan first; waiting for matching click on Right scan.
    pub pending_left: Option<PickedPoint>,
    /// User clicked Right scan first; waiting for matching click on Left scan.
    pub pending_right: Option<PickedPoint>,
    /// Prefer snapping clicks to 3D markers within screen hit radius.
    pub snap_to_markers: bool,
    /// One-shot camera fit flags when switching scans in split view.
    pub fit_left_pending: bool,
    pub fit_right_pending: bool,
}

impl Default for SplitAlignState {
    fn default() -> Self {
        Self {
            active: false,
            left_node: None,
            right_node: None,
            pairs: Vec::new(),
            pending_left: None,
            pending_right: None,
            snap_to_markers: true,
            fit_left_pending: false,
            fit_right_pending: false,
        }
    }
}

impl SplitAlignState {
    pub fn clear_picks(&mut self) {
        self.pairs.clear();
        self.pending_left = None;
        self.pending_right = None;
    }

    pub fn record_left_click(&mut self, pt: PickedPoint) {
        if let Some(right_pt) = self.pending_right.take() {
            self.pairs.push((pt, right_pt));
        } else {
            self.pending_left = Some(pt);
        }
    }

    pub fn record_right_click(&mut self, pt: PickedPoint) {
        if let Some(left_pt) = self.pending_left.take() {
            self.pairs.push((left_pt, pt));
        } else {
            self.pending_right = Some(pt);
        }
    }
}

/// Distinct high-contrast palette for numbered correspondence pairs in split-screen alignment.
pub fn pair_color(index: usize) -> Color32 {
    const PALETTE: [Color32; 8] = [
        Color32::from_rgb(56, 189, 248),  // Cyan
        Color32::from_rgb(250, 204, 21),  // Yellow
        Color32::from_rgb(74, 222, 128),  // Green
        Color32::from_rgb(244, 114, 182), // Pink
        Color32::from_rgb(251, 146, 60),  // Orange
        Color32::from_rgb(167, 139, 250), // Violet
        Color32::from_rgb(45, 212, 191),  // Teal
        Color32::from_rgb(248, 113, 113), // Coral
    ];
    PALETTE[index % PALETTE.len()]
}

#[cfg(feature = "experimental-t14")]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum VoxelDisplay {
    #[default]
    Off,
    Reference,
    Reconstructed,
    Live,
}

/// Parameters the viewport pick sends with a cylinder measurement seed
/// (AP 1b first slice). Owned by the metrology panel, consumed one-shot by
/// the click.
#[derive(Debug, Clone, Copy)]
pub struct MetrologyPickParams {
    /// Sigma-exclusion factor of the final fit (0 = use all points).
    pub sigma_factor: f32,
    /// Hold the radius at this nominal value (mm), e.g. a reamed bore.
    pub held_radius_mm: Option<f32>,
    /// Axial evaluation window `[inset_lo, inset_hi]` in mm from the
    /// region's two axial ends (excludes chamfer, counterbore, bottom).
    pub window_inset_mm: Option<[f32; 2]>,
}

impl Default for MetrologyPickParams {
    fn default() -> Self {
        Self {
            sigma_factor: 0.0,
            held_radius_mm: None,
            window_inset_mm: None,
        }
    }
}

/// Shared interactive state between workflow panels (`EditPanel`, `AlignPanel`) and `ViewportWidget`.
#[derive(Debug, Default)]
pub struct ViewportInteraction {
    pub(crate) surface: surface::SurfacePick,
    pub(crate) hole_tool: crate::hole_tool::HoleTool,
    #[cfg(feature = "experimental-t14")]
    pub voxel_display: VoxelDisplay,
    #[cfg(feature = "experimental-t14")]
    pub focus_voxels: bool,
    pub single_pick_mode: SinglePickMode,
    pub precision_overlay: Option<(scan_api::PrecisionRecipe, bool)>,
    pub feature_overlay: Option<(scan_api::FeatureRecipe, bool, Option<usize>)>,
    pub floor_pick_points: Vec<PickedPoint>,
    pub floor_flip_normal: bool,
    pub selected_markers: Vec<usize>,
    pub(crate) scan_markers: scan_markers::Selection,
    pub coord_pick_points: Vec<PickedPoint>,
    pub coord_flip_up: bool,
    /// Parameters sent with the next metrology cylinder seed click.
    pub metrology_pick_params: MetrologyPickParams,
    /// Optional live transform preview `(target_node, preview_mat4)` while dragging Coord Align sliders.
    pub preview_transform: Option<(SceneNodeId, [[f32; 4]; 4])>,
    /// Force coordinate grid & X/Y/Z axes visible (e.g. during Coordinate System alignment).
    pub force_grid: bool,
    pub split_align: SplitAlignState,
}

pub(crate) mod scan_markers;

impl ViewportInteraction {
    pub fn cancel_single_pick(&mut self) {
        self.single_pick_mode = SinglePickMode::None;
    }

    pub fn toggle_marker_selected(&mut self, idx: usize) {
        if let Some(pos) = self.selected_markers.iter().position(|&m| m == idx) {
            self.selected_markers.remove(pos);
        } else {
            self.selected_markers.push(idx);
        }
    }
}
