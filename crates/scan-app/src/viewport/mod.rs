//! Modular Vulkan 3D viewport subsystem:
//! - [`pane`]: Shared `ViewportPane` base component (Vulkan target, camera orbit/pan/zoom, rendering)
//! - [`picking`]: Shared 3D projection, clickable marker picking, surface point picking, hit-testing
//! - [`overlays`]: Shared 2D-over-3D HUD overlays (banners, 3-point planes, marker rings, strokes)
//! - [`toolbar`]: Floating glass bottom viewport toolbar
//! - [`single`]: Main single-canvas viewport
//! - [`split`]: Side-by-side dual viewport for 2-scan marker / point-pair alignment

mod brush;
mod cylinder;
mod lasso;
mod surface;
mod region;
mod seam;
#[cfg(test)]
mod brush_tests;
pub(crate) mod guidance;
pub mod overlays;
mod pane;
pub(crate) mod picking;
mod single;
pub(crate) mod measurements;
mod split;
mod toolbar;
mod view_cube;
#[cfg(feature = "experimental-t14")]
mod voxels;
#[cfg(test)]
mod variant_tests;

use egui::{Pos2, Rect};
use scan_api::{AppStateSnapshot, ScannerBackend, SceneNodeId, UiCommand};

use crate::interaction::ViewportInteraction;
use pane::ViewportPane;

pub struct ViewportWidget {
    selected_count_cache: Option<((u64, SceneNodeId, u64), usize)>,
    main_pane: ViewportPane,
    region: Option<region::Session>,
    seam: Option<seam::Editor>,
    split_left_pane: ViewportPane,
    split_right_pane: ViewportPane,
    pub(crate) request_delete: bool,
    pub(crate) german: bool,
    pub(crate) whole_cloud_tool: bool,
    /// Isolate the staged result (or its original for comparison) without editing the tree.
    pub(crate) offline_preview: Option<scan_api::SceneNodeId>,
    pub show_grid: bool,
    pub show_markers: bool,
    pub(crate) export_preview: bool,
    pub show_laser_lines: bool,
    pub follow_scan: bool,
    pub scanner_cam_roll_quarters: u8,
    pub selection_additive: bool,
    body_gap_mm: f32,
    body_press: Option<(SceneNodeId, u64, u64, Rect)>,
    pub(crate) brush_radius_px: f32,
    auto_fitted_node: Option<SceneNodeId>,
    drag_start: Option<Pos2>,
    drag_end: Option<Pos2>,
    lasso_points: Vec<Pos2>,
    brush: Option<brush::Stroke>,
}

#[cfg(test)]
mod selection_cache_tests;

impl ViewportWidget {
    pub fn new(render_state: Option<&egui_wgpu::RenderState>) -> Self {
        Self {
            selected_count_cache: None,
            main_pane: ViewportPane::new(render_state, 800, 600),
            region: None,
            seam: None,
            split_left_pane: ViewportPane::new_lazy(),
            split_right_pane: ViewportPane::new_lazy(),
            request_delete: false,
            german: false,
            whole_cloud_tool: false,
            offline_preview: None,
            show_grid: true,
            show_markers: true,
            export_preview: false,
            show_laser_lines: true,
            follow_scan: true,
            scanner_cam_roll_quarters: 0,
            selection_additive: true,
            body_gap_mm: 0.5,
            body_press: None,
            brush_radius_px: 26.0,
            auto_fitted_node: None,
            drag_start: None,
            drag_end: None,
            lasso_points: Vec::new(),
            brush: None,
        }
    }

    /// Shared by the shell and viewport: count each revision only once.
    pub(crate) fn selected_point_count(&mut self, epoch: u64, id: Option<SceneNodeId>, backend: &dyn ScannerBackend) -> usize {
        let Some((id, buf)) = id.and_then(|id| backend.point_cloud_buffer(id).map(|buf| (id, buf))) else {
            self.selected_count_cache = None;
            return 0;
        };
        let key = (epoch, id, buf.revision);
        if let Some((cached, count)) = self.selected_count_cache && cached == key { return count; }
        let count = buf.selected.iter().take(buf.positions.len()).filter(|&&s| s).count();
        self.selected_count_cache = Some((key, count));
        count
    }

    pub fn fit_node(&mut self, snap: &AppStateSnapshot, id: SceneNodeId) {
        if let Some(node) = snap.scene.iter().find(|n| n.id == id) {
            if snap.scanner_pose.is_some_and(|sp| sp.attach_viewport) {
                self.follow_scan = false;
            }
            self.main_pane.camera.fit_bounds(node.bounds_mm);
        }
    }

    pub fn reset_camera(&mut self, snap: &AppStateSnapshot) {
        if snap.scanner_pose.is_some_and(|sp| sp.attach_viewport) {
            self.follow_scan = false;
        }
        self.main_pane.camera.reset();
    }

    pub fn zoom_camera(&mut self, scroll_delta: f32) {
        self.main_pane.zoom(scroll_delta);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
        backend: &dyn ScannerBackend,
        snap: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        time_secs: f64,
        show_selection_tools: bool,
        interaction: &mut ViewportInteraction,
        prefs: &crate::preferences::Preferences,
    ) -> Rect {
        // The paint editor owns the entire canvas, including primary presses.
        if show_selection_tools && !self.export_preview
            && let Some(editor) = crate::paint::get(ui.ctx())
        {
            self.clear_active_stroke();
            self.seam = None;
            return self.paint_regions(ui, render_state, backend, snap, editor);
        }
        self.region = None;
        let shading = toolbar::ShadingControls::new(snap, prefs, backend, &interaction.split_align);
        if interaction.split_align.active && !self.export_preview {
            self.clear_active_stroke();
            self.seam = None;
            let rect = self.ui_split_align(ui, render_state, backend, snap, interaction, shading.mode);
            shading.split_toolbar(ui, rect, commands);
            rect
        } else {
            self.ui_single(
                ui,
                render_state,
                backend,
                snap,
                commands,
                time_secs,
                show_selection_tools,
                interaction,
                shading,
            )
        }
    }

    fn clear_active_stroke(&mut self) {
        self.drag_start = None;
        self.drag_end = None;
        self.lasso_points.clear();
        self.body_press = None;
        self.brush = None;
    }
}
