//! Modular Vulkan 3D viewport subsystem:
//! - [`pane`]: Shared `ViewportPane` base component (Vulkan target, camera orbit/pan/zoom, rendering)
//! - [`picking`]: Shared 3D projection, clickable marker picking, surface point picking, hit-testing
//! - [`overlays`]: Shared 2D-over-3D HUD overlays (banners, 3-point planes, marker rings, strokes)
//! - [`toolbar`]: Floating glass bottom viewport toolbar
//! - [`single`]: Main single-canvas viewport
//! - [`split`]: Side-by-side dual viewport for 2-scan marker / point-pair alignment

mod overlays;
mod pane;
mod picking;
mod single;
mod split;
mod toolbar;

use egui::{Pos2, Rect};
use scan_api::{AppStateSnapshot, ScannerBackend, SceneNodeId, UiCommand};

use crate::interaction::ViewportInteraction;
use pane::ViewportPane;

pub struct ViewportWidget {
    main_pane: ViewportPane,
    split_left_pane: ViewportPane,
    split_right_pane: ViewportPane,
    pub show_grid: bool,
    pub show_markers: bool,
    pub show_laser_lines: bool,
    pub follow_scan: bool,
    pub scanner_cam_roll_quarters: u8,
    pub selection_additive: bool,
    brush_radius_px: f32,
    auto_fitted_node: Option<SceneNodeId>,
    drag_start: Option<Pos2>,
    drag_end: Option<Pos2>,
    lasso_points: Vec<Pos2>,
}

impl ViewportWidget {
    pub fn new(render_state: Option<&egui_wgpu::RenderState>) -> Self {
        Self {
            main_pane: ViewportPane::new(render_state, 800, 600),
            split_left_pane: ViewportPane::new_lazy(),
            split_right_pane: ViewportPane::new_lazy(),
            show_grid: true,
            show_markers: true,
            show_laser_lines: true,
            follow_scan: true,
            scanner_cam_roll_quarters: 0,
            selection_additive: true,
            brush_radius_px: 26.0,
            auto_fitted_node: None,
            drag_start: None,
            drag_end: None,
            lasso_points: Vec::new(),
        }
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
        self.main_pane.camera.zoom(scroll_delta);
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
    ) -> Rect {
        if interaction.split_align.active {
            self.ui_split_align(ui, render_state, backend, snap, interaction)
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
            )
        }
    }

    fn clear_active_stroke(&mut self) {
        self.drag_start = None;
        self.drag_end = None;
        self.lasso_points.clear();
    }
}
