//! Single full-bleed 3D Vulkan viewport with Box/Lasso/Brush selection, 3D marker/plane picking,
//! live coordinate transform preview, and floating glass toolbar.

use egui::{Rect, Sense, Vec2};
use scan_api::{
    AppStateSnapshot, DetectedMarker, EditCmd, ScanSessionState, ScannerBackend, SceneNodeId,
    SceneNodeKind, SelectionTool, ShadingMode, UiCommand,
};
use scan_compute::camera::mat4_mul;

use super::ViewportWidget;
use super::overlays::{
    paint_info_banner, paint_marker_hover_ring, paint_selected_markers, paint_selection_stroke,
    paint_three_point_plane_overlay, paint_tracking_banner,
};
use super::pane::transform_markers;
use super::picking::{
    collect_node_markers, hit_test_points, pick_marker, pick_point_or_marker, point_in_polygon,
};
use crate::interaction::{SinglePickMode, ViewportInteraction};
use crate::theme::{ACCENT_CYAN, STATUS_RED, STATUS_YELLOW};

impl ViewportWidget {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn ui_single(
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
        let avail = ui.available_size().max(Vec2::new(64.0, 64.0));
        let (rect, response) = ui.allocate_exact_size(avail, Sense::click_and_drag());
        let aspect = rect.width() / rect.height().max(1.0);

        let active_cloud_id = snap.active_node.filter(|id| {
            snap.scene
                .iter()
                .any(|n| n.id == *id && n.kind == SceneNodeKind::PointCloud)
        });
        let selected_count = active_cloud_id
            .and_then(|id| backend.point_cloud_buffer(id))
            .map(|b| b.selected.iter().filter(|&&s| s).count())
            .unwrap_or(0);

        let pick_mode = interaction.single_pick_mode;
        let selection_active = show_selection_tools
            && snap.selection_tool != SelectionTool::None
            && pick_mode == SinglePickMode::None;
        let shift_held = ui.input(|i| i.modifiers.shift);
        let ctrl_held = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);
        let scanner_pose_active = snap.scanner_pose.is_some_and(|sp| sp.attach_viewport);

        let user_moved_camera = self.main_pane.handle_camera_input(ui, &response);
        if user_moved_camera {
            self.clear_active_stroke();
        } else if response.dragged_by(egui::PointerButton::Primary)
            && selection_active
            && let Some(pos) = response.interact_pointer_pos()
        {
            let drag_started = response.drag_started_by(egui::PointerButton::Primary);
            self.handle_selection_drag(
                snap,
                backend,
                active_cloud_id,
                rect,
                aspect,
                pos,
                drag_started,
                shift_held,
                ctrl_held,
                commands,
            );
        }

        if response.drag_stopped_by(egui::PointerButton::Primary) && selection_active {
            self.commit_selection_stroke(
                snap,
                backend,
                active_cloud_id,
                rect,
                aspect,
                shift_held,
                ctrl_held,
                commands,
            );
            self.clear_active_stroke();
        }

        if user_moved_camera && scanner_pose_active {
            self.follow_scan = false;
        }

        // Follow scanner pose during Armed/Scanning; detach on Pause/Stop or user orbit.
        let user_dragging = response.dragged_by(egui::PointerButton::Primary)
            || response.dragged_by(egui::PointerButton::Middle)
            || response.dragged_by(egui::PointerButton::Secondary);
        if self.follow_scan
            && let Some(sp) = snap.scanner_pose
            && sp.attach_viewport
        {
            let rolled_up = roll_up_vector(
                sp.eye_mm,
                sp.target_mm,
                sp.up_mm,
                self.scanner_cam_roll_quarters,
            );
            self.main_pane
                .camera
                .set_look_at(sp.eye_mm, sp.target_mm, rolled_up, 0.25);
        } else if self.follow_scan
            && snap.scanner_pose.is_none()
            && !user_dragging
            && snap.device.session_state == ScanSessionState::Scanning
            && let Some(active_id) = snap.active_node
            && let Some(node) = snap.scene.iter().find(|n| n.id == active_id)
            && node.vertex_count > 0
            && self.auto_fitted_node != Some(active_id)
        {
            self.main_pane.camera.fit_bounds(node.bounds_mm);
            self.auto_fitted_node = Some(active_id);
        }

        // Gather visible nodes (applying live Coordinate System preview transform if any)
        let is_live_scan = snap.device.session_state == ScanSessionState::Scanning
            || snap.device.session_state == ScanSessionState::Paused;
        let mut nodes_to_render = Vec::new();
        let mut scene_markers: Vec<DetectedMarker> = Vec::new();
        for node in &snap.scene {
            if !node.visible {
                continue;
            }
            let model = if let Some((pid, pmat)) = interaction.preview_transform
                && pid == node.id
            {
                mat4_mul(pmat, node.transform)
            } else {
                node.transform
            };
            nodes_to_render.push((node, model));
            if !is_live_scan && node.kind == SceneNodeKind::PointCloud {
                let raw_markers = collect_node_markers(backend, snap, node.id);
                scene_markers.extend(transform_markers(&raw_markers, model));
            }
        }

        let markers_to_draw: &[DetectedMarker] = if !is_live_scan && !scene_markers.is_empty() {
            &scene_markers
        } else {
            &snap.markers
        };
        let render_grid = (self.show_grid || interaction.force_grid) && show_selection_tools;
        let effective_shading =
            if show_selection_tools && snap.shading_mode == ShadingMode::ScanQuality {
                ShadingMode::Solid
            } else {
                snap.shading_mode
            };

        self.main_pane.render_into_rect(
            ui,
            rect,
            render_state,
            backend,
            snap,
            &nodes_to_render,
            markers_to_draw,
            self.show_markers,
            self.show_laser_lines,
            effective_shading,
            render_grid,
        );

        let painter = ui.painter_at(rect);

        // Interactive 3D picking (Floor 3-Point, Marker Selection, Coord 3-Point)
        if show_selection_tools && pick_mode != SinglePickMode::None {
            self.handle_single_pick_mode(
                &painter,
                &response,
                rect,
                aspect,
                backend,
                snap,
                interaction,
            );
        }

        // Paint 3-point Floor & Coord System plane previews
        if show_selection_tools && !interaction.floor_pick_points.is_empty() {
            paint_three_point_plane_overlay(
                &painter,
                &self.main_pane.camera,
                rect,
                aspect,
                &interaction.floor_pick_points,
                interaction.floor_flip_normal,
                STATUS_RED,
                "F",
            );
        }
        if show_selection_tools && !interaction.coord_pick_points.is_empty() {
            paint_three_point_plane_overlay(
                &painter,
                &self.main_pane.camera,
                rect,
                aspect,
                &interaction.coord_pick_points,
                interaction.coord_flip_up,
                ACCENT_CYAN,
                "C",
            );
        }

        if show_selection_tools {
            paint_selection_stroke(
                &painter,
                snap.selection_tool,
                self.drag_start,
                self.drag_end,
                &self.lasso_points,
                response.hover_pos(),
                ctrl_held,
            );
        }

        paint_tracking_banner(
            &painter,
            rect,
            snap.device.session_state,
            snap.device.tracking_health,
            snap.device.tracking_mode,
            !show_selection_tools,
            !snap.scene.is_empty(),
            time_secs,
        );

        self.ui_floating_toolbar(
            ui,
            rect,
            snap,
            commands,
            show_selection_tools,
            active_cloud_id,
            selected_count,
        );

        rect
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_selection_drag(
        &mut self,
        snap: &AppStateSnapshot,
        backend: &dyn ScannerBackend,
        active_cloud_id: Option<SceneNodeId>,
        rect: Rect,
        aspect: f32,
        pos: egui::Pos2,
        drag_started: bool,
        shift_held: bool,
        ctrl_held: bool,
        commands: &mut Vec<UiCommand>,
    ) {
        match snap.selection_tool {
            SelectionTool::Box => {
                if self.drag_start.is_none() {
                    self.drag_start = Some(pos);
                }
                self.drag_end = Some(pos);
            }
            SelectionTool::Lasso => {
                if self
                    .lasso_points
                    .last()
                    .is_none_or(|p| p.distance(pos) > 3.5)
                {
                    self.lasso_points.push(pos);
                }
            }
            SelectionTool::Brush { radius_px } => {
                if let Some(target) = active_cloud_id
                    && let Some(node) = snap.scene.iter().find(|n| n.id == target)
                    && let Some(buf) = backend.point_cloud_buffer(target)
                {
                    let clear_first =
                        drag_started && !ctrl_held && !self.selection_additive && !shift_held;
                    let hits = hit_test_points(
                        &self.main_pane.camera,
                        rect,
                        aspect,
                        node.transform,
                        &buf.positions,
                        |p| p.distance(pos) <= radius_px,
                    );
                    if !hits.is_empty() || clear_first {
                        commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                            target,
                            indices: hits,
                            additive: !clear_first,
                            deselect: ctrl_held,
                        }));
                    }
                }
            }
            SelectionTool::None => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn commit_selection_stroke(
        &self,
        snap: &AppStateSnapshot,
        backend: &dyn ScannerBackend,
        active_cloud_id: Option<SceneNodeId>,
        rect: Rect,
        aspect: f32,
        shift_held: bool,
        ctrl_held: bool,
        commands: &mut Vec<UiCommand>,
    ) {
        let Some(target) = active_cloud_id else {
            return;
        };
        let Some(node) = snap.scene.iter().find(|n| n.id == target) else {
            return;
        };
        let Some(buf) = backend.point_cloud_buffer(target) else {
            return;
        };
        let additive = self.selection_additive || shift_held;
        match snap.selection_tool {
            SelectionTool::Box => {
                if let (Some(a), Some(b)) = (self.drag_start, self.drag_end) {
                    let sel_rect = Rect::from_two_pos(a, b);
                    let hits = hit_test_points(
                        &self.main_pane.camera,
                        rect,
                        aspect,
                        node.transform,
                        &buf.positions,
                        |p| sel_rect.contains(p),
                    );
                    commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                        target,
                        indices: hits,
                        additive,
                        deselect: ctrl_held,
                    }));
                }
            }
            SelectionTool::Lasso => {
                if self.lasso_points.len() >= 3 {
                    let poly = &self.lasso_points;
                    let hits = hit_test_points(
                        &self.main_pane.camera,
                        rect,
                        aspect,
                        node.transform,
                        &buf.positions,
                        |p| point_in_polygon(p, poly),
                    );
                    commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                        target,
                        indices: hits,
                        additive,
                        deselect: ctrl_held,
                    }));
                }
            }
            SelectionTool::Brush { .. } | SelectionTool::None => {}
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_single_pick_mode(
        &self,
        painter: &egui::Painter,
        response: &egui::Response,
        rect: Rect,
        aspect: f32,
        backend: &dyn ScannerBackend,
        snap: &AppStateSnapshot,
        interaction: &mut ViewportInteraction,
    ) {
        let pick_mode = interaction.single_pick_mode;
        if let Some(target_id) = snap.active_node
            && let Some(node) = snap.scene.iter().find(|n| n.id == target_id)
        {
            let markers = collect_node_markers(backend, snap, target_id);
            let model = node.transform;

            if let Some(hover) = response.hover_pos()
                && let Some((mi, mpos)) = pick_marker(
                    &self.main_pane.camera,
                    rect,
                    aspect,
                    model,
                    &markers,
                    hover,
                    18.0,
                )
            {
                paint_marker_hover_ring(
                    painter,
                    &self.main_pane.camera,
                    rect,
                    aspect,
                    mpos,
                    &format!("Marker #{}", mi + 1),
                    STATUS_YELLOW,
                );
            }

            if response.clicked_by(egui::PointerButton::Primary)
                && let Some(click_pos) = response.interact_pointer_pos()
            {
                match pick_mode {
                    SinglePickMode::SelectMarkers => {
                        if let Some((mi, _)) = pick_marker(
                            &self.main_pane.camera,
                            rect,
                            aspect,
                            model,
                            &markers,
                            click_pos,
                            18.0,
                        ) {
                            interaction.toggle_marker_selected(mi);
                        }
                    }
                    SinglePickMode::FloorThreePoint => {
                        if let Some(pt) = pick_point_or_marker(
                            &self.main_pane.camera,
                            rect,
                            aspect,
                            model,
                            backend,
                            target_id,
                            &markers,
                            click_pos,
                            true,
                        ) {
                            if interaction.floor_pick_points.len() >= 3 {
                                interaction.floor_pick_points.clear();
                            }
                            interaction.floor_pick_points.push(pt);
                        }
                    }
                    SinglePickMode::CoordThreePoint => {
                        if let Some(pt) = pick_point_or_marker(
                            &self.main_pane.camera,
                            rect,
                            aspect,
                            model,
                            backend,
                            target_id,
                            &markers,
                            click_pos,
                            true,
                        ) {
                            if interaction.coord_pick_points.len() >= 3 {
                                interaction.coord_pick_points.clear();
                            }
                            interaction.coord_pick_points.push(pt);
                        }
                    }
                    SinglePickMode::None => {}
                }
            }

            paint_selected_markers(
                painter,
                &self.main_pane.camera,
                rect,
                aspect,
                model,
                &markers,
                &interaction.selected_markers,
            );
        }

        let banner_msg = match pick_mode {
            SinglePickMode::FloorThreePoint => format!(
                "FLOOR PLANE PICK ({}/3) — click 3 floor points or markers (Esc to cancel)",
                interaction.floor_pick_points.len()
            ),
            SinglePickMode::SelectMarkers => format!(
                "MARKER SELECTION ({} selected) — click 3D markers to toggle (Esc to finish)",
                interaction.selected_markers.len()
            ),
            SinglePickMode::CoordThreePoint => format!(
                "BASE PLANE PICK ({}/3) — click 3 points or markers for X-Z plane (Esc to cancel)",
                interaction.coord_pick_points.len()
            ),
            SinglePickMode::None => String::new(),
        };
        if !banner_msg.is_empty() {
            paint_info_banner(painter, rect, &banner_msg, ACCENT_CYAN);
        }
    }
}

/// Roll a camera's `up` vector in 90° clockwise steps around the `(target - eye)` viewing axis.
fn roll_up_vector(eye: [f32; 3], target: [f32; 3], up: [f32; 3], quarters: u8) -> [f32; 3] {
    match quarters % 4 {
        0 => up,
        2 => [-up[0], -up[1], -up[2]],
        q => {
            let fx = target[0] - eye[0];
            let fy = target[1] - eye[1];
            let fz = target[2] - eye[2];
            let fl = (fx * fx + fy * fy + fz * fz).sqrt();
            if fl < 1e-6 {
                return up;
            }
            let (fx, fy, fz) = (fx / fl, fy / fl, fz / fl);
            // right = forward × up
            let rx = fy * up[2] - fz * up[1];
            let ry = fz * up[0] - fx * up[2];
            let rz = fx * up[1] - fy * up[0];
            let rl = (rx * rx + ry * ry + rz * rz).sqrt();
            if rl < 1e-6 {
                return up;
            }
            let (rx, ry, rz) = (rx / rl, ry / rl, rz / rl);
            if q == 1 {
                [-rx, -ry, -rz]
            } else {
                [rx, ry, rz]
            }
        }
    }
}
