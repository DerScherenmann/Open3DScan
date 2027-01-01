//! Single full-bleed 3D Vulkan viewport with Box/Lasso/Brush selection, 3D marker/plane picking,
//! live coordinate transform preview, and floating glass toolbar.

use egui::{Rect, Sense, Vec2};
use scan_api::{
    AppStateSnapshot, DetectedMarker, EditCmd, ScanSessionState, ScannerBackend, SceneNodeId,
    SceneNodeKind, SelectionTool, UiCommand,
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
        shading: super::toolbar::ShadingControls<'_>,
    ) -> Rect {
        let avail = ui.available_size().max(Vec2::new(64.0, 64.0));
        let (rect, response) = ui.allocate_exact_size(avail, Sense::click_and_drag());
        let aspect = rect.width() / rect.height().max(1.0);

        // The quality editor owns the primary gesture, never the active selection tool.
        if let Some(mut editor) = self.seam.take()
            && show_selection_tools && !self.export_preview && self.offline_preview.is_none()
            && interaction.preview_transform.is_none() && !interaction.hole_tool.active
            && interaction.single_pick_mode == SinglePickMode::None
            && shading.mode == scan_api::ShadingMode::ScanQuality
            && let Some(map) = super::toolbar::visible_overlap(snap, |id| backend.mesh_buffer(id))
            && let Some(node) = editor.target(snap, map)
        {
            self.clear_active_stroke();
            self.brush = None;
            editor.input(ui, &response, &mut self.main_pane);
            self.main_pane.render_into_rect(ui, rect, render_state, backend, snap,
                &[(node, scan_compute::camera::identity_mat4())], &[], false, false,
                scan_api::ShadingMode::VertexColor, self.show_grid, Some((node.id, &editor.overlay)));
            editor.cursor(ui, &response, &self.main_pane.camera);
            if editor.controls(ui, rect, shading.prefs, commands) {
                self.seam = Some(editor);
            }
            return rect;
        }

        let active_cloud_id = snap.active_node.filter(|id| {
            snap.scene
                .iter()
                .any(|n| n.id == *id && n.kind == SceneNodeKind::PointCloud)
        });
        let selected_count = self.selected_point_count(snap.project_epoch, active_cloud_id, backend);

        let preview = snap.timeline_preview.is_some();
        let pick_mode = if preview || self.export_preview { SinglePickMode::None } else { interaction.single_pick_mode };
        let hole_mode = !preview && interaction.hole_tool.active;
        let selection_active = show_selection_tools && !preview
            && snap.selection_tool != SelectionTool::None
            && pick_mode == SinglePickMode::None && !hole_mode;
        let shift_held = ui.input(|i| i.modifiers.shift);
        let scanner_pose_active = !show_selection_tools && snap.scanner_pose.is_some_and(|sp| sp.attach_viewport);

        let cube = super::view_cube::Cube::new(ui, &response, rect, 8.);
        let snapped = cube.input(&mut self.main_pane.camera);
        let user_moved_camera = self
            .main_pane
            .handle_camera_input(ui, &response, selection_active || hole_mode) || snapped;
        let brushing = selection_active && matches!(snap.selection_tool, SelectionTool::Brush { .. });
        let previous = self.body_press.take();
        if selection_active && snap.selection_tool == SelectionTool::ConnectedBody
            && !user_moved_camera && !self.export_preview && self.offline_preview.is_none()
            && interaction.preview_transform.is_none() && snap.active_job.is_none()
            && !self.whole_cloud_tool && ui.input(|i| i.focused)
            && let Some(target) = active_cloud_id
            && let Some(node) = snap.scene.iter().find(|n| n.id == target && n.visible && !n.locked)
            && let Some(buf) = backend.point_cloud_buffer(target)
        {
            let binding = (target, snap.project_epoch, buf.revision, rect);
            let primary = egui::PointerButton::Primary;
            let pressed = ui.input(|i| i.pointer.button_pressed(primary));
            if (pressed || previous == Some(binding)) && response.clicked_by(primary)
                && let Some(pos) = response.interact_pointer_pos()
                && let Some(index) = super::picking::pick_surface_index(
                    &self.main_pane.camera, rect, aspect, node.transform, &buf.positions, pos, 5.,
                )
                && let Ok(seed) = u32::try_from(index)
            {
                commands.push(UiCommand::Edit(EditCmd::SelectBody {
                    target, epoch: snap.project_epoch, revision: buf.revision, seed,
                    gap_mm: self.body_gap_mm, additive: self.selection_additive, deselect: shift_held,
                }));
            } else if response.is_pointer_button_down_on() && (pressed || previous == Some(binding)) {
                self.body_press = Some(binding);
            }
        }
        if !brushing || user_moved_camera {
            self.brush = None;
        }
        if user_moved_camera {
            self.clear_active_stroke();
        } else if brushing {
            self.update_brush(&response, snap, backend, active_cloud_id, shift_held, commands);
        } else if response.dragged_by(egui::PointerButton::Primary)
            && selection_active
            && let Some(pos) = response.interact_pointer_pos()
        {
            self.handle_selection_drag(snap, pos);
        }

        if response.drag_stopped_by(egui::PointerButton::Primary) && selection_active && !brushing {
            self.commit_selection_stroke(
                snap,
                backend,
                active_cloud_id,
                rect,
                aspect,
                shift_held,
                commands,
            );
            self.clear_active_stroke();
        }

        if user_moved_camera && scanner_pose_active {
            self.follow_scan = false;
        }

        // Follow scanner pose during Armed/Scanning; detach on Pause/Stop or user orbit.
        let user_dragging = response.dragged();
        if !show_selection_tools && self.follow_scan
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
        let draw_markers = self.show_markers && !self.export_preview && !preview;
        let mut nodes_to_render = Vec::new();
        let mut scene_markers: Vec<DetectedMarker> = Vec::new();
        for node in &snap.scene {
            if !self.offline_preview.map_or(node.visible, |source| node.id == source) {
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
            if show_selection_tools && draw_markers && !is_live_scan && node.kind == SceneNodeKind::PointCloud {
                let raw_markers = collect_node_markers(backend, snap, node.id);
                scene_markers.extend(transform_markers(&raw_markers, model));
            }
        }

        // Scan must render the same ordered set that the list and deletion command use.
        let scan_node = nodes_to_render.iter().find(|(node, _)| Some(node.id) == active_cloud_id);
        let markers_to_draw: &[DetectedMarker] = if show_selection_tools {
            &scene_markers
        } else if is_live_scan {
            &snap.markers
        } else if draw_markers && let Some((_, model)) = scan_node {
            scene_markers = transform_markers(&snap.markers, *model);
            &scene_markers
        } else {
            &[]
        };
        #[cfg(feature = "experimental-t14")]
        let voxel_display = {
            use crate::interaction::VoxelDisplay;
            let display = if !show_selection_tools && interaction.voxel_display == VoxelDisplay::Live
                && matches!(snap.device.live_resolution, scan_api::ResolutionMode::Adaptive { .. })
            {
                VoxelDisplay::Live
            } else if show_selection_tools && !is_live_scan && !scanner_pose_active
                && interaction.voxel_display != VoxelDisplay::Live
            {
                interaction.voxel_display
            } else {
                VoxelDisplay::Off
            };
            let pane = &mut self.main_pane;
            let previous_near = pane.camera.near;
            if std::mem::take(&mut interaction.focus_voxels)
                && super::voxels::focus(&mut pane.camera, display, snap, &nodes_to_render)
            {
                pane.voxel_saved_near.get_or_insert(previous_near);
                self.follow_scan = false;
            }
            if display == VoxelDisplay::Off {
                if let Some(near) = pane.voxel_saved_near.take() {
                    pane.camera.near = near;
                    pane.camera.distance = pane.camera.distance.max(15.0);
                }
            } else if pane.voxel_saved_near.is_some() {
                pane.camera.near = (pane.camera.distance * 0.08).clamp(0.004, 1.0);
            }
            display
        };
        let render_grid = (self.show_grid || interaction.force_grid) && show_selection_tools;

        self.main_pane.render_into_rect(
            ui,
            rect,
            render_state,
            backend,
            snap,
            &nodes_to_render,
            markers_to_draw,
            draw_markers,
            !show_selection_tools && self.show_laser_lines,
            shading.mode,
            render_grid,
            None,
        );

        let painter = ui.painter_at(rect);
        if !show_selection_tools {
            let selection = &mut interaction.scan_markers;
            selection.sync(snap, preview);
            if draw_markers && selection.selectable() && scan_node.is_some() {
                // The render list already includes the node's transform.
                let world = [[1.,0.,0.,0.], [0.,1.,0.,0.], [0.,0.,1.,0.], [0.,0.,0.,1.]];
                let camera = &self.main_pane.camera;
                let hit = response.hover_pos().and_then(|pos|
                    pick_marker(camera, rect, aspect, world, markers_to_draw, pos, 18.));
                if ui.input(|i| i.pointer.primary_pressed()) {
                    selection.pressed = hit.map(|(index, _)| index);
                }
                if let Some((index, pos)) = hit {
                    paint_marker_hover_ring(&painter, camera, rect, aspect, pos,
                        &format!("Marker #{}", index + 1), STATUS_YELLOW);
                    if response.clicked_by(egui::PointerButton::Primary) && selection.pressed == Some(index) {
                        selection.toggle(index);
                        selection.reveal = Some(index);
                        ui.ctx().request_repaint();
                    }
                }
                paint_selected_markers(&painter, camera, rect, aspect, world, markers_to_draw, &selection.indices);
            }
            if !draw_markers || scan_node.is_none() || !ui.input(|i| i.pointer.primary_down()) {
                selection.pressed = None;
            }
        }
        if show_selection_tools && !preview && !hole_mode && !is_live_scan && snap.fusion_preview.is_none()
            && interaction.feature_overlay.is_none() && interaction.precision_overlay.is_none() {
            super::measurements::draw(&painter,rect,&self.main_pane.camera,backend,snap,interaction,&nodes_to_render);
        }
        if !hole_mode && !is_live_scan
            && let Some((recipe,original,focus)) = interaction.feature_overlay
            && snap.active_node == Some(recipe.source)
            && let Some(map) = snap.feature_maps.iter().find(|m| m.source == recipe.source && m.hash == recipe.hash)
            && let Some((_,model)) = nodes_to_render.iter().find(|(n,_)| n.id == recipe.source)
            && let Some(cloud) = backend.point_cloud_buffer(recipe.source)
            && cloud.positions.len() == map.labels.len()
        {
            use super::picking::{project_to_screen, transform_point};
            for (&p,&label) in cloud.positions.iter().zip(map.labels.iter()).step_by(map.labels.len().div_ceil(15000).max(1)) {
                let idx = (label as usize).wrapping_sub(1);
                let proposal = recipe.proposal(map,idx,p);
                let pos = if original { p } else { proposal.map_or(p,|q| q.0) };
                let color = if focus == Some(idx) { egui::Color32::YELLOW }
                    else if proposal.is_none() { egui::Color32::from_gray(115) }
                    else { match map.regions[idx].shape {
                        scan_api::FeatureShape::Plane {..} => egui::Color32::from_rgb(70,150,255),
                        scan_api::FeatureShape::Cylinder {..} => egui::Color32::from_rgb(28,232,193),
                    }};
                if let Some(screen) = project_to_screen(&self.main_pane.camera,rect,aspect,transform_point(*model,pos)) {
                    painter.circle_filled(screen,if focus == Some(idx) {3.} else {1.7},color);
                }
            }
        }
        if !hole_mode && !is_live_scan
            && let Some((recipe, original)) = interaction.precision_overlay
            && let Some(preview) = snap.precision_preview.as_ref().filter(|p| p.recipe == recipe)
            && let Some(report) = snap.cylinder_measurements.get(recipe.report)
            && snap.active_node == Some(report.node)
            && let Some((_, model)) = nodes_to_render.iter().find(|(n, _)| n.id == report.node)
            && backend.point_cloud_buffer(report.node).is_some_and(|c| c.revision == preview.revision)
        {
            use super::picking::{project_to_screen, transform_point};
            for &(before, after, error) in preview.samples.iter() {
                let world = transform_point(*model, if original { before } else { after });
                if let Some(pos) = project_to_screen(&self.main_pane.camera, rect, aspect, world) {
                    let color = match error {
                        None => egui::Color32::GRAY,
                        Some(e) if e.abs() <= recipe.limit_mm * 0.1 => egui::Color32::LIGHT_GREEN,
                        Some(e) if e < 0. => egui::Color32::LIGHT_BLUE,
                        _ => egui::Color32::LIGHT_RED,
                    };
                    painter.circle_filled(pos, 2.2, color);
                }
            }
        }
        if hole_mode
            && let Some(node) = crate::hole_tool::HoleTool::target(snap)
            && let Some(mesh) = backend.mesh_buffer(node.id)
        {
            interaction.hole_tool.viewport(&painter, &response, &self.main_pane.camera, node, mesh);
        }
        #[cfg(feature = "experimental-t14")]
        super::voxels::draw(&painter, &self.main_pane.camera, rect, voxel_display, snap, &nodes_to_render);

        // Interactive 3D picking (Floor 3-Point, Marker Selection, Coord 3-Point, Cylinder seed)
        if show_selection_tools && pick_mode != SinglePickMode::None && !hole_mode {
            self.handle_single_pick_mode(
                &painter,
                &response,
                rect,
                aspect,
                backend,
                snap,
                interaction,
                commands,
            );
        }

        // Paint 3-point Floor & Coord System plane previews
        let pick_node = snap.active_node.and_then(|id| snap.scene.iter().find(|n| n.id == id));
        if show_selection_tools && !interaction.floor_pick_points.is_empty() && let Some(node) = pick_node {
            paint_three_point_plane_overlay(
                &painter,
                &self.main_pane.camera,
                rect,
                aspect,
                &interaction.floor_pick_points,
                node.transform,
                true,
                interaction.floor_flip_normal,
                STATUS_RED,
            );
        }
        if show_selection_tools && !interaction.coord_pick_points.is_empty() && let Some(node) = pick_node {
            paint_three_point_plane_overlay(
                &painter,
                &self.main_pane.camera,
                rect,
                aspect,
                &interaction.coord_pick_points,
                node.transform,
                false,
                interaction.coord_flip_up,
                ACCENT_CYAN,
            );
        }

        if show_selection_tools {
            if let Some(stroke) = &self.brush {
                stroke.paint(&painter);
            }
            paint_selection_stroke(
                &painter,
                snap.selection_tool,
                self.drag_start,
                self.drag_end,
                &self.lasso_points,
                response.hover_pos(),
                self.brush.as_ref().map_or(shift_held, |s| s.deselect),
            );
        }

        if !show_selection_tools {
            paint_tracking_banner(
                &painter,
                rect,
                snap.device.session_state,
                snap.device.tracking_health,
                snap.device.tracking_issue,
                snap.device.tracking_mode,
                !show_selection_tools,
                !snap.scene.is_empty(),
                time_secs,
            );
        }

        cube.paint(ui, &self.main_pane.camera);
        self.ui_floating_toolbar(
            ui,
            rect,
            snap,
            commands,
            show_selection_tools,
            active_cloud_id,
            selected_count,
            shading,
        );

        rect
    }

    fn handle_selection_drag(&mut self, snap: &AppStateSnapshot, pos: egui::Pos2) {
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
            SelectionTool::ConnectedBody | SelectionTool::Brush { .. } | SelectionTool::None => {}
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
        deselect: bool,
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
        let additive = self.selection_additive;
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
                        deselect,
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
                        deselect,
                    }));
                }
            }
            SelectionTool::ConnectedBody | SelectionTool::Brush { .. } | SelectionTool::None => {}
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
        commands: &mut Vec<UiCommand>,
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
                    SinglePickMode::PrecisionWall => {
                        if let Some(pt) = pick_point_or_marker(&self.main_pane.camera, rect, aspect,
                            model, backend, target_id, &[], click_pos, false) {
                            commands.push(UiCommand::Metrology(scan_api::MetrologyCmd::PickPrecision {
                                target: target_id, seed_mm: pt.pos_mm, project_epoch: snap.project_epoch,
                            }));
                            interaction.single_pick_mode = SinglePickMode::None;
                        }
                    }
                    SinglePickMode::MetrologyCyl => {
                        if !node.visible || snap.active_job.is_some() { return; }
                        if let Some(pt) = pick_point_or_marker(
                            &self.main_pane.camera,
                            rect,
                            aspect,
                            model,
                            backend,
                            target_id,
                            &markers,
                            click_pos,
                            false,
                        ) {
                            let Some(rev)=backend.point_cloud_buffer(target_id).map(|c|c.revision)
                                .or_else(||backend.mesh_buffer(target_id).map(|m|m.revision)) else {return};
                            let pick=&mut interaction.surface;
                            pick.add(snap.project_epoch,target_id,rev,pt.pos_mm);
                            if !pick.multi && let Some(cmd)=pick.command(snap,interaction.metrology_pick_params){
                                commands.push(UiCommand::Metrology(cmd));
                                pick.seeds.clear();
                                interaction.single_pick_mode = SinglePickMode::None;
                            }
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
            SinglePickMode::PrecisionWall => "Präzision · Zylinderwand anklicken (Esc zum Abbrechen)".into(),
            SinglePickMode::FloorThreePoint => format!(
                "FLOOR PLANE PICK ({}/3) — click 3 floor points or markers",
                interaction.floor_pick_points.len()
            ),
            SinglePickMode::SelectMarkers => format!(
                "MARKER SELECTION ({} selected) — click 3D markers to toggle",
                interaction.selected_markers.len()
            ),
            SinglePickMode::CoordThreePoint => format!(
                "BASE PLANE PICK ({}/3) — click 3 points or markers for X-Y plane",
                interaction.coord_pick_points.len()
            ),
            SinglePickMode::MetrologyCyl => {
                match (self.german,interaction.surface.plane) {
                    (true,true)=>"Ebene · Fläche anklicken", (true,false)=>"Zylinder · Wand anklicken",
                    (false,true)=>"Plane · click a surface", (false,false)=>"Cylinder · click a wall",
                }.to_string()
            }
            SinglePickMode::None => String::new(),
        };
        if !banner_msg.is_empty() {
            let banner_msg = crate::controls::hint(
                painter.ctx(), &banner_msg, &[crate::controls::Action::Cancel],
            );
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
