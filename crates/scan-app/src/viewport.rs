//! Full-bleed Vulkan 3D viewport with:
//! - Real 3D Box / Lasso / Brush point selection (selected 3D points highlighted in RED on GPU)
//! - Temporary 2D strokes cleared immediately on release or camera move (never float unanchored)
//! - Bottom floating glass tool bar (Selection tools + Invert/Clear/Delete + Shading + Camera)
//! - Distance-colored 3D markers and Tracking/Armed HUD banner

use egui::{Color32, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, TextureId, Vec2};
use scan_api::{
    AppStateSnapshot, EditCmd, ScanSessionState, ScannerBackend, SceneCmd, SceneNodeId,
    SceneNodeKind, SelectionTool, ShadingMode, TrackingHealth, UiCommand,
};
use scan_compute::{LaserLineRenderItem, MarkerRenderItem, OrbitCamera, RenderItem, ViewportRenderer};

use crate::icons::Icon;
use crate::theme::{
    ACCENT_CYAN, STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_MUTED, distance_color,
};
use crate::ui_kit::{format_count, glass_frame, icon_toggle_button};

pub struct ViewportWidget {
    renderer: Option<ViewportRenderer>,
    texture_id: Option<TextureId>,
    pub camera: OrbitCamera,
    pub show_grid: bool,
    pub show_markers: bool,
    pub show_laser_lines: bool,
    pub follow_scan: bool,
    brush_radius_px: f32,
    auto_fitted_node: Option<SceneNodeId>,
    drag_start: Option<Pos2>,
    drag_end: Option<Pos2>,
    lasso_points: Vec<Pos2>,
}

impl ViewportWidget {
    pub fn new(render_state: Option<&egui_wgpu::RenderState>) -> Self {
        let (renderer, texture_id) = if let Some(rs) = render_state {
            let r = ViewportRenderer::new(&rs.device, 800, 600);
            let tid = rs.renderer.write().register_native_texture(
                &rs.device,
                r.color_view(),
                wgpu::FilterMode::Linear,
            );
            (Some(r), Some(tid))
        } else {
            (None, None)
        };

        Self {
            renderer,
            texture_id,
            camera: OrbitCamera::default(),
            show_grid: true,
            show_markers: true,
            show_laser_lines: true,
            follow_scan: true,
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
            self.camera.fit_bounds(node.bounds_mm);
        }
    }

    pub fn reset_camera(&mut self, snap: &AppStateSnapshot) {
        if snap.scanner_pose.is_some_and(|sp| sp.attach_viewport) {
            self.follow_scan = false;
        }
        self.camera.reset();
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

        // CAD camera & selection input:
        // - Middle mouse (Mouse 3) drag = Orbit (Shift + Middle mouse or Right mouse = Pan)
        // - Scroll = Zoom
        // - Primary drag = active selection tool (Box / Lasso / Brush) when tools are shown
        let selection_active = show_selection_tools && snap.selection_tool != SelectionTool::None;
        let shift_held = ui.input(|i| i.modifiers.shift);
        let scanner_pose_active = snap.scanner_pose.is_some_and(|sp| sp.attach_viewport);
        let mut user_moved_camera = false;

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.camera.zoom(scroll);
                self.clear_active_stroke();
                user_moved_camera = true;
            }
        }

        if response.dragged_by(egui::PointerButton::Middle) {
            let d = response.drag_delta();
            if d.length_sq() > 0.0 {
                if shift_held {
                    self.camera.pan(d.x, d.y);
                } else {
                    self.camera.orbit(d.x, d.y);
                }
                self.clear_active_stroke();
                user_moved_camera = true;
            }
        } else if response.dragged_by(egui::PointerButton::Secondary) {
            let d = response.drag_delta();
            if d.length_sq() > 0.0 {
                self.camera.pan(d.x, d.y);
                self.clear_active_stroke();
                user_moved_camera = true;
            }
        } else if response.dragged_by(egui::PointerButton::Primary)
            && selection_active
            && let Some(pos) = response.interact_pointer_pos()
        {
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
                            let hits = hit_test_points(
                                &self.camera,
                                rect,
                                aspect,
                                node.transform,
                                &buf.positions,
                                |p| p.distance(pos) <= radius_px,
                            );
                            if !hits.is_empty() {
                                commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                                    target,
                                    indices: hits,
                                    additive: true,
                                }));
                            }
                        }
                    }
                    SelectionTool::None => {}
                }
        }

        // Commit Box / Lasso selection into real 3D point indices on mouse release and clear 2D stroke
        if response.drag_stopped_by(egui::PointerButton::Primary) && selection_active {
            if let Some(target) = active_cloud_id
                && let Some(node) = snap.scene.iter().find(|n| n.id == target)
                && let Some(buf) = backend.point_cloud_buffer(target)
            {
                match snap.selection_tool {
                    SelectionTool::Box => {
                        if let (Some(a), Some(b)) = (self.drag_start, self.drag_end) {
                            let sel_rect = Rect::from_two_pos(a, b);
                            let hits = hit_test_points(
                                &self.camera,
                                rect,
                                aspect,
                                node.transform,
                                &buf.positions,
                                |p| sel_rect.contains(p),
                            );
                            commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                                target,
                                indices: hits,
                                additive: shift_held,
                            }));
                        }
                    }
                    SelectionTool::Lasso => {
                        if self.lasso_points.len() >= 3 {
                            let poly = &self.lasso_points;
                            let hits = hit_test_points(
                                &self.camera,
                                rect,
                                aspect,
                                node.transform,
                                &buf.positions,
                                |p| point_in_polygon(p, poly),
                            );
                            commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                                target,
                                indices: hits,
                                additive: shift_held,
                            }));
                        }
                    }
                    SelectionTool::Brush { .. } | SelectionTool::None => {}
                }
            }
            self.clear_active_stroke();
        }

        if user_moved_camera && scanner_pose_active {
            self.follow_scan = false;
        }

        // Follow scanner laser origin while Armed or Scanning; detach cleanly on Pause/Stop.
        // Only fall back to centroid-following in mock mode (when scanner_pose is None).
        let user_dragging = response.dragged_by(egui::PointerButton::Primary)
            || response.dragged_by(egui::PointerButton::Middle)
            || response.dragged_by(egui::PointerButton::Secondary);
        if self.follow_scan
            && let Some(sp) = snap.scanner_pose
            && sp.attach_viewport
        {
            self.camera
                .set_look_at(sp.eye_mm, sp.target_mm, sp.up_mm, 0.25);
        } else if self.follow_scan
            && snap.scanner_pose.is_none()
            && !user_dragging
            && snap.device.session_state == ScanSessionState::Scanning
            && let Some(active_id) = snap.active_node
            && let Some(node) = snap.scene.iter().find(|n| n.id == active_id)
            && node.vertex_count > 0
            && self.auto_fitted_node != Some(active_id)
        {
            self.camera.fit_bounds(node.bounds_mm);
            self.auto_fitted_node = Some(active_id);
        }

        // Render 3D scene to offscreen Vulkan texture
        if let (Some(rs), Some(renderer), Some(tid)) =
            (render_state, self.renderer.as_mut(), self.texture_id)
        {
            let ppp = ui.ctx().pixels_per_point();
            let px_w = (rect.width() * ppp).round().max(1.0) as u32;
            let px_h = (rect.height() * ppp).round().max(1.0) as u32;
            if renderer.resize(&rs.device, px_w, px_h) {
                rs.renderer.write().update_egui_texture_from_wgpu_texture(
                    &rs.device,
                    renderer.color_view(),
                    wgpu::FilterMode::Linear,
                    tid,
                );
            }

            let valid_ids: Vec<SceneNodeId> = snap.scene.iter().map(|n| n.id).collect();
            renderer.retain_nodes(&valid_ids);

            let mut items = Vec::new();
            for node in &snap.scene {
                if !node.visible {
                    continue;
                }
                match node.kind {
                    SceneNodeKind::Mesh | SceneNodeKind::CadReference => {
                        if let Some(mb) = backend.mesh_buffer(node.id) {
                            renderer.sync_mesh(&rs.device, node.id, mb);
                            items.push(RenderItem {
                                id: node.id,
                                transform: node.transform,
                                is_mesh: true,
                            });
                        }
                    }
                    SceneNodeKind::PointCloud
                    | SceneNodeKind::FittedPrimitive
                    | SceneNodeKind::CrossSection => {
                        if let Some(pc) = backend.point_cloud_buffer(node.id) {
                            renderer.sync_point_cloud(&rs.device, &rs.queue, node.id, pc);
                            items.push(RenderItem {
                                id: node.id,
                                transform: node.transform,
                                is_mesh: false,
                            });
                        }
                    }
                }
            }

            // Upload 3D markers for hardware depth-tested rendering so markers on the far side
            // of an object are properly occluded by the point cloud / mesh.
            let marker_items: Vec<MarkerRenderItem> = if self.show_markers {
                let is_scanning = snap.device.session_state == ScanSessionState::Scanning;
                snap.markers
                    .iter()
                    .map(|m| {
                        let inner_r = (m.diameter_mm * 0.5).clamp(1.0, 5.0);
                        let outer_r = inner_r * (5.0 / 3.0);
                        let inner_col = if is_scanning && m.visible {
                            let col = distance_color(m.distance_mm);
                            [
                                col.r().saturating_add(45) as f32 / 255.0,
                                col.g().saturating_add(45) as f32 / 255.0,
                                col.b().saturating_add(45) as f32 / 255.0,
                                1.0,
                            ]
                        } else {
                            [235.0 / 255.0, 240.0 / 255.0, 248.0 / 255.0, 1.0]
                        };
                        MarkerRenderItem {
                            position_mm: m.position_mm,
                            outer_radius_mm: outer_r,
                            normal: m.normal,
                            inner_radius_ratio: inner_r / outer_r,
                            inner_color: inner_col,
                            curvature: [m.curvature[0], m.curvature[1], m.curvature[2], 0.0],
                        }
                    })
                    .collect()
            } else {
                Vec::new()
            };
            renderer.sync_markers(&rs.device, &rs.queue, &marker_items);

            let laser_items: Vec<LaserLineRenderItem> = if self.show_laser_lines {
                snap.laser_lines
                    .iter()
                    .map(|seg| LaserLineRenderItem {
                        start_mm: seg.start_mm,
                        width_px: (if seg.color[3] > 0.5 { 4.2 } else { 3.0 }) * ppp,
                        end_mm: seg.end_mm,
                        _pad: 0.0,
                        color: seg.color,
                    })
                    .collect()
            } else {
                Vec::new()
            };
            renderer.sync_laser_lines(&rs.device, &rs.queue, &laser_items);

            // Show coordinate grid/axes only inside Point Cloud / Mesh editing (never during live scan)
            let render_grid = self.show_grid && show_selection_tools;
            let effective_shading =
                if show_selection_tools && snap.shading_mode == ShadingMode::ScanQuality {
                    ShadingMode::Solid
                } else {
                    snap.shading_mode
                };
            renderer.render(
                &rs.device,
                &rs.queue,
                &self.camera,
                &items,
                effective_shading,
                render_grid,
            );

            ui.painter().image(
                tid,
                rect,
                Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                Color32::WHITE,
            );
        } else {
            ui.painter()
                .rect_filled(rect, 0.0, Color32::from_rgb(11, 14, 20));
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Vulkan 3D Viewport",
                egui::FontId::proportional(16.0),
                Color32::GRAY,
            );
        }

        let painter = ui.painter_at(rect);

        // Paint ONLY active in-progress stroke (only when selection tools are shown)
        if show_selection_tools {
            match snap.selection_tool {
                SelectionTool::Box => {
                    if let (Some(a), Some(b)) = (self.drag_start, self.drag_end) {
                        let sel = Rect::from_two_pos(a, b);
                        painter.rect_filled(
                            sel,
                            2.0,
                            Color32::from_rgba_unmultiplied(239, 68, 68, 36),
                        );
                        painter.rect_stroke(
                            sel,
                            2.0,
                            Stroke::new(1.5, STATUS_RED),
                            StrokeKind::Middle,
                        );
                    }
                }
                SelectionTool::Lasso => {
                    if self.lasso_points.len() >= 2 {
                        let mut closed = self.lasso_points.clone();
                        closed.push(self.lasso_points[0]);
                        painter.add(egui::Shape::line(closed, Stroke::new(1.8, STATUS_RED)));
                    }
                }
                SelectionTool::Brush { radius_px } => {
                    if let Some(hover) = response.hover_pos() {
                        painter.circle_filled(
                            hover,
                            radius_px,
                            Color32::from_rgba_unmultiplied(239, 68, 68, 24),
                        );
                        painter.circle_stroke(hover, radius_px, Stroke::new(1.5, STATUS_RED));
                    }
                }
                SelectionTool::None => {}
            }
        }

        // Prominent Tracking Health / Armed / Ready Banner overlay at top-center of viewport
        paint_tracking_banner(
            &painter,
            rect,
            snap.device.session_state,
            snap.device.tracking_health,
            !show_selection_tools,
            time_secs,
        );

        // Floating glass bottom-center viewport toolbar (Selection tools hidden in Scan view)
        let toolbar_anchor = Pos2::new(rect.center().x, rect.bottom() - 14.0);
        egui::Area::new(egui::Id::unique("floating_viewport_controls"))
            .order(egui::Order::Middle)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .fixed_pos(toolbar_anchor)
            .show(ui.ctx(), |ui| {
                glass_frame()
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        // Row 1 (non-Scan views only): Selection Tools (Box / Lasso / Brush / Invert / Clear / Delete)
                        if show_selection_tools {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                let cur = snap.selection_tool;
                                if icon_toggle_button(
                                    ui,
                                    Icon::BoxSelect,
                                    "Box",
                                    cur == SelectionTool::Box,
                                    STATUS_RED,
                                )
                                .on_hover_text("Box selection (hold Shift to add)")
                                .clicked()
                                {
                                    let next = if cur == SelectionTool::Box {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Box
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                if icon_toggle_button(
                                    ui,
                                    Icon::LassoSelect,
                                    "Lasso",
                                    cur == SelectionTool::Lasso,
                                    STATUS_RED,
                                )
                                .on_hover_text("Freehand lasso selection (hold Shift to add)")
                                .clicked()
                                {
                                    let next = if cur == SelectionTool::Lasso {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Lasso
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                let is_brush = matches!(cur, SelectionTool::Brush { .. });
                                if icon_toggle_button(
                                    ui,
                                    Icon::BrushSelect,
                                    "Brush",
                                    is_brush,
                                    STATUS_RED,
                                )
                                .on_hover_text("Paint selection brush")
                                .clicked()
                                {
                                    let next = if is_brush {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Brush {
                                            radius_px: self.brush_radius_px,
                                        }
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                if is_brush
                                    && ui
                                        .add(
                                            egui::DragValue::new(&mut self.brush_radius_px)
                                                .range(6.0..=90.0)
                                                .speed(0.5)
                                                .suffix(" px"),
                                        )
                                        .changed()
                                {
                                    commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                                        SelectionTool::Brush {
                                            radius_px: self.brush_radius_px,
                                        },
                                    )));
                                }

                                ui.separator();
                                if ui
                                    .add_enabled(
                                        active_cloud_id.is_some(),
                                        egui::Button::new(RichText::new("Invert").size(11.5)),
                                    )
                                    .clicked()
                                    && let Some(target) = active_cloud_id
                                {
                                    commands.push(UiCommand::Edit(EditCmd::InvertSelection {
                                        target,
                                    }));
                                }
                                if ui
                                    .add_enabled(
                                        selected_count > 0,
                                        egui::Button::new(RichText::new("Clear").size(11.5)),
                                    )
                                    .clicked()
                                    && let Some(target) = active_cloud_id
                                {
                                    commands.push(UiCommand::Edit(EditCmd::ClearSelection {
                                        target,
                                    }));
                                }
                                if ui
                                    .add_enabled(
                                        selected_count > 0,
                                        egui::Button::new(
                                            RichText::new(format!(
                                                "Delete ({})",
                                                format_count(selected_count)
                                            ))
                                            .size(11.5)
                                            .strong()
                                            .color(if selected_count > 0 {
                                                STATUS_RED
                                            } else {
                                                TEXT_MUTED
                                            }),
                                        ),
                                    )
                                    .clicked()
                                {
                                    commands.push(UiCommand::Edit(EditCmd::DeleteSelectedPoints));
                                }
                            });
                            ui.add_space(4.0);
                        }

                        // Row 2: Shading & View Controls
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let effective_shading = if show_selection_tools
                                && snap.shading_mode == ShadingMode::ScanQuality
                            {
                                ShadingMode::Solid
                            } else {
                                snap.shading_mode
                            };
                            let modes: &[(ShadingMode, &str)] = if show_selection_tools {
                                &[
                                    (ShadingMode::Solid, "Solid"),
                                    (ShadingMode::Wireframe, "Wire"),
                                    (ShadingMode::VertexColor, "Color"),
                                    (ShadingMode::Textured, "UV"),
                                    (ShadingMode::Matcap, "Matcap"),
                                ]
                            } else {
                                &[
                                    (ShadingMode::ScanQuality, "Quality"),
                                    (ShadingMode::Solid, "Solid"),
                                    (ShadingMode::Wireframe, "Wire"),
                                    (ShadingMode::VertexColor, "Color"),
                                    (ShadingMode::Textured, "UV"),
                                    (ShadingMode::Matcap, "Matcap"),
                                ]
                            };
                            for &(mode, label) in modes {
                                if ui
                                    .selectable_label(
                                        effective_shading == mode,
                                        RichText::new(label).size(11.5),
                                    )
                                    .clicked()
                                {
                                    commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(mode)));
                                }
                            }
                            ui.separator();
                            if icon_toggle_button(ui, Icon::Grid, "", self.show_grid, ACCENT_CYAN)
                                .on_hover_text("Toggle Grid (G)")
                                .clicked()
                            {
                                self.show_grid = !self.show_grid;
                            }
                            if icon_toggle_button(
                                ui,
                                Icon::Markers,
                                "",
                                self.show_markers,
                                ACCENT_CYAN,
                            )
                            .on_hover_text("Toggle 3D Markers")
                            .clicked()
                            {
                                self.show_markers = !self.show_markers;
                            }
                            if icon_toggle_button(
                                ui,
                                Icon::LaserLines,
                                "",
                                self.show_laser_lines,
                                ACCENT_CYAN,
                            )
                            .on_hover_text("Toggle Live Laser Lines")
                            .clicked()
                            {
                                self.show_laser_lines = !self.show_laser_lines;
                            }
                            let follow_label = if self.follow_scan {
                                "Scanner Cam"
                            } else {
                                "Free Cam"
                            };
                            let follow_tip = if self.follow_scan {
                                "Attached to scanner camera — click or press C to detach (or orbit/pan/zoom)"
                            } else {
                                "Detached free camera — click or press C to attach to scanner camera"
                            };
                            if icon_toggle_button(
                                ui,
                                Icon::Follow,
                                follow_label,
                                self.follow_scan,
                                ACCENT_CYAN,
                            )
                            .on_hover_text(follow_tip)
                            .clicked()
                            {
                                self.follow_scan = !self.follow_scan;
                            }
                            ui.separator();
                            if icon_toggle_button(ui, Icon::Focus, "Fit", false, ACCENT_CYAN)
                                .on_hover_text("Frame Active Node (F)")
                                .clicked()
                                && let Some(id) = snap.active_node
                            {
                                self.fit_node(snap, id);
                            }
                            if ui
                                .small_button(RichText::new("Reset").size(11.0))
                                .on_hover_text("Reset Camera (R)")
                                .clicked()
                            {
                                self.reset_camera(snap);
                            }
                            if let Some(r) = &mut self.renderer {
                                ui.add(
                                    egui::DragValue::new(&mut r.point_size_px)
                                        .range(1.5..=8.0)
                                        .speed(0.1)
                                        .prefix("Pt "),
                                );
                            }
                        });
                    });
            });

        rect
    }

    fn clear_active_stroke(&mut self) {
        self.drag_start = None;
        self.drag_end = None;
        self.lasso_points.clear();
    }
}

fn transform_point(m: [[f32; 4]; 4], p: [f32; 3]) -> [f32; 3] {
    [
        m[0][0] * p[0] + m[1][0] * p[1] + m[2][0] * p[2] + m[3][0],
        m[0][1] * p[0] + m[1][1] * p[1] + m[2][1] * p[2] + m[3][1],
        m[0][2] * p[0] + m[1][2] * p[1] + m[2][2] * p[2] + m[3][2],
    ]
}

fn hit_test_points(
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    positions: &[[f32; 3]],
    predicate: impl Fn(Pos2) -> bool,
) -> Vec<u32> {
    let mut hits = Vec::new();
    for (idx, &p) in positions.iter().enumerate() {
        let wp = transform_point(model, p);
        if let Some(uv) = camera.project_point_uv(wp, aspect) {
            let screen = Pos2::new(
                rect.left() + uv[0] * rect.width(),
                rect.top() + uv[1] * rect.height(),
            );
            if predicate(screen) {
                hits.push(idx as u32);
            }
        }
    }
    hits
}

/// Ray-casting 2D point-in-polygon test for freehand Lasso selection.
fn point_in_polygon(p: Pos2, poly: &[Pos2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        let crosses = ((pi.y > p.y) != (pj.y > p.y))
            && (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y + 1e-6) + pi.x);
        if crosses {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn paint_tracking_banner(
    painter: &egui::Painter,
    viewport_rect: Rect,
    session_state: ScanSessionState,
    health: TrackingHealth,
    is_scan_stage: bool,
    time_secs: f64,
) {
    let (bg, border, text) = if session_state == ScanSessionState::Paused {
        (
            Color32::from_rgba_unmultiplied(18, 46, 70, 232),
            ACCENT_CYAN,
            "SCANNER ARMED — press physical Start button on scanner to scan / resume",
        )
    } else if session_state == ScanSessionState::Ready && is_scan_stage {
        (
            Color32::from_rgba_unmultiplied(44, 38, 18, 228),
            STATUS_YELLOW,
            "ARM SCANNER — click \"Arm Scanner\" or press physical Start button on scanner",
        )
    } else if session_state == ScanSessionState::Disconnected && is_scan_stage {
        (
            Color32::from_rgba_unmultiplied(46, 22, 26, 220),
            STATUS_RED,
            "SCANNER OFFLINE — connect scanner over USB, then click \"Arm Scanner\"",
        )
    } else {
        match health {
            TrackingHealth::Idle => return,
            TrackingHealth::Locked => (
                Color32::from_rgba_unmultiplied(16, 62, 36, 220),
                STATUS_GREEN,
                "TRACKING LOCKED",
            ),
            TrackingHealth::Degraded => (
                Color32::from_rgba_unmultiplied(78, 56, 12, 230),
                STATUS_YELLOW,
                "TRACKING DEGRADED — slow down or improve marker visibility",
            ),
            TrackingHealth::Lost => {
                let flash = ((time_secs * 5.0).sin() > 0.0) as u8;
                let alpha = if flash == 1 { 242 } else { 155 };
                (
                    Color32::from_rgba_unmultiplied(175, 22, 28, alpha),
                    STATUS_RED,
                    "TRACKING LOST — aim back at scanned area or markers to relocalize",
                )
            }
        }
    };

    let banner_w = (viewport_rect.width() - 32.0).clamp(240.0, 560.0);
    let banner_rect = Rect::from_center_size(
        Pos2::new(viewport_rect.center().x, viewport_rect.top() + 26.0),
        Vec2::new(banner_w, 30.0),
    );
    painter.rect_filled(banner_rect, 8.0, bg);
    painter.rect_stroke(
        banner_rect,
        8.0,
        Stroke::new(1.4, border),
        StrokeKind::Inside,
    );
    painter.text(
        banner_rect.center(),
        egui::Align2::CENTER_CENTER,
        text,
        egui::FontId::proportional(12.8),
        Color32::WHITE,
    );
}
