//! Shared base 3D Vulkan viewport pane (`ViewportPane`) reused by both the single
//! main viewport and each half of the split-screen multi-scan alignment viewport.

use egui::{Color32, Pos2, Rect, Response, TextureId};
use scan_api::{
    AppStateSnapshot, DetectedMarker, ScanSessionState, ScannerBackend, SceneNode, SceneNodeId,
    SceneNodeKind, ShadingMode,
};
use scan_compute::{
    LaserLineRenderItem, MarkerRenderItem, OrbitCamera, RenderItem, ViewportRenderer,
};

use super::picking::{transform_normal, transform_point};
use crate::theme::distance_color;

/// Reusable offscreen Vulkan 3D viewport pane with its own camera and offscreen render target.
pub struct ViewportPane {
    pub renderer: Option<ViewportRenderer>,
    pub texture_id: Option<TextureId>,
    pub camera: OrbitCamera,
}

impl ViewportPane {
    pub fn new(render_state: Option<&egui_wgpu::RenderState>, width: u32, height: u32) -> Self {
        let mut pane = Self {
            renderer: None,
            texture_id: None,
            camera: OrbitCamera::default(),
        };
        pane.ensure_initialized(render_state, width, height);
        pane
    }

    pub fn new_lazy() -> Self {
        Self {
            renderer: None,
            texture_id: None,
            camera: OrbitCamera::default(),
        }
    }

    pub fn ensure_initialized(
        &mut self,
        render_state: Option<&egui_wgpu::RenderState>,
        width: u32,
        height: u32,
    ) {
        if self.renderer.is_none()
            && let Some(rs) = render_state
        {
            let r = ViewportRenderer::new(&rs.device, width.max(1), height.max(1));
            let tid = rs.renderer.write().register_native_texture(
                &rs.device,
                r.color_view(),
                wgpu::FilterMode::Linear,
            );
            self.renderer = Some(r);
            self.texture_id = Some(tid);
        }
    }

    /// Standard CAD camera navigation: Scroll = Zoom, MMB = Orbit (Shift+MMB or RMB = Pan).
    /// Returns `true` if the user moved the camera.
    pub fn handle_camera_input(&mut self, ui: &egui::Ui, response: &Response) -> bool {
        let shift_held = ui.input(|i| i.modifiers.shift);
        let mut moved = false;

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.camera.zoom(scroll);
                moved = true;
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
                moved = true;
            }
        } else if response.dragged_by(egui::PointerButton::Secondary) {
            let d = response.drag_delta();
            if d.length_sq() > 0.0 {
                self.camera.pan(d.x, d.y);
                moved = true;
            }
        }
        moved
    }

    /// Upload the requested scene nodes, 3D markers, and optional laser lines, render into the
    /// offscreen Vulkan texture, and composite into `rect`.
    #[allow(clippy::too_many_arguments)]
    pub fn render_into_rect(
        &mut self,
        ui: &mut egui::Ui,
        rect: Rect,
        render_state: Option<&egui_wgpu::RenderState>,
        backend: &dyn ScannerBackend,
        snap: &AppStateSnapshot,
        nodes: &[(&SceneNode, [[f32; 4]; 4])],
        markers: &[DetectedMarker],
        show_markers: bool,
        show_laser_lines: bool,
        shading: ShadingMode,
        render_grid: bool,
    ) {
        let (Some(rs), Some(renderer), Some(tid)) =
            (render_state, self.renderer.as_mut(), self.texture_id)
        else {
            ui.painter()
                .rect_filled(rect, 0.0, Color32::from_rgb(11, 14, 20));
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Vulkan 3D Viewport",
                egui::FontId::proportional(16.0),
                Color32::GRAY,
            );
            return;
        };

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

        let mut items = Vec::with_capacity(nodes.len());
        for &(node, model) in nodes {
            match node.kind {
                SceneNodeKind::Mesh | SceneNodeKind::CadReference => {
                    if let Some(mb) = backend.mesh_buffer(node.id) {
                        renderer.sync_mesh(&rs.device, node.id, mb);
                        items.push(RenderItem {
                            id: node.id,
                            transform: model,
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
                            transform: model,
                            is_mesh: false,
                        });
                    }
                }
            }
        }

        let marker_items: Vec<MarkerRenderItem> = if show_markers {
            let is_scanning = snap.device.session_state == ScanSessionState::Scanning;
            markers
                .iter()
                .map(|m| build_marker_render_item(m, is_scanning, snap))
                .collect()
        } else {
            Vec::new()
        };
        renderer.sync_markers(&rs.device, &rs.queue, &marker_items);

        let laser_items: Vec<LaserLineRenderItem> = if show_laser_lines {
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

        renderer.render(
            &rs.device,
            &rs.queue,
            &self.camera,
            &items,
            shading,
            render_grid,
        );

        ui.painter().image(
            tid,
            rect,
            Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
            Color32::WHITE,
        );
    }
}

/// Transform a list of local-space markers by `model` into world space for rendering.
pub fn transform_markers(markers: &[DetectedMarker], model: [[f32; 4]; 4]) -> Vec<DetectedMarker> {
    markers
        .iter()
        .map(|m| {
            let mut out = *m;
            out.position_mm = transform_point(model, m.position_mm);
            out.normal = transform_normal(model, m.normal);
            out
        })
        .collect()
}

fn build_marker_render_item(
    m: &DetectedMarker,
    is_scanning: bool,
    snap: &AppStateSnapshot,
) -> MarkerRenderItem {
    let inner_r = (m.diameter_mm * 0.5).clamp(1.0, 5.0);
    let outer_r = inner_r * (5.0 / 3.0);
    let inner_col = if is_scanning && m.visible {
        let col = distance_color(m.distance_mm, snap.device.capabilities.working_distance_mm);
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
}
