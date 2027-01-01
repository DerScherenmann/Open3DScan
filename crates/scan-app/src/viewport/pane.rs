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
    #[cfg(feature = "experimental-t14")]
    pub voxel_saved_near: Option<f32>,
}

impl ViewportPane {
    pub fn new(render_state: Option<&egui_wgpu::RenderState>, width: u32, height: u32) -> Self {
        let mut pane = Self {
            renderer: None,
            texture_id: None,
            camera: OrbitCamera::default(),
            #[cfg(feature = "experimental-t14")]
            voxel_saved_near: None,
        };
        pane.ensure_initialized(render_state, width, height);
        pane
    }

    pub fn new_lazy() -> Self {
        Self {
            renderer: None,
            texture_id: None,
            camera: OrbitCamera::default(),
            #[cfg(feature = "experimental-t14")]
            voxel_saved_near: None,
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

    /// Returns `true` if the user moved the camera.
    pub fn handle_camera_input(
        &mut self,
        ui: &egui::Ui,
        response: &Response,
        selection_active: bool,
    ) -> bool {
        let navigation = crate::controls::Navigation::current(ui.ctx(), selection_active);
        self.camera.orthographic = navigation.orthographic;
        if selection_active && response.dragged_by(egui::PointerButton::Primary) {
            return false;
        }
        let shift_held = ui.input(|i| i.modifiers.shift);
        let mut moved = false;

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.zoom(scroll * navigation.zoom);
                moved = true;
            }
        }
        if response.dragged_by(navigation.orbit) {
            let d = response.drag_delta();
            if d.length_sq() > 0.0 {
                if shift_held {
                    self.camera.pan(d.x, d.y);
                } else {
                    self.camera.orbit(d.x, d.y);
                }
                moved = true;
            }
        } else if response.dragged_by(navigation.pan) {
            let d = response.drag_delta();
            if d.length_sq() > 0.0 {
                self.camera.pan(d.x, d.y);
                moved = true;
            }
        }
        moved
    }

    pub fn zoom(&mut self, scroll_delta: f32) {
        // A camera in voxel inspection can zoom below the usual 15 mm limit.
        #[cfg(feature = "experimental-t14")]
        if self.voxel_saved_near.is_some() {
            let factor = (1.0 - scroll_delta * 0.0015).clamp(0.5, 2.0);
            self.camera.distance = (self.camera.distance * factor).clamp(0.05, 4500.0);
            return;
        }
        self.camera.zoom(scroll_delta);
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
        overlay: Option<(SceneNodeId, &scan_api::MeshBuffer)>,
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
        let ppp = ppp * f32::from(scan_backend::current_preview_profile().scale) / 100.;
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

        let map = if shading == ShadingMode::ScanQuality && overlay.is_none() {
            super::toolbar::visible_overlap(snap, |id| backend.mesh_buffer(id))
        } else {
            None
        };
        let mut items = Vec::with_capacity(nodes.len());
        for &(node, model) in nodes {
            match node.kind {
                SceneNodeKind::Mesh | SceneNodeKind::CadReference => {
                    if let Some(mb) = overlay.filter(|(id, _)| *id == node.id)
                        .map(|(_, mesh)| mesh).or_else(|| backend.mesh_buffer(node.id)) {
                        renderer.sync_mesh_overlay(&rs.device, node.id, mb, map);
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
                    let preview = snap.timeline_preview.as_ref().filter(|(id,_)| *id == node.id);
                    let fusion = snap.fusion_preview.as_ref().filter(|p| p.request.source == node.id);
                    if let Some(pc) = preview.map(|(_,pc)|pc.as_ref())
                        .or_else(|| fusion.map(|p| p.cloud.as_ref()))
                        .or_else(|| backend.point_cloud_buffer(node.id)) {
                        if snap.device.session_state == ScanSessionState::Scanning
                            && preview.is_none() && fusion.is_none()
                        {
                            renderer.sync_live_point_cloud(&rs.device, &rs.queue, node.id, pc);
                        } else {
                            renderer.sync_point_cloud(&rs.device, &rs.queue, node.id, pc);
                        }
                        items.push(RenderItem {
                            id: node.id,
                            transform: model,
                            is_mesh: false,
                        });
                    }
                }
            }
        }

        let marker_items: Vec<MarkerRenderItem> = if show_markers && snap.timeline_preview.is_none() {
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
#[cfg(test)]
mod tests {
    use super::*;
    use crate::controls::{Controls, apply};
    use egui::{Event, Modifiers, PointerButton, Sense, pos2, vec2};

    #[test]
    fn remapped_drag_respects_selection_and_shift_pan() {
        let drag = |selection, shift, button| {
            let ctx = egui::Context::default();
            apply(&ctx, &Controls::parse("navigation=left,right,-2"));
            let mut pane = ViewportPane::new_lazy();
            let pos = pos2(40., 40.);
            let modifiers = Modifiers {
                shift,
                ..Default::default()
            };
            for events in [
                vec![Event::PointerMoved(pos)],
                vec![Event::PointerButton {
                    pos,
                    button,
                    pressed: true,
                    modifiers,
                }],
                vec![Event::PointerMoved(pos + vec2(30., 5.))],
            ] {
                let input = egui::RawInput {
                    events: std::iter::once(Event::ModifiersChanged(modifiers)).chain(events).collect(),
                    ..Default::default()
                };
                ctx.run_ui(input, |ui| {
                    let (_, response) =
                        ui.allocate_exact_size(vec2(180., 180.), Sense::click_and_drag());
                    pane.handle_camera_input(ui, &response, selection);
                }).textures_delta.clear();
            }
            pane.camera
        };
        let original = OrbitCamera::default();
        let reserved = drag(true, false, PointerButton::Primary);
        assert_eq!(reserved.orientation, original.orientation);
        assert_eq!(reserved.target, original.target);
        assert_ne!(
            drag(false, false, PointerButton::Primary).orientation,
            original.orientation
        );
        assert_ne!(
            drag(true, false, PointerButton::Middle).orientation,
            original.orientation
        );
        assert_ne!(
            drag(false, true, PointerButton::Primary).target,
            original.target
        );
        assert_ne!(
            drag(true, false, PointerButton::Secondary).target,
            original.target
        );
    }
}
