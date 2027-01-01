//! Split-screen dual 3D viewport for interactive marker / point-pair multi-scan alignment.
//! Reuses two [`super::pane::ViewportPane`] instances with independent cameras and picking.

use egui::{Color32, Pos2, Rect, Sense, Stroke, StrokeKind, Vec2};
use scan_api::{AppStateSnapshot, ScannerBackend, SceneNodeId, ShadingMode};

use super::ViewportWidget;
use super::overlays::{paint_info_banner, paint_marker_hover_ring};
use super::pane::{ViewportPane, transform_markers};
use super::picking::{
    collect_node_markers, pick_marker, pick_point_or_marker, project_to_screen, transform_point,
};
use crate::interaction::{PickedPoint, ViewportInteraction, pair_color};
use crate::theme::{ACCENT_CYAN, STATUS_YELLOW};

impl ViewportWidget {
    pub(super) fn ui_split_align(
        &mut self,
        ui: &mut egui::Ui,
        render_state: Option<&egui_wgpu::RenderState>,
        backend: &dyn ScannerBackend,
        snap: &AppStateSnapshot,
        interaction: &mut ViewportInteraction,
        shading: ShadingMode,
    ) -> Rect {
        self.split_left_pane
            .ensure_initialized(render_state, 400, 600);
        self.split_right_pane
            .ensure_initialized(render_state, 400, 600);

        let avail = ui.available_size().max(Vec2::new(128.0, 64.0));
        let full_rect = ui.available_rect_before_wrap();
        let divider_w = 4.0;
        let half_w = ((avail.x - divider_w) * 0.5).max(64.0);
        let left_rect = Rect::from_min_size(full_rect.min, Vec2::new(half_w, avail.y));
        let right_rect = Rect::from_min_size(
            Pos2::new(left_rect.right() + divider_w, full_rect.top()),
            Vec2::new(half_w, avail.y),
        );
        let _ = ui.allocate_exact_size(avail, Sense::hover());

        if interaction.split_align.fit_left_pending {
            if let Some(id) = interaction.split_align.left_node
                && let Some(n) = snap.scene.iter().find(|n| n.id == id)
            {
                self.split_left_pane.camera.fit_bounds(n.bounds_mm);
            }
            interaction.split_align.fit_left_pending = false;
        }
        if interaction.split_align.fit_right_pending {
            if let Some(id) = interaction.split_align.right_node
                && let Some(n) = snap.scene.iter().find(|n| n.id == id)
            {
                self.split_right_pane.camera.fit_bounds(n.bounds_mm);
            }
            interaction.split_align.fit_right_pending = false;
        }

        let snap_to_markers = interaction.split_align.snap_to_markers;

        let left_click = render_split_pane(
            ui,
            left_rect,
            "split_align_left_pane",
            render_state,
            &mut self.split_left_pane,
            backend,
            snap,
            interaction.split_align.left_node,
            shading,
            snap_to_markers,
            self.show_markers,
            true,
            &interaction.split_align.pairs,
            interaction.split_align.pending_left,
            interaction.split_align.pending_right.is_some(),
        );
        if let Some(pt) = left_click {
            interaction.split_align.record_left_click(pt);
        }

        let right_click = render_split_pane(
            ui,
            right_rect,
            "split_align_right_pane",
            render_state,
            &mut self.split_right_pane,
            backend,
            snap,
            interaction.split_align.right_node,
            shading,
            snap_to_markers,
            self.show_markers,
            false,
            &interaction.split_align.pairs,
            interaction.split_align.pending_right,
            interaction.split_align.pending_left.is_some(),
        );
        if let Some(pt) = right_click {
            interaction.split_align.record_right_click(pt);
        }

        let divider_rect = Rect::from_min_max(
            Pos2::new(left_rect.right(), full_rect.top()),
            Pos2::new(right_rect.left(), full_rect.bottom()),
        );
        ui.painter()
            .rect_filled(divider_rect, 0.0, Color32::from_rgb(30, 38, 52));

        let next_num = interaction.split_align.pairs.len() + 1;
        let (banner_text, banner_col) = if interaction.split_align.pending_left.is_some() {
            (
                format!("PAIR #{next_num} — Click matching marker or point on RIGHT (Moving) scan"),
                STATUS_YELLOW,
            )
        } else if interaction.split_align.pending_right.is_some() {
            (
                format!(
                    "PAIR #{next_num} — Click matching marker or point on LEFT (Reference) scan"
                ),
                ACCENT_CYAN,
            )
        } else {
            (
                format!(
                    "PAIR #{next_num} — Click marker or point on LEFT (Reference) scan, then matching point on RIGHT"
                ),
                ACCENT_CYAN,
            )
        };
        let painter = ui.painter_at(full_rect);
        paint_info_banner(&painter, full_rect, &banner_text, banner_col);

        full_rect
    }
}

#[allow(clippy::too_many_arguments)]
fn render_split_pane(
    ui: &mut egui::Ui,
    rect: Rect,
    id_salt: &str,
    render_state: Option<&egui_wgpu::RenderState>,
    pane: &mut ViewportPane,
    backend: &dyn ScannerBackend,
    snap: &AppStateSnapshot,
    node_id: Option<SceneNodeId>,
    shading: ShadingMode,
    snap_to_markers: bool,
    show_markers: bool,
    is_left: bool,
    pairs: &[(PickedPoint, PickedPoint)],
    pending_here: Option<PickedPoint>,
    expecting_here: bool,
) -> Option<PickedPoint> {
    let aspect = rect.width() / rect.height().max(1.0);
    let response = ui.interact(rect, egui::Id::unique(id_salt), Sense::click_and_drag());
    let cube = super::view_cube::Cube::new(ui, &response, rect, 40.);
    cube.input(&mut pane.camera);
    pane.handle_camera_input(ui, &response, false);

    let node = node_id.and_then(|id| snap.scene.iter().find(|n| n.id == id));
    let local_markers = node_id
        .map(|id| collect_node_markers(backend, snap, id))
        .unwrap_or_default();

    let (nodes_to_render, world_markers) = if let Some(n) = node {
        (
            vec![(n, n.transform)],
            transform_markers(&local_markers, n.transform),
        )
    } else {
        (Vec::new(), Vec::new())
    };

    pane.render_into_rect(
        ui,
        rect,
        render_state,
        backend,
        snap,
        &nodes_to_render,
        &world_markers,
        show_markers,
        false,
        shading,
        true,
        None,
    );

    let painter = ui.painter_at(rect);
    let accent = if is_left { ACCENT_CYAN } else { STATUS_YELLOW };
    if expecting_here {
        painter.rect_stroke(
            rect.shrink(1.5),
            2.0,
            Stroke::new(2.5, accent),
            StrokeKind::Inside,
        );
    }

    // Bottom-left scan label badge
    let title = match node {
        Some(n) => format!(
            "{} · {}",
            if is_left {
                "LEFT (Reference)"
            } else {
                "RIGHT (Moving)"
            },
            n.name
        ),
        None => if is_left {
            "LEFT · Select Reference Scan"
        } else {
            "RIGHT · Select Moving Scan"
        }
        .to_string(),
    };
    let badge_rect = Rect::from_min_size(
        Pos2::new(rect.left() + 10.0, rect.bottom() - 34.0),
        Vec2::new((rect.width() - 78.0).clamp(140.0, 320.0), 24.0),
    );
    painter.rect_filled(
        badge_rect,
        6.0,
        Color32::from_rgba_unmultiplied(15, 20, 30, 220),
    );
    painter.rect_stroke(
        badge_rect,
        6.0,
        Stroke::new(1.0, accent),
        StrokeKind::Inside,
    );
    painter.text(
        Pos2::new(badge_rect.left() + 8.0, badge_rect.center().y),
        egui::Align2::LEFT_CENTER,
        title,
        egui::FontId::proportional(11.5),
        Color32::WHITE,
    );

    // Bottom-right Fit button
    let fit_rect = Rect::from_min_size(
        Pos2::new(rect.right() - 56.0, rect.bottom() - 34.0),
        Vec2::new(46.0, 24.0),
    );
    let fit_resp = ui.interact(
        fit_rect,
        egui::Id::unique(format!("{id_salt}_fit")),
        Sense::click(),
    );
    painter.rect_filled(
        fit_rect,
        6.0,
        if fit_resp.hovered() {
            Color32::from_rgba_unmultiplied(40, 52, 72, 230)
        } else {
            Color32::from_rgba_unmultiplied(15, 20, 30, 220)
        },
    );
    painter.rect_stroke(
        fit_rect,
        6.0,
        Stroke::new(1.0, Color32::from_rgb(65, 78, 98)),
        StrokeKind::Inside,
    );
    painter.text(
        fit_rect.center(),
        egui::Align2::CENTER_CENTER,
        "Fit",
        egui::FontId::proportional(11.0),
        Color32::WHITE,
    );
    if fit_resp.clicked()
        && let Some(n) = node
    {
        pane.camera.fit_bounds(n.bounds_mm);
    }

    let n = node?;

    // Draw completed correspondence pair badges
    for (i, (lp, rp)) in pairs.iter().enumerate() {
        let pt = if is_left { lp } else { rp };
        let wp = transform_point(n.transform, pt.pos_mm);
        if let Some(sp) = project_to_screen(&pane.camera, rect, aspect, wp) {
            let col = pair_color(i);
            painter.circle_filled(sp, 9.0, Color32::from_rgba_unmultiplied(12, 16, 24, 215));
            painter.circle_stroke(sp, 9.0, Stroke::new(2.2, col));
            painter.text(
                sp,
                egui::Align2::CENTER_CENTER,
                format!("{}", i + 1),
                egui::FontId::monospace(10.5),
                col,
            );
        }
    }
    if let Some(pt) = pending_here {
        let wp = transform_point(n.transform, pt.pos_mm);
        if let Some(sp) = project_to_screen(&pane.camera, rect, aspect, wp) {
            let col = pair_color(pairs.len());
            painter.circle_stroke(sp, 12.0, Stroke::new(2.4, col));
            painter.circle_filled(sp, 4.0, col);
            painter.text(
                sp + Vec2::new(14.0, -10.0),
                egui::Align2::LEFT_CENTER,
                format!("#{} (pending)", pairs.len() + 1),
                egui::FontId::monospace(10.5),
                col,
            );
        }
    }

    // Hover feedback on clickable markers
    if let Some(hover) = response.hover_pos()
        && !fit_rect.contains(hover)
        && snap_to_markers
        && let Some((mi, mpos)) = pick_marker(
            &pane.camera,
            rect,
            aspect,
            n.transform,
            &local_markers,
            hover,
            18.0,
        )
    {
        paint_marker_hover_ring(
            &painter,
            &pane.camera,
            rect,
            aspect,
            mpos,
            &format!("M#{}", mi + 1),
            Color32::WHITE,
        );
    }

    cube.paint(ui, &pane.camera);
    if response.clicked_by(egui::PointerButton::Primary)
        && let Some(click_pos) = response.interact_pointer_pos()
        && !fit_rect.contains(click_pos)
    {
        return pick_point_or_marker(
            &pane.camera,
            rect,
            aspect,
            n.transform,
            backend,
            n.id,
            &local_markers,
            click_pos,
            snap_to_markers,
        );
    }

    None
}
