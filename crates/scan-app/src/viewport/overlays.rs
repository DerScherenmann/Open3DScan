//! Shared 2D-over-3D viewport HUD overlays: banners, tracking status, 3-point plane previews,
//! marker hover/selection rings, and selection strokes.

use egui::{Color32, Pos2, Rect, Stroke, StrokeKind, Vec2};
use scan_api::{DetectedMarker, ScanSessionState, SelectionTool, TrackingHealth, TrackingIssue};
use scan_compute::OrbitCamera;

use super::picking::{project_to_screen, transform_point};
use crate::interaction::PickedPoint;
use crate::theme::{ACCENT_CYAN, STATUS_GREEN, STATUS_RED, STATUS_YELLOW};

/// Actionable operator hint for a tracking issue (reference SDK surfaces the
/// per-frame failure reason instead of a generic "lost").
pub fn tracking_issue_hint(issue: TrackingIssue) -> &'static str {
    match issue {
        TrackingIssue::InsufficientPoints => "not enough 3D points — move closer or add detail",
        TrackingIssue::Textureless => "scene has no texture — add texture or use markers",
        TrackingIssue::Markerless => "no markers in view",
        TrackingIssue::AmbiguousPlane => "surface too flat — tilt scanner or add markers",
        TrackingIssue::MovingTooFast => "slow down",
    }
}

pub fn paint_info_banner(
    painter: &egui::Painter,
    viewport_rect: Rect,
    text: &str,
    border: Color32,
) {
    let banner_w = (viewport_rect.width() - 32.0).clamp(260.0, 660.0);
    let banner_rect = Rect::from_center_size(
        Pos2::new(viewport_rect.center().x, viewport_rect.top() + 26.0),
        Vec2::new(banner_w, 30.0),
    );
    painter.rect_filled(
        banner_rect,
        8.0,
        Color32::from_rgba_unmultiplied(15, 22, 34, 232),
    );
    painter.rect_stroke(
        banner_rect,
        8.0,
        Stroke::new(1.5, border),
        StrokeKind::Inside,
    );
    painter.text(
        banner_rect.center(),
        egui::Align2::CENTER_CENTER,
        text,
        egui::FontId::proportional(12.2),
        Color32::WHITE,
    );
}

#[test]
fn floor_preview_tracks_node_and_points_up_for_both_windings() {
    let m = [[1.,0.,0.,0.], [0.,0.,1.,0.], [0.,-1.,0.,0.], [0.,3.,5.,1.]];
    let mut pts = [[0.,0.,0.], [1.,0.,0.], [0.,0.,1.]].map(|pos_mm| PickedPoint {pos_mm, marker_index: None});
    for _ in 0..2 {
        let world = plane_positions(&pts, m);
        assert_eq!(world[0], [0.,3.,5.]);
        assert_eq!(plane_normal(&world, false).unwrap()[2], 1.);
        assert_eq!(plane_normal(&world, true).unwrap()[2], -1.);
        pts.swap(1,2);
    }
}

fn plane_positions(points: &[PickedPoint], model: [[f32;4];4]) -> Vec<[f32;3]> {
    points.iter().map(|p| transform_point(model, p.pos_mm)).collect()
}

fn plane_normal(world: &[[f32; 3]], flip: bool) -> Option<[f32;3]> {
    let &[a,b,c] = world else { return None };
    let [x,y,z] = [b[0]-a[0], b[1]-a[1], b[2]-a[2]];
    let [u,v,w] = [c[0]-a[0], c[1]-a[1], c[2]-a[2]];
    let n = [y*w-z*v, z*u-x*w, x*v-y*u];
    let len = (n[0]*n[0]+n[1]*n[1]+n[2]*n[2]).sqrt();
    if !len.is_finite() || len < 1e-4 { return None; }
    let scale = if (n[2] < 0.) != flip { -len } else { len };
    Some(n.map(|v| v/scale))
}

#[allow(clippy::too_many_arguments)]
pub fn paint_three_point_plane_overlay(
    painter: &egui::Painter,
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    points: &[PickedPoint],
    model: [[f32;4];4],
    floor: bool,
    flip_normal: bool,
    accent: Color32,
) {
    let prefix = if floor { "F" } else { "C" };
    let world = plane_positions(points, model);
    let mut screen_pts = Vec::with_capacity(points.len());
    for (i, pt) in points.iter().enumerate() {
        if let Some(sp) = project_to_screen(camera, rect, aspect, world[i]) {
            screen_pts.push(sp);
            painter.circle_filled(sp, 8.5, Color32::from_rgba_unmultiplied(14, 18, 28, 220));
            painter.circle_stroke(sp, 8.5, Stroke::new(2.0, accent));
            let lbl = if pt.marker_index.is_some() {
                format!("{prefix}{}M", i + 1)
            } else {
                format!("{prefix}{}", i + 1)
            };
            painter.text(
                sp + Vec2::new(11.0, -9.0),
                egui::Align2::LEFT_CENTER,
                lbl,
                egui::FontId::monospace(10.5),
                accent,
            );
        }
    }

    if points.len() == 3 {
        let [p0, p1, p2] = [world[0], world[1], world[2]];
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        if let Some(n) = plane_normal(&world, flip_normal) {
            let c = [
                (p0[0] + p1[0] + p2[0]) / 3.0,
                (p0[1] + p1[1] + p2[1]) / 3.0,
                (p0[2] + p1[2] + p2[2]) / 3.0,
            ];
            let span = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2])
                .sqrt()
                .max((e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2]).sqrt())
                .clamp(35.0, 220.0)
                * 0.9;
            let ulen = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2])
                .sqrt()
                .max(1e-4);
            let u = [e1[0] / ulen, e1[1] / ulen, e1[2] / ulen];
            let v = [
                n[1] * u[2] - n[2] * u[1],
                n[2] * u[0] - n[0] * u[2],
                n[0] * u[1] - n[1] * u[0],
            ];
            let corners_3d = [
                [
                    c[0] + (-u[0] - v[0]) * span,
                    c[1] + (-u[1] - v[1]) * span,
                    c[2] + (-u[2] - v[2]) * span,
                ],
                [
                    c[0] + (u[0] - v[0]) * span,
                    c[1] + (u[1] - v[1]) * span,
                    c[2] + (u[2] - v[2]) * span,
                ],
                [
                    c[0] + (u[0] + v[0]) * span,
                    c[1] + (u[1] + v[1]) * span,
                    c[2] + (u[2] + v[2]) * span,
                ],
                [
                    c[0] + (-u[0] + v[0]) * span,
                    c[1] + (-u[1] + v[1]) * span,
                    c[2] + (-u[2] + v[2]) * span,
                ],
            ];
            let mut quad_2d = Vec::with_capacity(4);
            for pt in corners_3d {
                if let Some(sp) = project_to_screen(camera, rect, aspect, pt) {
                    quad_2d.push(sp);
                }
            }
            if quad_2d.len() == 4 {
                let fill = Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 36);
                painter.add(egui::Shape::convex_polygon(
                    quad_2d,
                    fill,
                    Stroke::new(1.5, accent),
                ));
            }
            let tip_3d = [
                c[0] + n[0] * (span * 0.65),
                c[1] + n[1] * (span * 0.65),
                c[2] + n[2] * (span * 0.65),
            ];
            if let (Some(c2), Some(t2)) = (
                project_to_screen(camera, rect, aspect, c),
                project_to_screen(camera, rect, aspect, tip_3d),
            ) {
                painter.line_segment([c2, t2], Stroke::new(2.4, STATUS_GREEN));
                painter.circle_filled(t2, 4.0, STATUS_GREEN);
                painter.text(
                    t2 + Vec2::new(6.0, -6.0),
                    egui::Align2::LEFT_CENTER,
                    "+Up",
                    egui::FontId::monospace(10.0),
                    STATUS_GREEN,
                );
            }
        }
    } else if screen_pts.len() == 2 {
        painter.line_segment([screen_pts[0], screen_pts[1]], Stroke::new(1.6, accent));
    }
}

pub fn paint_marker_hover_ring(
    painter: &egui::Painter,
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    world_pos: [f32; 3],
    label: &str,
    color: Color32,
) {
    if let Some(sp) = project_to_screen(camera, rect, aspect, world_pos) {
        painter.circle_stroke(sp, 11.0, Stroke::new(2.2, color));
        painter.text(
            sp + Vec2::new(13.0, -10.0),
            egui::Align2::LEFT_CENTER,
            label,
            egui::FontId::monospace(10.5),
            color,
        );
    }
}

pub fn paint_selected_markers(
    painter: &egui::Painter,
    camera: &OrbitCamera,
    rect: Rect,
    aspect: f32,
    model: [[f32; 4]; 4],
    markers: &[DetectedMarker],
    selected: &[usize],
) {
    for &mi in selected {
        if let Some(m) = markers.get(mi) {
            let wp = transform_point(model, m.position_mm);
            if let Some(sp) = project_to_screen(camera, rect, aspect, wp) {
                painter.circle_stroke(sp, 10.0, Stroke::new(2.2, STATUS_RED));
                painter.text(
                    sp + Vec2::new(11.0, -9.0),
                    egui::Align2::LEFT_CENTER,
                    format!("M{}", mi + 1),
                    egui::FontId::monospace(10.0),
                    STATUS_RED,
                );
            }
        }
    }
}

pub fn paint_selection_stroke(
    painter: &egui::Painter,
    tool: SelectionTool,
    drag_start: Option<Pos2>,
    drag_end: Option<Pos2>,
    lasso_points: &[Pos2],
    hover_pos: Option<Pos2>,
    deselect: bool,
) {
    let (stroke_col, fill_col) = if deselect {
        (ACCENT_CYAN, Color32::from_rgba_unmultiplied(34, 211, 238, 36))
    } else {
        (STATUS_RED, Color32::from_rgba_unmultiplied(239, 68, 68, 36))
    };
    match tool {
        SelectionTool::Box => {
            if let (Some(a), Some(b)) = (drag_start, drag_end) {
                let sel = Rect::from_two_pos(a, b);
                painter.rect_filled(sel, 2.0, fill_col);
                painter.rect_stroke(sel, 2.0, Stroke::new(1.5, stroke_col), StrokeKind::Middle);
            }
        }
        SelectionTool::Lasso => {
            if lasso_points.len() >= 2 {
                let mut closed = lasso_points.to_vec();
                closed.push(lasso_points[0]);
                painter.add(egui::Shape::line(closed, Stroke::new(1.8, stroke_col)));
            }
        }
        SelectionTool::Brush { radius_px } => {
            if let Some(hover) = hover_pos {
                let brush_fill = if deselect {
                    Color32::from_rgba_unmultiplied(34, 211, 238, 24)
                } else {
                    Color32::from_rgba_unmultiplied(239, 68, 68, 24)
                };
                painter.circle_filled(hover, radius_px, brush_fill);
                painter.circle_stroke(hover, radius_px, Stroke::new(1.5, stroke_col));
            }
        }
        SelectionTool::ConnectedBody => {
            if let Some(pos) = hover_pos {
                painter.circle_stroke(pos, 5., Stroke::new(1.5, stroke_col));
            }
        }
        SelectionTool::None => {}
    }
}

#[allow(clippy::too_many_arguments)]
pub fn paint_tracking_banner(
    painter: &egui::Painter,
    viewport_rect: Rect,
    session_state: ScanSessionState,
    health: TrackingHealth,
    tracking_issue: Option<TrackingIssue>,
    tracking_mode: scan_api::TrackingMode,
    is_scan_stage: bool,
    has_scans: bool,
    time_secs: f64,
) {
    let (bg, border, text): (Color32, Color32, std::borrow::Cow<'static, str>) =
        if session_state == ScanSessionState::Paused {
            (
                Color32::from_rgba_unmultiplied(18, 46, 70, 232),
                ACCENT_CYAN,
                "SCANNER ARMED — press physical Start button on scanner to scan / resume".into(),
            )
        } else if session_state == ScanSessionState::Ready && is_scan_stage {
            (
                Color32::from_rgba_unmultiplied(44, 38, 18, 228),
                STATUS_YELLOW,
                if has_scans {
                    "READY — click \"Create New Scan\" to arm the scanner"
                        .into()
                } else {
                    "READY — click \"Arm Scanner\" to start the preview"
                        .into()
                },
            )
        } else if session_state == ScanSessionState::Disconnected && is_scan_stage {
            (
                Color32::from_rgba_unmultiplied(46, 22, 26, 220),
                STATUS_RED,
                "SCANNER OFFLINE — connect scanner over USB, then click \"Arm Scanner\"".into(),
            )
        } else {
            match health {
                TrackingHealth::Idle => return,
                TrackingHealth::Locked => (
                    Color32::from_rgba_unmultiplied(16, 62, 36, 220),
                    STATUS_GREEN,
                    "TRACKING LOCKED".into(),
                ),
                // With a known failure reason, tell the operator exactly what to
                // fix (reference SDK surfaces per-frame failure taxonomy instead
                // of a generic degraded/lost state).
                TrackingHealth::Degraded => (
                    Color32::from_rgba_unmultiplied(78, 56, 12, 230),
                    STATUS_YELLOW,
                    match tracking_issue {
                        Some(issue) => {
                            format!("TRACKING DEGRADED — {}", tracking_issue_hint(issue)).into()
                        }
                        None => match tracking_mode {
                            scan_api::TrackingMode::Marker => {
                                "TRACKING DEGRADED — slow down or keep 3+ markers in view".into()
                            }
                            scan_api::TrackingMode::Geometry => {
                                "TRACKING DEGRADED — slow down and keep 3D geometry in view".into()
                            }
                            scan_api::TrackingMode::Texture => {
                                "TRACKING DEGRADED — slow down and keep textured surface in view"
                                    .into()
                            }
                        },
                    },
                ),
                TrackingHealth::Lost => {
                    let flash = ((time_secs * 5.0).sin() > 0.0) as u8;
                    let alpha = if flash == 1 { 242 } else { 155 };
                    (
                        Color32::from_rgba_unmultiplied(175, 22, 28, alpha),
                        STATUS_RED,
                        match tracking_issue {
                            Some(issue) => {
                                format!("TRACKING LOST — {}", tracking_issue_hint(issue)).into()
                            }
                            None => match tracking_mode {
                                scan_api::TrackingMode::Marker => {
                                    "TRACKING LOST — aim back at 4+ known markers to relocalize"
                                        .into()
                                }
                                scan_api::TrackingMode::Geometry => {
                                    "TRACKING LOST — aim back at previously scanned surface to relocalize"
                                        .into()
                                }
                                scan_api::TrackingMode::Texture => {
                                    "TRACKING LOST — aim back at previously scanned texture to relocalize"
                                        .into()
                                }
                            },
                        },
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
        text.as_ref(),
        egui::FontId::proportional(12.8),
        Color32::WHITE,
    );
}
