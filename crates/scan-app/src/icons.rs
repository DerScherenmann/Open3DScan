//! Crisp procedural vector icons painted directly via `egui::Painter`.
//! Avoids missing system glyph issues and keeps iconography razor-sharp at any DPI.

use egui::{Color32, Pos2, Rect, Stroke, StrokeKind, Vec2};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Icon {
    // Brand & workflow
    RaptorLogo,
    Scan,
    Edit,
    Align,
    Mesh,
    Texture,
    Metrology,
    Export,
    // Scene & actions
    Eye,
    EyeOff,
    Focus,
    Rename,
    Trash,
    Refresh,
    Camera,
    Terminal,
    Save,
    FolderOpen,
    Play,
    Pause,
    Stop,
    Record,
    // Viewport tools
    BoxSelect,
    LassoSelect,
    BrushSelect,
    Grid,
    Markers,
    LaserLines,
    Follow,
    Reset,
    Undo,
    Redo,
    ChevronRight,
    ChevronDown,
}

/// Allocate a square icon slot and paint it centered.
pub fn paint_icon(painter: &egui::Painter, rect: Rect, icon: Icon, color: Color32) {
    let s = rect.width().min(rect.height());
    let c = rect.center();
    let r = s * 0.42;
    let sw = (s * 0.105).clamp(1.2, 1.8);
    let st = Stroke::new(sw, color);
    let pt = |x: f32, y: f32| Pos2::new(c.x + x * r, c.y + y * r);

    match icon {
        Icon::RaptorLogo => {
            // 3 diagonal laser beams + diamond sensor reticle
            let inner = Rect::from_center_size(c, Vec2::splat(r * 1.7));
            painter.rect_stroke(inner, 3.0, st, StrokeKind::Inside);
            painter.line_segment([pt(-0.6, -0.55), pt(0.6, -0.55)], st);
            painter.line_segment([pt(-0.75, 0.0), pt(0.75, 0.0)], st);
            painter.line_segment([pt(-0.6, 0.55), pt(0.6, 0.55)], st);
        }
        Icon::Scan => {
            // Corner brackets + horizontal laser scan line
            let k = 0.85;
            let a = 0.35;
            // Top-left
            painter.line_segment([pt(-k, -k + a), pt(-k, -k)], st);
            painter.line_segment([pt(-k, -k), pt(-k + a, -k)], st);
            // Top-right
            painter.line_segment([pt(k - a, -k), pt(k, -k)], st);
            painter.line_segment([pt(k, -k), pt(k, -k + a)], st);
            // Bottom-left
            painter.line_segment([pt(-k, k - a), pt(-k, k)], st);
            painter.line_segment([pt(-k, k), pt(-k + a, k)], st);
            // Bottom-right
            painter.line_segment([pt(k - a, k), pt(k, k)], st);
            painter.line_segment([pt(k, k), pt(k, k - a)], st);
            // Laser line
            painter.line_segment([pt(-0.7, 0.0), pt(0.7, 0.0)], st);
        }
        Icon::Edit => {
            // Point cloud eraser / diagonal edit pencil
            painter.line_segment([pt(-0.65, 0.65), pt(0.45, -0.45)], st);
            painter.line_segment([pt(-0.65, 0.65), pt(-0.2, 0.65)], st);
            painter.line_segment([pt(0.2, -0.7), pt(0.7, -0.2)], st);
            painter.circle_filled(pt(-0.55, -0.45), sw * 0.9, color);
            painter.circle_filled(pt(0.55, 0.5), sw * 0.9, color);
        }
        Icon::Align => {
            // Two overlapping offset squares
            let r1 = Rect::from_min_max(pt(-0.85, -0.85), pt(0.25, 0.25));
            let r2 = Rect::from_min_max(pt(-0.25, -0.25), pt(0.85, 0.85));
            painter.rect_stroke(r1, 1.5, st, StrokeKind::Middle);
            painter.rect_stroke(r2, 1.5, st, StrokeKind::Middle);
        }
        Icon::Mesh => {
            // Triangulated hexagon / wireframe diamond
            let top = pt(0.0, -0.9);
            let bot = pt(0.0, 0.9);
            let left = pt(-0.85, 0.0);
            let right = pt(0.85, 0.0);
            painter.line_segment([top, right], st);
            painter.line_segment([right, bot], st);
            painter.line_segment([bot, left], st);
            painter.line_segment([left, top], st);
            painter.line_segment([left, right], st);
            painter.line_segment([top, bot], st);
        }
        Icon::Texture => {
            // 2x2 checkerboard swatch
            let box_r = Rect::from_min_max(pt(-0.8, -0.8), pt(0.8, 0.8));
            painter.rect_stroke(box_r, 1.5, st, StrokeKind::Middle);
            painter.rect_filled(Rect::from_min_max(pt(-0.8, -0.8), pt(0.0, 0.0)), 0.0, color);
            painter.rect_filled(Rect::from_min_max(pt(0.0, 0.0), pt(0.8, 0.8)), 0.0, color);
        }
        Icon::Metrology => {
            // Caliper / ruler bar with tick marks
            painter.line_segment([pt(-0.85, 0.35), pt(0.85, 0.35)], st);
            painter.line_segment([pt(-0.85, -0.35), pt(-0.85, 0.35)], st);
            painter.line_segment([pt(0.85, -0.35), pt(0.85, 0.35)], st);
            painter.line_segment([pt(0.0, -0.2), pt(0.0, 0.35)], st);
            painter.line_segment([pt(-0.42, 0.0), pt(-0.42, 0.35)], st);
            painter.line_segment([pt(0.42, 0.0), pt(0.42, 0.35)], st);
        }
        Icon::Export => {
            // Upward arrow out of tray
            painter.line_segment([pt(0.0, 0.3), pt(0.0, -0.8)], st);
            painter.line_segment([pt(-0.4, -0.4), pt(0.0, -0.8)], st);
            painter.line_segment([pt(0.4, -0.4), pt(0.0, -0.8)], st);
            painter.line_segment([pt(-0.8, 0.25), pt(-0.8, 0.75)], st);
            painter.line_segment([pt(-0.8, 0.75), pt(0.8, 0.75)], st);
            painter.line_segment([pt(0.8, 0.75), pt(0.8, 0.25)], st);
        }
        Icon::Eye => {
            // Almond eye outline + pupil
            let pts_top = [pt(-0.9, 0.0), pt(-0.45, -0.5), pt(0.45, -0.5), pt(0.9, 0.0)];
            let pts_bot = [pt(-0.9, 0.0), pt(-0.45, 0.5), pt(0.45, 0.5), pt(0.9, 0.0)];
            painter.add(egui::Shape::line(pts_top.to_vec(), st));
            painter.add(egui::Shape::line(pts_bot.to_vec(), st));
            painter.circle_filled(c, r * 0.28, color);
        }
        Icon::EyeOff => {
            let pts_top = [
                pt(-0.85, 0.0),
                pt(-0.4, -0.45),
                pt(0.4, -0.45),
                pt(0.85, 0.0),
            ];
            let pts_bot = [pt(-0.85, 0.0), pt(-0.4, 0.45), pt(0.4, 0.45), pt(0.85, 0.0)];
            painter.add(egui::Shape::line(pts_top.to_vec(), st));
            painter.add(egui::Shape::line(pts_bot.to_vec(), st));
            painter.line_segment([pt(-0.8, 0.8), pt(0.8, -0.8)], st);
        }
        Icon::Focus => {
            // Crosshair reticle
            painter.circle_stroke(c, r * 0.62, st);
            painter.line_segment([pt(0.0, -0.95), pt(0.0, -0.35)], st);
            painter.line_segment([pt(0.0, 0.35), pt(0.0, 0.95)], st);
            painter.line_segment([pt(-0.95, 0.0), pt(-0.35, 0.0)], st);
            painter.line_segment([pt(0.35, 0.0), pt(0.95, 0.0)], st);
        }
        Icon::Rename => {
            // Pencil icon
            painter.line_segment([pt(-0.7, 0.7), pt(0.55, -0.55)], st);
            painter.line_segment([pt(-0.7, 0.7), pt(-0.25, 0.7)], st);
            painter.line_segment([pt(-0.7, 0.7), pt(-0.7, 0.25)], st);
            painter.line_segment([pt(0.3, -0.8), pt(0.8, -0.3)], st);
        }
        Icon::Trash => {
            // Clean bin outline
            painter.line_segment([pt(-0.75, -0.5), pt(0.75, -0.5)], st);
            painter.line_segment([pt(-0.3, -0.8), pt(0.3, -0.8)], st);
            let body = Rect::from_min_max(pt(-0.55, -0.5), pt(0.55, 0.8));
            painter.rect_stroke(body, 1.0, st, StrokeKind::Middle);
            painter.line_segment([pt(-0.18, -0.2), pt(-0.18, 0.5)], st);
            painter.line_segment([pt(0.18, -0.2), pt(0.18, 0.5)], st);
        }
        Icon::Refresh => {
            // Circular arrow
            let segs = 10;
            let mut pts = Vec::with_capacity(segs);
            for i in 0..segs {
                let a = -0.3 + (i as f32 / (segs - 1) as f32) * 4.8;
                pts.push(Pos2::new(
                    c.x + a.cos() * r * 0.72,
                    c.y + a.sin() * r * 0.72,
                ));
            }
            painter.add(egui::Shape::line(pts, st));
            painter.line_segment([pt(0.7, -0.22), pt(0.72, -0.68)], st);
            painter.line_segment([pt(0.7, -0.22), pt(0.28, -0.28)], st);
        }
        Icon::Camera => {
            let body = Rect::from_min_max(pt(-0.85, -0.45), pt(0.85, 0.65));
            painter.rect_stroke(body, 2.0, st, StrokeKind::Middle);
            painter.line_segment([pt(-0.35, -0.45), pt(-0.2, -0.75)], st);
            painter.line_segment([pt(-0.2, -0.75), pt(0.2, -0.75)], st);
            painter.line_segment([pt(0.2, -0.75), pt(0.35, -0.45)], st);
            painter.circle_stroke(pt(0.0, 0.1), r * 0.3, st);
        }
        Icon::Terminal => {
            let box_r = Rect::from_min_max(pt(-0.85, -0.7), pt(0.85, 0.7));
            painter.rect_stroke(box_r, 2.0, st, StrokeKind::Middle);
            painter.line_segment([pt(-0.48, -0.25), pt(-0.12, 0.05)], st);
            painter.line_segment([pt(-0.48, 0.35), pt(-0.12, 0.05)], st);
            painter.line_segment([pt(0.05, 0.35), pt(0.5, 0.35)], st);
        }
        Icon::Save => {
            // Crisp floppy disk outline + top label slot + bottom shutter
            let outer = [
                pt(-0.78, -0.78),
                pt(0.45, -0.78),
                pt(0.78, -0.45),
                pt(0.78, 0.78),
                pt(-0.78, 0.78),
                pt(-0.78, -0.78),
            ];
            painter.add(egui::Shape::line(outer.to_vec(), st));
            let top_slot = Rect::from_min_max(pt(-0.42, -0.78), pt(0.28, -0.22));
            painter.rect_stroke(top_slot, 0.5, st, StrokeKind::Middle);
            let bot_slot = Rect::from_min_max(pt(-0.45, 0.15), pt(0.45, 0.78));
            painter.rect_stroke(bot_slot, 0.5, st, StrokeKind::Middle);
        }
        Icon::FolderOpen => {
            // Crisp folder outline with tab
            let pts = [
                pt(-0.82, -0.62),
                pt(-0.2, -0.62),
                pt(-0.02, -0.38),
                pt(0.82, -0.38),
                pt(0.82, 0.68),
                pt(-0.82, 0.68),
                pt(-0.82, -0.62),
            ];
            painter.add(egui::Shape::line(pts.to_vec(), st));
        }
        Icon::Play => {
            let tri = vec![pt(-0.45, -0.65), pt(0.7, 0.0), pt(-0.45, 0.65)];
            painter.add(egui::Shape::convex_polygon(tri, color, Stroke::NONE));
        }
        Icon::Pause => {
            painter.rect_filled(
                Rect::from_min_max(pt(-0.55, -0.65), pt(-0.15, 0.65)),
                1.0,
                color,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.15, -0.65), pt(0.55, 0.65)),
                1.0,
                color,
            );
        }
        Icon::Stop => {
            painter.rect_filled(
                Rect::from_min_max(pt(-0.58, -0.58), pt(0.58, 0.58)),
                1.5,
                color,
            );
        }
        Icon::Record => {
            painter.circle_stroke(c, r * 0.8, st);
            painter.circle_filled(c, r * 0.42, color);
        }
        Icon::BoxSelect => {
            let b = Rect::from_min_max(pt(-0.75, -0.75), pt(0.75, 0.75));
            painter.rect_stroke(b, 1.0, st, StrokeKind::Middle);
        }
        Icon::LassoSelect => {
            painter.circle_stroke(pt(0.0, -0.1), r * 0.65, st);
            painter.line_segment([pt(0.25, 0.48), pt(0.65, 0.85)], st);
        }
        Icon::BrushSelect => {
            painter.circle_stroke(c, r * 0.7, st);
            painter.circle_filled(c, r * 0.25, color);
        }
        Icon::Grid => {
            painter.line_segment([pt(-0.8, -0.3), pt(0.8, -0.3)], st);
            painter.line_segment([pt(-0.8, 0.3), pt(0.8, 0.3)], st);
            painter.line_segment([pt(-0.3, -0.8), pt(-0.3, 0.8)], st);
            painter.line_segment([pt(0.3, -0.8), pt(0.3, 0.8)], st);
        }
        Icon::Markers => {
            painter.circle_stroke(c, r * 0.78, st);
            painter.circle_filled(c, r * 0.32, color);
        }
        Icon::LaserLines => {
            painter.line_segment([pt(-0.55, -0.75), pt(-0.55, 0.75)], st);
            painter.line_segment([pt(0.0, -0.85), pt(0.0, 0.85)], st);
            painter.line_segment([pt(0.55, -0.75), pt(0.55, 0.75)], st);
        }
        Icon::Follow => {
            painter.circle_stroke(c, r * 0.45, st);
            painter.line_segment([pt(-0.85, 0.0), pt(-0.45, 0.0)], st);
            painter.line_segment([pt(0.45, 0.0), pt(0.85, 0.0)], st);
            painter.line_segment([pt(0.0, -0.85), pt(0.0, -0.45)], st);
            painter.line_segment([pt(0.0, 0.45), pt(0.0, 0.85)], st);
        }
        Icon::Reset => {
            painter.line_segment([pt(-0.7, -0.7), pt(0.7, 0.7)], st);
            painter.line_segment([pt(0.7, -0.7), pt(-0.7, 0.7)], st);
        }
        Icon::Undo => {
            // Left-pointing curved undo arrow
            let pts = [
                pt(-0.72, -0.22),
                pt(0.18, -0.22),
                pt(0.58, -0.02),
                pt(0.68, 0.32),
                pt(0.45, 0.62),
                pt(-0.1, 0.65),
            ];
            painter.add(egui::Shape::line(pts.to_vec(), st));
            painter.line_segment([pt(-0.72, -0.22), pt(-0.34, -0.6)], st);
            painter.line_segment([pt(-0.72, -0.22), pt(-0.34, 0.16)], st);
        }
        Icon::Redo => {
            // Right-pointing curved redo arrow
            let pts = [
                pt(0.72, -0.22),
                pt(-0.18, -0.22),
                pt(-0.58, -0.02),
                pt(-0.68, 0.32),
                pt(-0.45, 0.62),
                pt(0.1, 0.65),
            ];
            painter.add(egui::Shape::line(pts.to_vec(), st));
            painter.line_segment([pt(0.72, -0.22), pt(0.34, -0.6)], st);
            painter.line_segment([pt(0.72, -0.22), pt(0.34, 0.16)], st);
        }
        Icon::ChevronRight => {
            painter.line_segment([pt(-0.25, -0.55), pt(0.35, 0.0)], st);
            painter.line_segment([pt(0.35, 0.0), pt(-0.25, 0.55)], st);
        }
        Icon::ChevronDown => {
            painter.line_segment([pt(-0.55, -0.25), pt(0.0, 0.35)], st);
            painter.line_segment([pt(0.0, 0.35), pt(0.55, -0.25)], st);
        }
    }
}
