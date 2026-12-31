//! Crisp procedural vector icons painted directly via `egui::Painter`.
//! Avoids missing system glyph issues and keeps iconography razor-sharp at any DPI.

use egui::{Color32, Pos2, Rect, Stroke, StrokeKind};

pub fn app_icon() -> egui::IconData {
    eframe::icon_data::from_png_bytes(include_bytes!(
        "../../../assets/branding/app-icon-light.png"
    ))
    .expect("bundled Open3DScan icon must be valid PNG")
}

pub fn brand_texture(ctx: &egui::Context) -> egui::TextureHandle {
    let icon = app_icon();
    let image = egui::ColorImage::from_rgba_unmultiplied(
        [icon.width as usize, icon.height as usize],
        &icon.rgba,
    );
    ctx.load_texture("Open3DScan", image, egui::TextureOptions::LINEAR)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Icon {
    // Brand & workflow
    Scan,
    Edit,
    Align,
    Mesh,
    SmoothFusion,
    SolidCopy,
    Texture,
    Metrology,
    Export,
    // Scene & actions
    BodySelect,
    CloudPoints,
    Trim,
    Axes,
    Filter,
    ReadOnly,
    MergeClouds,
    DatumPlane,
    Cylinder,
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
    PaintRegion,
    Grid,
    Markers,
    LaserLines,
    Follow,
    Reset,
    Undo,
    Redo,
    ChevronRight,
    ChevronDown,
    Settings,
}

#[test]
fn ui114_fusion_and_copy_have_distinct_glyphs() {
    let draw = |icon| {
        let mut out = egui::Context::default().run_ui(Default::default(), |ui| {
            let rect = Rect::from_min_size(Pos2::ZERO, egui::Vec2::splat(21.));
            paint_icon(ui.painter(), rect, icon, Color32::WHITE);
        });
        out.textures_delta.clear();
        assert!(!out.shapes.is_empty());
        out.shapes
    };
    let fusion = draw(Icon::SmoothFusion);
    let copy = draw(Icon::SolidCopy);
    assert_ne!(fusion, draw(Icon::Grid));
    assert_ne!(copy, draw(Icon::Mesh));
    assert_ne!(fusion, copy);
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
        Icon::SmoothFusion => {
            // Irregular samples above a continuous, smoothed profile.
            for (x, y) in [
                (-0.88, -0.22),
                (-0.44, -0.75),
                (0., -0.48),
                (0.44, -0.22),
                (0.88, -0.57),
            ] {
                painter.circle_filled(pt(x, y), sw * 0.72, color);
            }
            painter.add(egui::epaint::CubicBezierShape::from_points_stroke(
                [
                    pt(-0.94, 0.55),
                    pt(-0.3, -0.6),
                    pt(0.3, 1.4),
                    pt(0.94, 0.25),
                ],
                false,
                Color32::TRANSPARENT,
                st,
            ));
        }
        Icon::SolidCopy => {
            // A closed block with a second silhouette behind it.
            painter.add(egui::Shape::line(
                vec![
                    pt(-0.9, 0.42),
                    pt(-0.9, -0.55),
                    pt(-0.18, -0.92),
                    pt(0.45, -0.63),
                ],
                st,
            ));
            painter.add(egui::Shape::closed_line(
                vec![
                    pt(-0.46, -0.2),
                    pt(0.2, -0.51),
                    pt(0.86, -0.2),
                    pt(0.86, 0.55),
                    pt(0.2, 0.9),
                    pt(-0.46, 0.55),
                ],
                st,
            ));
            painter.add(egui::Shape::line(
                vec![pt(-0.46, -0.2), pt(0.2, 0.12), pt(0.86, -0.2)],
                st,
            ));
            painter.line_segment([pt(0.2, 0.12), pt(0.2, 0.9)], st);
        }
        Icon::DatumPlane => {
            painter.add(egui::Shape::closed_line(vec![pt(-0.95, 0.55), pt(-0.4, -0.55),
                pt(0.95, -0.55), pt(0.4, 0.55)], st));
        }
        Icon::Cylinder => {
            for y in [-0.6, 0.6] {
                painter.add(egui::Shape::closed_line((0..20).map(|i| {
                    let a = std::f32::consts::TAU * i as f32 / 20.;
                    pt(0.7 * a.cos(), y + 0.3 * a.sin())
                }).collect(), st));
            }
            for x in [-0.7, 0.7] {
                painter.line_segment([pt(x, -0.6), pt(x, 0.6)], st);
            }
        }
        Icon::Trim => {
            for k in [-1.,1.] {
                painter.circle_stroke(pt(-0.57,0.5*k), r*0.29, st);
                painter.line_segment([pt(-0.35,0.31*k),pt(0.9,-0.65*k)],st);
            }
        }
        Icon::Axes => {
            for (x,y) in [(0.,-0.95),(-0.85,0.65),(0.85,0.4)] {
                painter.line_segment([c,pt(x,y)],st);
                painter.circle_filled(pt(x,y),r*0.16,color);
            }
        }
        Icon::Filter => {
            painter.add(egui::Shape::closed_line(vec![pt(-0.9,-0.75),pt(0.9,-0.75),pt(0.18,0.1),pt(0.18,0.7),pt(-0.18,0.9),pt(-0.18,0.1)],st));
        }
        Icon::ReadOnly => {
            painter.rect_stroke(Rect::from_min_max(pt(-0.68,-0.12),pt(0.68,0.86)),2.,st,egui::StrokeKind::Inside);
            painter.add(egui::Shape::line(vec![pt(-0.4,-0.15),pt(-0.4,-0.62),pt(-0.23,-0.84),pt(0.23,-0.84),pt(0.4,-0.62),pt(0.4,-0.15)],st));
        }
        Icon::MergeClouds => {
            for k in [-1.,1.] {
                painter.circle_stroke(pt(0.35*k,0.),r*0.62,st);
                for y in [-0.2,0.2] { painter.circle_filled(pt(0.54*k,y),r*0.11,color); }
            }
        }
        Icon::BodySelect => {
            let chain = [pt(-0.82, 0.35), pt(-0.32, -0.5), pt(0.23, 0.42), pt(0.8, -0.26)];
            for pair in chain.windows(2) {
                painter.line_segment([pair[0], pair[1]], st);
            }
            for p in chain {
                painter.circle_filled(p, r * 0.19, color);
            }
        }
        Icon::CloudPoints => {
            for (x, y) in [(-0.8, 0.), (-0.5, -0.55), (0., -0.85), (0.62, -0.53),
                (-0.15, -0.08), (0.79, 0.1), (0.3, 0.34), (-0.6, 0.59), (0., 0.86)] {
                painter.circle_filled(pt(x, y), r * 0.16, color);
            }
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
        Icon::Settings => {
            // Gear: 8-tooth silhouette + hub
            let teeth = 8;
            let outer = r * 0.88;
            let inner = r * 0.60;
            let mut outline = Vec::with_capacity(teeth * 2 + 1);
            for i in 0..=teeth * 2 {
                let a = (i as f32) * std::f32::consts::TAU / (teeth as f32 * 2.0);
                let rad = if i % 2 == 0 { outer } else { inner };
                outline.push(Pos2::new(c.x + a.cos() * rad, c.y + a.sin() * rad));
            }
            painter.add(egui::Shape::line(outline, st));
            painter.circle_stroke(c, r * 0.24, st);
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
        Icon::PaintRegion => {
            painter.line_segment([pt(-0.15, 0.15), pt(0.75, -0.75)], Stroke::new(r * 0.38, color));
            painter.circle_filled(pt(-0.45, 0.45), r * 0.32, color);
            painter.line_segment([pt(-0.86, 0.76), pt(0.62, 0.76)], st);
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
