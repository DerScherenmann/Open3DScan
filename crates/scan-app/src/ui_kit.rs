//! Reusable Neutral Dark Studio UI primitives built on `egui`.

pub mod fields;

use egui::{
    Color32, CornerRadius, Frame, Margin, Rect, Response, RichText, Sense, Stroke, StrokeKind, Ui,
    Vec2,
};

use crate::icons::{Icon, paint_icon};
use crate::theme::{
    ACCENT_ACTIVE_BG, ACCENT_CYAN, ACCENT_SOLID, BORDER_CRISP, BORDER_SUBTLE, CARD_BG, STATUS_RED,
    SURFACE_BG, SURFACE_HOVER, TEXT_DISABLED, TEXT_MUTED, TEXT_PRIMARY, TEXT_SECONDARY, WELL_BG,
};

/// Compact human-readable formatter for large point/triangle counts (e.g. `124.5k`, `1.24M`).
pub fn format_count(n: usize) -> String {
    if n >= 1_000_000 {
        format!("{:.2}M", n as f64 / 1_000_000.0)
    } else if n >= 10_000 {
        format!("{:.1}k", n as f64 / 1_000.0)
    } else if n >= 1_000 {
        format!("{:.2}k", n as f64 / 1_000.0)
    } else {
        format!("{n}")
    }
}

/// Elevated dark card with subtle hairline border and comfortable inner padding.
pub fn card(ui: &mut Ui, add_contents: impl FnOnce(&mut Ui)) {
    Frame::new()
        .fill(CARD_BG)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add_contents(ui);
        });
}

/// Collapsible card for secondary / advanced workflow tools.
pub fn collapsible_card(
    ui: &mut Ui,
    id_salt: &str,
    title: &str,
    default_open: bool,
    add_contents: impl FnOnce(&mut Ui),
) {
    let id = ui.make_persistent_id(id_salt);
    let mut open = ui.ctx().data_mut(|d| *d.get_temp_mut_or(id, default_open));

    Frame::new()
        .fill(CARD_BG)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::same(10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let (hdr_rect, resp) =
                ui.allocate_exact_size(Vec2::new(ui.available_width(), 18.0), Sense::click());
            if resp.clicked() {
                open = !open;
                ui.ctx().data_mut(|d| d.insert_temp(id, open));
            }
            let chevron_rect = Rect::from_min_size(hdr_rect.min, Vec2::splat(16.0));
            let col = if resp.hovered() {
                TEXT_PRIMARY
            } else {
                TEXT_MUTED
            };
            paint_icon(
                ui.painter(),
                chevron_rect,
                if open {
                    Icon::ChevronDown
                } else {
                    Icon::ChevronRight
                },
                col,
            );
            ui.painter().text(
                egui::pos2(hdr_rect.left() + 20.0, hdr_rect.center().y),
                egui::Align2::LEFT_CENTER,
                title.to_uppercase(),
                egui::FontId::proportional(10.5),
                col,
            );

            if open {
                ui.add_space(6.0);
                add_contents(ui);
            }
        });
}

/// Floating translucent glass panel used for overlays inside the 3D viewport.
pub fn glass_frame() -> Frame {
    Frame::new()
        .fill(Color32::from_rgba_unmultiplied(15, 18, 24, 232))
        .stroke(Stroke::new(1.0, BORDER_CRISP))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(10, 6))
}

/// Clean uppercase tracked section title.
pub fn section_title(ui: &mut Ui, title: &str) {
    ui.label(
        RichText::new(title.to_uppercase())
            .size(10.5)
            .strong()
            .color(TEXT_MUTED),
    );
}

/// Section title with a small leading vector icon.
pub fn section_title_with_icon(ui: &mut Ui, icon: Icon, title: &str) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 5.0;
        let (r, _) = ui.allocate_exact_size(Vec2::splat(13.0), Sense::hover());
        paint_icon(ui.painter(), r, icon, ACCENT_CYAN);
        section_title(ui, title);
    });
}

/// High-contrast electric-cyan primary CTA button with hover & press visual feedback.
pub fn primary_button(ui: &mut Ui, label: &str, enabled: bool) -> Response {
    let resp = ui
        .scope(|ui| {
            let w = &mut ui.visuals_mut().widgets;
            if enabled {
                w.inactive.weak_bg_fill = ACCENT_SOLID;
                w.inactive.bg_stroke = Stroke::new(1.0, ACCENT_CYAN);
                w.hovered.weak_bg_fill = Color32::from_rgb(20, 152, 212);
                w.hovered.bg_stroke = Stroke::new(1.2, Color32::from_rgb(125, 211, 252));
                w.active.weak_bg_fill = Color32::from_rgb(10, 108, 158);
                w.active.bg_stroke = Stroke::new(1.5, Color32::WHITE);
            } else {
                w.inactive.weak_bg_fill = Color32::from_rgb(27, 33, 44);
                w.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
            }
            let text_col = if enabled {
                Color32::WHITE
            } else {
                TEXT_DISABLED
            };
            ui.add_enabled(
                enabled,
                egui::Button::new(RichText::new(label).strong().size(12.2).color(text_col))
                    .corner_radius(CornerRadius::same(5))
                    .min_size(Vec2::new(ui.available_width(), 29.0)),
            )
        })
        .inner;
    if enabled {
        resp.on_hover_cursor(egui::CursorIcon::PointingHand)
    } else {
        resp
    }
}

/// Full-width secondary action button with crisp hover & press visual feedback.
pub fn secondary_button(ui: &mut Ui, label: &str, enabled: bool) -> Response {
    let resp = ui
        .scope(|ui| {
            let w = &mut ui.visuals_mut().widgets;
            w.inactive.weak_bg_fill = SURFACE_BG;
            w.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
            w.hovered.weak_bg_fill = Color32::from_rgb(38, 46, 61);
            w.hovered.bg_stroke = Stroke::new(1.0, ACCENT_CYAN);
            w.active.weak_bg_fill = Color32::from_rgb(22, 30, 42);
            w.active.bg_stroke = Stroke::new(1.2, ACCENT_CYAN);
            let text_col = if enabled { TEXT_PRIMARY } else { TEXT_DISABLED };
            ui.add_enabled(
                enabled,
                egui::Button::new(RichText::new(label).size(12.0).color(text_col))
                    .corner_radius(CornerRadius::same(5))
                    .min_size(Vec2::new(ui.available_width(), 27.0)),
            )
        })
        .inner;
    if enabled {
        resp.on_hover_cursor(egui::CursorIcon::PointingHand)
    } else {
        resp
    }
}

/// Destructive / Stop action button with muted crimson tint and hover/press feedback.
pub fn danger_button(ui: &mut Ui, label: &str, enabled: bool) -> Response {
    let resp = ui
        .scope(|ui| {
            let w = &mut ui.visuals_mut().widgets;
            if enabled {
                w.inactive.weak_bg_fill = Color32::from_rgba_unmultiplied(239, 68, 68, 38);
                w.inactive.bg_stroke = Stroke::new(1.0, STATUS_RED);
                w.hovered.weak_bg_fill = Color32::from_rgba_unmultiplied(239, 68, 68, 72);
                w.hovered.bg_stroke = Stroke::new(1.2, Color32::from_rgb(252, 165, 165));
                w.active.weak_bg_fill = Color32::from_rgba_unmultiplied(185, 28, 28, 120);
                w.active.bg_stroke = Stroke::new(1.5, Color32::WHITE);
            } else {
                w.inactive.weak_bg_fill = SURFACE_BG;
                w.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
            }
            let text_col = if enabled {
                Color32::from_rgb(252, 165, 165)
            } else {
                TEXT_DISABLED
            };
            ui.add_enabled(
                enabled,
                egui::Button::new(RichText::new(label).strong().size(12.0).color(text_col))
                    .corner_radius(CornerRadius::same(5))
                    .min_size(Vec2::new(0.0, 28.0)),
            )
        })
        .inner;
    if enabled {
        resp.on_hover_cursor(egui::CursorIcon::PointingHand)
    } else {
        resp
    }
}

/// Compact square vector icon button with subtle hover fill.
pub fn icon_button(ui: &mut Ui, icon: Icon, color: Color32, tooltip: &str) -> Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(20.0), Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, 4.0, SURFACE_HOVER);
    }
    let ic = if resp.hovered() {
        Color32::WHITE
    } else {
        color
    };
    paint_icon(ui.painter(), rect.shrink(3.0), icon, ic);
    resp.on_hover_text(tooltip)
}

/// Toggleable pill button with leading vector icon (used in header & viewport bar).
pub fn icon_toggle_button(
    ui: &mut Ui,
    icon: Icon,
    label: &str,
    active: bool,
    accent: Color32,
) -> Response {
    let text_galley = ui.painter().layout_no_wrap(
        label.to_string(),
        egui::FontId::proportional(11.5),
        if active {
            Color32::WHITE
        } else {
            TEXT_SECONDARY
        },
    );
    let width = if label.is_empty() {
        26.0
    } else {
        10.0 + 14.0 + 5.0 + text_galley.size().x + 8.0
    };
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 25.0), Sense::click());

    let fill = if active {
        Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 34)
    } else if resp.hovered() {
        SURFACE_HOVER
    } else {
        Color32::TRANSPARENT
    };
    let border = if active {
        Stroke::new(1.0, accent)
    } else if resp.hovered() {
        Stroke::new(1.0, BORDER_CRISP)
    } else {
        Stroke::new(1.0, BORDER_SUBTLE)
    };

    ui.painter().rect_filled(rect, 5.0, fill);
    ui.painter()
        .rect_stroke(rect, 5.0, border, StrokeKind::Inside);

    let icon_col = if active {
        accent
    } else if resp.hovered() {
        Color32::WHITE
    } else {
        TEXT_MUTED
    };
    let icon_rect = if label.is_empty() {
        Rect::from_center_size(rect.center(), Vec2::splat(13.0))
    } else {
        Rect::from_center_size(
            egui::pos2(rect.left() + 14.0, rect.center().y),
            Vec2::splat(13.0),
        )
    };
    paint_icon(ui.painter(), icon_rect, icon, icon_col);

    if !label.is_empty() {
        ui.painter().galley(
            egui::pos2(
                rect.left() + 25.0,
                rect.center().y - text_galley.size().y * 0.5,
            ),
            text_galley,
            if active {
                Color32::WHITE
            } else {
                TEXT_SECONDARY
            },
        );
    }

    resp
}

/// Tinted status pill with colored dot.
pub fn status_pill(ui: &mut Ui, text: &str, color: Color32) {
    let bg = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 26);
    let border = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 110);
    Frame::new()
        .fill(bg)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(12))
        .inner_margin(Margin::symmetric(8, 3))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                let (dot_rect, _) = ui.allocate_exact_size(Vec2::splat(8.0), Sense::hover());
                ui.painter().circle_filled(dot_rect.center(), 3.2, color);
                ui.label(RichText::new(text).size(11.2).strong().color(color));
            });
        });
}

/// Subtle target badge displaying the currently selected node for an inspector stage.
pub fn target_badge(ui: &mut Ui, label: &str, name: Option<&str>) {
    Frame::new()
        .fill(WELL_BG)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(RichText::new(label).size(11.0).color(TEXT_MUTED));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if let Some(n) = name {
                        ui.label(RichText::new(n).size(11.5).strong().color(ACCENT_CYAN));
                    } else {
                        ui.label(
                            RichText::new("None selected")
                                .size(11.5)
                                .italics()
                                .color(TEXT_DISABLED),
                        );
                    }
                });
            });
        });
}

/// Modern segmented pill control replacing clunky radio buttons.
pub fn segmented_pills<T: Copy + PartialEq>(
    ui: &mut Ui,
    current: T,
    options: &[(T, &str)],
) -> Option<T> {
    let mut clicked = None;
    Frame::new()
        .fill(WELL_BG)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::same(3))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = Vec2::new(3.0, 3.0);
                for &(val, label) in options {
                    let active = current == val;
                    let btn = egui::Button::new(RichText::new(label).size(11.5).color(if active {
                        Color32::WHITE
                    } else {
                        TEXT_MUTED
                    }))
                    .fill(if active {
                        ACCENT_ACTIVE_BG
                    } else {
                        Color32::TRANSPARENT
                    })
                    .stroke(if active {
                        Stroke::new(1.0, ACCENT_CYAN)
                    } else {
                        Stroke::NONE
                    })
                    .corner_radius(CornerRadius::same(4));
                    if ui.add(btn).clicked() {
                        clicked = Some(val);
                    }
                }
            });
        });
    clicked
}

/// Compact metric tile with tiny muted caption and bold monospace value.
pub fn metric_tile(ui: &mut Ui, label: &str, value: &str) {
    metric_tile_colored(ui, label, value, TEXT_PRIMARY);
}

/// Compact metric tile with custom value color.
pub fn metric_tile_colored(ui: &mut Ui, label: &str, value: &str, value_color: Color32) {
    Frame::new()
        .fill(WELL_BG)
        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(label).size(9.5).strong().color(TEXT_MUTED));
            ui.label(
                RichText::new(value)
                    .monospace()
                    .size(13.5)
                    .strong()
                    .color(value_color),
            );
        });
}

/// Two-line clean slider: label on left, formatted monospace readout on right, full-width track below.
pub fn labeled_slider<Num: egui::emath::Numeric>(
    ui: &mut Ui,
    label: &str,
    value: &mut Num,
    range: std::ops::RangeInclusive<Num>,
    format_val: impl FnOnce(Num) -> String,
) -> bool {
    let value_text = format_val(*value);
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.8).color(TEXT_SECONDARY));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(value_text)
                    .monospace()
                    .size(11.5)
                    .strong()
                    .color(ACCENT_CYAN),
            );
        });
    });
    let w = ui.available_width();
    let old_width = std::mem::replace(&mut ui.spacing_mut().slider_width, w);
    let changed = ui
        .add(egui::Slider::new(value, range).show_value(false))
        .changed();
    ui.spacing_mut().slider_width = old_width;
    changed
}

pub fn labeled_slider_log<Num: egui::emath::Numeric>(
    ui: &mut Ui,
    label: &str,
    value: &mut Num,
    range: std::ops::RangeInclusive<Num>,
    format_val: impl FnOnce(Num) -> String,
) -> bool {
    let value_text = format_val(*value);
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.8).color(TEXT_SECONDARY));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(value_text)
                    .monospace()
                    .size(11.5)
                    .strong()
                    .color(ACCENT_CYAN),
            );
        });
    });
    let w = ui.available_width();
    ui.spacing_mut().slider_width = w;
    ui.add(
        egui::Slider::new(value, range)
            .logarithmic(true)
            .show_value(false),
    )
    .changed()
}

/// Discrete stepped slider with visible stop notches (e.g. 1/3-EV camera shutter / ISO stops).
pub fn labeled_stepped_slider(
    ui: &mut Ui,
    label: &str,
    index: &mut usize,
    max_index: usize,
    value_text: String,
) -> bool {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).size(11.8).color(TEXT_SECONDARY));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(value_text)
                    .monospace()
                    .size(11.5)
                    .strong()
                    .color(ACCENT_CYAN),
            );
        });
    });
    let w = ui.available_width();
    ui.spacing_mut().slider_width = w;
    let resp = ui.add(
        egui::Slider::new(index, 0..=max_index)
            .step_by(1.0)
            .show_value(false),
    );
    // Draw subtle tick notches for each discrete stop directly beneath the slider track.
    if max_index > 0 {
        let rect = resp.rect;
        let pad = 8.0_f32.min(rect.width() * 0.1);
        let x0 = rect.left() + pad;
        let span = (rect.width() - 2.0 * pad).max(1.0);
        let y_top = rect.bottom() - 2.0;
        let painter = ui.painter();
        for i in 0..=max_index {
            let t = i as f32 / max_index as f32;
            let x = x0 + t * span;
            let is_major = i % 3 == 0;
            let h = if is_major { 4.5 } else { 2.5 };
            let col = if i == *index {
                ACCENT_CYAN
            } else if is_major {
                TEXT_SECONDARY
            } else {
                BORDER_CRISP
            };
            painter.line_segment(
                [egui::pos2(x, y_top), egui::pos2(x, y_top + h)],
                Stroke::new(if is_major { 1.2 } else { 1.0 }, col),
            );
        }
        ui.add_space(4.0);
    }
    resp.changed()
}
