//! Neutral Dark Studio theme for CrealityRaptorReverse.
//! Layered slate/graphite surfaces, hairline borders, high-contrast typography,
//! and electric-cyan accents tuned for 3D point clouds and metrology views.

use egui::{Color32, CornerRadius, FontFamily, FontId, Shadow, Stroke, Style, TextStyle, Visuals};

// Surface elevation ladder (darkest -> lightest)
pub const CANVAS_BG: Color32 = Color32::from_rgb(10, 12, 17);
pub const PANEL_BG: Color32 = Color32::from_rgb(17, 20, 27);
pub const CARD_BG: Color32 = Color32::from_rgb(23, 27, 36);
pub const SURFACE_BG: Color32 = Color32::from_rgb(31, 37, 49);
pub const SURFACE_HOVER: Color32 = Color32::from_rgb(40, 48, 64);
pub const WELL_BG: Color32 = Color32::from_rgb(13, 16, 22);

// Borders
pub const BORDER_SUBTLE: Color32 = Color32::from_rgb(36, 43, 56);
pub const BORDER_CRISP: Color32 = Color32::from_rgb(52, 62, 82);

// Typography hierarchy
pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(234, 239, 247);
pub const TEXT_SECONDARY: Color32 = Color32::from_rgb(180, 192, 211);
pub const TEXT_MUTED: Color32 = Color32::from_rgb(126, 139, 163);
pub const TEXT_DISABLED: Color32 = Color32::from_rgb(79, 90, 110);

// Accents & semantic status
pub const ACCENT_CYAN: Color32 = Color32::from_rgb(56, 189, 248);
pub const ACCENT_SOLID: Color32 = Color32::from_rgb(14, 165, 233);
pub const ACCENT_ACTIVE_BG: Color32 = Color32::from_rgb(21, 56, 82);

pub const STATUS_GREEN: Color32 = Color32::from_rgb(34, 197, 94);
pub const STATUS_YELLOW: Color32 = Color32::from_rgb(245, 158, 11);
pub const STATUS_RED: Color32 = Color32::from_rgb(239, 68, 68);
pub const STATUS_BLUE: Color32 = Color32::from_rgb(59, 130, 246);

/// Map working distance (mm) to CrealityScan HUD color: Red (too near), Green (optimal),
/// Blue (too far). `optimal_mm` is the device's `[min, max]` optimal range — the same
/// `ScannerCapabilities::working_distance_mm` bounds the backend telemetry and the distance
/// HUD derive from (defaults mirror the canonical `scan_slam::distance` constants).
pub fn distance_color(distance_mm: f32, optimal_mm: [f32; 2]) -> Color32 {
    if distance_mm < optimal_mm[0] {
        STATUS_RED
    } else if distance_mm <= optimal_mm[1] {
        STATUS_GREEN
    } else {
        STATUS_BLUE
    }
}

pub fn apply_studio_theme(ctx: &egui::Context) {
    let mut style = Style::default();
    let mut visuals = Visuals::dark();

    visuals.panel_fill = PANEL_BG;
    visuals.window_fill = CARD_BG;
    visuals.extreme_bg_color = WELL_BG;
    visuals.faint_bg_color = Color32::from_rgb(20, 24, 32);
    visuals.override_text_color = Some(TEXT_PRIMARY);
    visuals.window_corner_radius = CornerRadius::same(8);
    visuals.window_stroke = Stroke::new(1.0, BORDER_CRISP);
    visuals.window_shadow = Shadow {
        offset: [0, 8],
        blur: 24,
        spread: 0,
        color: Color32::from_rgba_unmultiplied(0, 0, 0, 150),
    };
    visuals.popup_shadow = Shadow {
        offset: [0, 4],
        blur: 14,
        spread: 0,
        color: Color32::from_rgba_unmultiplied(0, 0, 0, 130),
    };

    visuals.widgets.noninteractive.bg_fill = CARD_BG;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT_PRIMARY);
    visuals.widgets.noninteractive.corner_radius = CornerRadius::same(5);

    visuals.widgets.inactive.bg_fill = SURFACE_BG;
    visuals.widgets.inactive.weak_bg_fill = SURFACE_BG;
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0, BORDER_SUBTLE);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT_PRIMARY);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(5);

    visuals.widgets.hovered.bg_fill = SURFACE_HOVER;
    visuals.widgets.hovered.weak_bg_fill = SURFACE_HOVER;
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0, BORDER_CRISP);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(5);

    visuals.widgets.active.bg_fill = ACCENT_ACTIVE_BG;
    visuals.widgets.active.weak_bg_fill = ACCENT_ACTIVE_BG;
    visuals.widgets.active.bg_stroke = Stroke::new(1.0, ACCENT_CYAN);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);
    visuals.widgets.active.corner_radius = CornerRadius::same(5);

    visuals.selection.bg_fill = Color32::from_rgba_unmultiplied(56, 189, 248, 42);
    visuals.selection.stroke = Stroke::new(1.0, ACCENT_CYAN);

    visuals.slider_trailing_fill = true;

    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(7.0, 6.0);
    style.spacing.button_padding = egui::vec2(9.0, 4.5);
    style.spacing.slider_width = 200.0;
    style.spacing.interact_size.y = 24.0;
    style.spacing.scroll.bar_width = 6.0;
    style.spacing.scroll.floating = true;

    style.text_styles.insert(
        TextStyle::Heading,
        FontId::new(14.5, FontFamily::Proportional),
    );
    style
        .text_styles
        .insert(TextStyle::Body, FontId::new(12.5, FontFamily::Proportional));
    style.text_styles.insert(
        TextStyle::Button,
        FontId::new(12.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        TextStyle::Small,
        FontId::new(11.0, FontFamily::Proportional),
    );
    style.text_styles.insert(
        TextStyle::Monospace,
        FontId::new(11.5, FontFamily::Monospace),
    );

    ctx.set_style_of(egui::Theme::Dark, style);
    ctx.set_theme(egui::Theme::Dark);
}
