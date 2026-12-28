//! Fixed scan actions. Reserve identical geometry for idle, hover and press.
use crate::icons::{Icon, paint_icon};
use egui::{Color32, Rect, Response, Sense, Stroke, StrokeKind, Ui, pos2, vec2};

#[derive(Clone, Copy, Debug, Hash)]
pub(super) enum Action {
    Start,
    Continue,
    Pause,
    Stop,
}

impl Action {
    pub(super) fn button(self, ui: &mut Ui, label: &str, enabled: bool) -> Response {
        let (icon, tint) = match self {
            Self::Start => (Icon::Play, Color32::from_rgb(66, 222, 164)),
            Self::Continue => (Icon::Play, Color32::from_rgb(94, 195, 255)),
            Self::Pause => (Icon::Pause, Color32::from_rgb(255, 195, 87)),
            Self::Stop => (Icon::Stop, Color32::from_rgb(255, 108, 126)),
        };
        ui.push_id(self, |ui| {
            if !enabled {
                ui.disable();
            }
            let width = ui.available_width();
            let ink = Color32::from_rgb(10, 23, 35);
            let mut font = egui::FontId::proportional(14.);
            let mut text = ui.painter().layout_no_wrap(label.into(), font.clone(), ink);
            if text.size().x + 38. > width {
                font.size = 12.;
                text = ui
                    .painter()
                    .layout(label.into(), font, ink, (width - 34.).max(1.));
            }
            let size = vec2(width, (text.size().y + 10.).max(42.));
            let (rect, response) = ui.allocate_exact_size(size, Sense::click());
            response.widget_info(|| {
                egui::WidgetInfo::labeled(egui::Role::Button, ui.is_enabled(), label)
            });
            let fill = if response.is_pointer_button_down_on() {
                tint.gamma_multiply(0.82)
            } else if response.hovered() {
                tint.lerp_to_gamma(Color32::WHITE, 0.16)
            } else {
                tint
            };
            let rim = if response.has_focus() {
                Color32::WHITE
            } else {
                Color32::from_white_alpha(64)
            };
            let painter = ui.painter();
            painter.rect(rect, 12, fill, Stroke::new(1., rim), StrokeKind::Inside);
            let left = rect.center().x - (text.size().x + 24.) * 0.5;
            let mark = Rect::from_center_size(pos2(left + 9., rect.center().y), vec2(18., 18.));
            paint_icon(painter, mark, icon, ink);
            painter.galley(
                pos2(left + 24., rect.center().y - text.size().y * 0.5),
                text,
                ink,
            );
            response.on_hover_cursor(egui::CursorIcon::PointingHand)
        })
        .inner
    }
}
