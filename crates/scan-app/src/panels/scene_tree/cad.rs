//! Shared geometry for CAD history rows. A status is a hint, never a command.
use super::{
    ACCENT_CYAN, Icon, STATUS_GREEN, STATUS_RED, STATUS_YELLOW, TEXT_DISABLED, TEXT_PRIMARY,
};
use egui::{Response, Ui};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Status {
    Current,
    Review,
    Invalid,
    Off,
    Locked,
}
impl Status {
    pub(super) fn label(self, de: bool) -> &'static str {
        let labels = match self {
            Self::Current => ["Aktuell", "Current"],
            Self::Review => ["Prüfen / neu berechnen", "Review / recompute"],
            Self::Invalid => ["Rezept ungültig", "Invalid recipe"],
            Self::Off => ["Unterdrückt", "Suppressed"],
            Self::Locked => ["Schreibgeschützt", "Read-only"],
        };
        labels[usize::from(!de)]
    }
    pub(super) fn draw(self, ui: &Ui, rect: egui::Rect) {
        let p = ui.painter();
        let at = rect.right_bottom() - egui::vec2(2., 2.);
        let color = match self {
            Self::Current => STATUS_GREEN,
            Self::Review => STATUS_YELLOW,
            Self::Off => TEXT_DISABLED,
            Self::Invalid => STATUS_RED,
            Self::Locked => {
                crate::icons::paint_icon(p, rect, Icon::ReadOnly, TEXT_DISABLED);
                return;
            }
        };
        p.circle_filled(at, 3.8, ui.visuals().panel_fill);
        p.circle_filled(at, 2.7, color);
    }
}

pub(crate) fn group(
    ui: &mut Ui,
    salt: impl std::hash::Hash + std::fmt::Debug,
    icon: Icon,
    title: &str,
    open: bool,
    body: impl FnOnce(&mut Ui),
) -> Response {
    let id = ui.make_persistent_id(salt);
    let state =
        egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open);
    let mut response = None;
    let mut header = state.show_header(ui, |ui| {
        super::type_badge(ui, icon, ACCENT_CYAN);
        response = Some(
            ui.add(
                egui::Label::new(egui::RichText::new(title).size(12.))
                    .truncate()
                    .sense(egui::Sense::click()),
            )
            .on_hover_text(title),
        );
    });
    let response = response.expect("header always rendered");
    if response.clicked() {
        header.toggle();
    }
    header.body(body);
    response
}

pub(crate) fn edit_action(response: &Response, label: &str) -> bool {
    let mut open = response.clicked();
    if response.enabled() {
        response.context_menu(|ui| {
            if ui.button(label).clicked() {
                open = true;
                ui.close();
            }
        });
    }
    open
}

pub(crate) fn row(
    ui: &mut Ui,
    icon: Icon,
    label: &str,
    status: Status,
    enabled: bool,
    de: bool,
) -> Response {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 5.;
        let (rect, hint) = ui.allocate_exact_size(egui::Vec2::splat(17.), egui::Sense::hover());
        let color = match status {
            Status::Off | Status::Locked => TEXT_DISABLED,
            Status::Review => STATUS_YELLOW,
            Status::Invalid => STATUS_RED,
            Status::Current => ACCENT_CYAN,
        };
        if status != Status::Locked {
            crate::icons::paint_icon(ui.painter(), rect, icon, color);
        }
        status.draw(ui, rect);
        hint.on_hover_text(status.label(de));
        let text = egui::RichText::new(label)
            .size(11.5)
            .color(if status == Status::Current {
                TEXT_PRIMARY
            } else {
                color
            });
        let sense = if status == Status::Locked {
            egui::Sense::hover()
        } else {
            egui::Sense::click()
        };
        ui.add_enabled(enabled, egui::Label::new(text).truncate().sense(sense))
            .on_hover_text(label)
    })
    .inner
}
