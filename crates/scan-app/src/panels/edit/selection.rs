//! Point & clickable 3D Marker selection card for the Edit stage.

use egui::RichText;
use scan_api::{EditCmd, SceneNodeId, UiCommand};

use crate::interaction::SinglePickMode;
use crate::panels::PanelCtx;
use crate::theme::{STATUS_RED, TEXT_MUTED};
use crate::ui_kit::{card, danger_button, format_count, secondary_button, section_title};

pub fn ui_selection_card(
    ui: &mut egui::Ui,
    ctx: &mut PanelCtx<'_>,
    target_id: Option<SceneNodeId>,
) {
    card(ui, |ui| {
        ui.horizontal(|ui| {
            section_title(ui, "Point & Marker Selection");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let col = if ctx.selected_points > 0 {
                    STATUS_RED
                } else {
                    TEXT_MUTED
                };
                ui.label(
                    RichText::new(format!("{} selected", format_count(ctx.selected_points)))
                        .monospace()
                        .size(11.0)
                        .strong()
                        .color(col),
                );
            });
        });
        ui.label(
            RichText::new("Pick Box, Lasso, or Brush in the viewport toolbar. Toggle + Add / New; hold Shift to deselect; press Delete to remove.")
                .size(11.0)
                .color(TEXT_MUTED),
        );
        ui.add_space(5.0);
        ui.columns(2, |cols| {
            if secondary_button(&mut cols[0], "Invert", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::InvertSelection { target }));
            }
            if secondary_button(&mut cols[1], "Clear", ctx.selected_points > 0).clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::ClearSelection { target }));
            }
        });
        ui.add_space(4.0);
        if danger_button(
            ui,
            &format!("Delete Selected ({})", format_count(ctx.selected_points)),
            ctx.selected_points > 0,
        )
        .clicked()
        {
            ctx.commands
                .push(UiCommand::Edit(EditCmd::DeleteSelectedPoints));
        }

        ui.add_space(8.0);
        ui.separator();
        ui.add_space(4.0);

        let marker_pick_active = ctx.interaction.single_pick_mode == SinglePickMode::SelectMarkers;
        let sel_m_count = ctx.interaction.selected_markers.len();
        ui.horizontal(|ui| {
            ui.label(RichText::new("3D Markers").strong().size(11.5));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new(format!("{sel_m_count} selected"))
                        .monospace()
                        .size(10.5)
                        .color(if sel_m_count > 0 {
                            STATUS_RED
                        } else {
                            TEXT_MUTED
                        }),
                );
            });
        });
        let pick_label = if marker_pick_active {
            "Stop Marker Selection (Esc)"
        } else {
            "Click Markers to Select"
        };
        if ui
            .add_enabled(
                target_id.is_some(),
                egui::Button::new(RichText::new(pick_label).size(11.5))
                    .selected(marker_pick_active)
                    .min_size(egui::vec2(ui.available_width(), 26.0)),
            )
            .clicked()
        {
            ctx.interaction.single_pick_mode = if marker_pick_active {
                SinglePickMode::None
            } else {
                SinglePickMode::SelectMarkers
            };
        }
        if sel_m_count > 0 {
            ui.add_space(4.0);
            ui.columns(2, |cols| {
                if secondary_button(&mut cols[0], "Clear", true).clicked() {
                    ctx.interaction.selected_markers.clear();
                }
                if danger_button(&mut cols[1], &format!("Delete ({sel_m_count})"), true).clicked()
                    && let Some(target) = target_id
                {
                    let indices = std::mem::take(&mut ctx.interaction.selected_markers);
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::DeleteMarkers { target, indices }));
                }
            });
        }
    });
}
