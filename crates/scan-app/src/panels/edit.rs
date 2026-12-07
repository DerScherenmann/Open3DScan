//! Point-cloud cleanup inspector: active selection summary + Automated Cleanup
//! (Floor Cut, Statistical Outlier Filter, Isolated Components).

use egui::RichText;
use scan_api::{EditCmd, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::theme::{STATUS_RED, TEXT_MUTED};
use crate::ui_kit::{
    card, danger_button, format_count, labeled_slider, primary_button, secondary_button,
    section_title, target_badge,
};

pub struct EditPanel {
    floor_distance_mm: f32,
    outlier_std_ratio: f32,
    isolated_min_ratio: f32,
}

impl Default for EditPanel {
    fn default() -> Self {
        Self {
            floor_distance_mm: 2.5,
            outlier_std_ratio: 2.0,
            isolated_min_ratio: 0.05,
        }
    }
}

impl EditPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_cloud = ctx.snap.active_node.and_then(|id| {
            ctx.snap
                .scene
                .iter()
                .find(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
        });
        let target_id = active_cloud.map(|n| n.id);

        target_badge(ui, "Target Cloud", active_cloud.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        // Card 1: Interactive Selection Summary
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Point Selection");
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
                RichText::new("Pick Box, Lasso, or Brush in the viewport toolbar. Hold Shift to add; press Delete to remove.")
                    .size(11.2)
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
        });

        ui.add_space(8.0);

        // Card 2: Automated Cleanup
        card(ui, |ui| {
            section_title(ui, "Automated Cleanup");
            ui.add_space(4.0);

            labeled_slider(
                ui,
                "Floor Plane Tolerance",
                &mut self.floor_distance_mm,
                0.2..=20.0,
                |v| format!("{v:.1} mm"),
            );
            if primary_button(ui, "Auto Remove Floor", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands.push(UiCommand::Edit(EditCmd::AutoRemoveFloor {
                    target,
                    distance_mm: self.floor_distance_mm,
                }));
            }

            ui.add_space(8.0);
            labeled_slider(
                ui,
                "Outlier Std Ratio",
                &mut self.outlier_std_ratio,
                0.5..=5.0,
                |v| format!("{v:.2} σ"),
            );
            if secondary_button(ui, "Remove Statistical Outliers", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands.push(UiCommand::Edit(EditCmd::RemoveOutliers {
                    target,
                    std_ratio: self.outlier_std_ratio,
                }));
            }

            ui.add_space(8.0);
            labeled_slider(
                ui,
                "Min Island Ratio",
                &mut self.isolated_min_ratio,
                0.01..=0.50,
                |v| format!("{:.0}%", v * 100.0),
            );
            if secondary_button(ui, "Remove Isolated Islands", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::RemoveIsolatedComponents {
                        target,
                        min_ratio: self.isolated_min_ratio,
                    }));
            }
        });
    }
}
