//! Noise & Island Cleanup tool: Statistical Outlier Filter & Isolated Components removal.

use scan_api::{EditCmd, SceneNodeId, UiCommand};

use crate::panels::PanelCtx;
use crate::ui_kit::{card, labeled_slider, secondary_button, section_title};

pub struct CleanupTool {
    outlier_std_ratio: f32,
    isolated_min_ratio: f32,
    min_quality: f32,
}

impl Default for CleanupTool {
    fn default() -> Self {
        Self {
            outlier_std_ratio: 2.0,
            isolated_min_ratio: 0.05,
            min_quality: 0.20,
        }
    }
}

impl CleanupTool {
    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        target_id: Option<SceneNodeId>,
    ) {
        card(ui, |ui| {
            section_title(ui, "Noise & Island Cleanup");
            ui.add_space(4.0);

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

            ui.add_space(8.0);
            labeled_slider(
                ui,
                "Min Scan Quality",
                &mut self.min_quality,
                0.05..=0.95,
                |v| format!("{:.0}%", v * 100.0),
            );
            if secondary_button(ui, "Remove Low-Quality Points", target_id.is_some())
                .on_hover_text(
                    "Remove points below the scan quality threshold (e.g. cyan low-coverage fringes or marker hole-fill plates)",
                )
                .clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::RemoveLowQualityPoints {
                        target,
                        min_quality: self.min_quality,
                    }));
            }
        });
    }
}
