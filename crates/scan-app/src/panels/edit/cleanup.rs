//! Noise & Island Cleanup tool: Statistical Outlier Filter, Isolated Components,
//! and Low-Quality Point removal with optional Live Preview highlighting.

use std::time::Instant;

use egui::RichText;
use scan_api::{EditCmd, SceneNodeId, UiCommand};

use crate::panels::PanelCtx;
use crate::theme::{STATUS_RED, TEXT_MUTED};
use crate::ui_kit::{
    card, format_count, labeled_slider, secondary_button, section_title, segmented_pills,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CleanupPreviewMode {
    Outliers,
    Islands,
    Quality,
    All,
}

pub struct CleanupTool {
    outlier_std_ratio: f32,
    isolated_min_ratio: f32,
    min_quality: f32,
    live_preview: bool,
    preview_mode: CleanupPreviewMode,
    preview_dirty: bool,
    last_preview_sent: Option<Instant>,
    last_target: Option<SceneNodeId>,
}

impl Default for CleanupTool {
    fn default() -> Self {
        Self {
            outlier_std_ratio: 2.0,
            isolated_min_ratio: 0.05,
            min_quality: 0.20,
            live_preview: false,
            preview_mode: CleanupPreviewMode::Outliers,
            preview_dirty: false,
            last_preview_sent: None,
            last_target: None,
        }
    }
}

impl CleanupTool {
    fn emit_preview(&mut self, target: SceneNodeId, commands: &mut Vec<UiCommand>) {
        let (std_ratio, min_island_ratio, min_quality) = match self.preview_mode {
            CleanupPreviewMode::Outliers => (Some(self.outlier_std_ratio), None, None),
            CleanupPreviewMode::Islands => (None, Some(self.isolated_min_ratio), None),
            CleanupPreviewMode::Quality => (None, None, Some(self.min_quality)),
            CleanupPreviewMode::All => (
                Some(self.outlier_std_ratio),
                Some(self.isolated_min_ratio),
                Some(self.min_quality),
            ),
        };
        commands.push(UiCommand::Edit(EditCmd::PreviewCleanup {
            target,
            std_ratio,
            min_island_ratio,
            min_quality,
        }));
        self.preview_dirty = false;
        self.last_preview_sent = Some(Instant::now());
    }

    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        target_id: Option<SceneNodeId>,
    ) {
        if self.last_target != target_id {
            self.last_target = target_id;
            if self.live_preview {
                self.preview_dirty = true;
            }
        }

        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Noise & Island Cleanup");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .checkbox(&mut self.live_preview, "Live Preview")
                        .on_hover_text(
                            "Highlight points that would be deleted in red inside the 3D viewport",
                        )
                        .changed()
                    {
                        if let Some(target) = target_id {
                            if self.live_preview {
                                self.emit_preview(target, ctx.commands);
                            } else {
                                ctx.commands
                                    .push(UiCommand::Edit(EditCmd::ClearSelection { target }));
                            }
                        }
                    }
                });
            });

            if self.live_preview {
                ui.add_space(3.0);
                let modes = [
                    (CleanupPreviewMode::Outliers, "Outliers"),
                    (CleanupPreviewMode::Islands, "Islands"),
                    (CleanupPreviewMode::Quality, "Quality"),
                    (CleanupPreviewMode::All, "All"),
                ];
                if let Some(m) = segmented_pills(ui, self.preview_mode, &modes) {
                    self.preview_mode = m;
                    self.preview_dirty = true;
                }
                ui.add_space(2.0);
                if ctx.selected_points > 0 {
                    ui.label(
                        RichText::new(format!(
                            "Preview: {} pts highlighted for removal",
                            format_count(ctx.selected_points)
                        ))
                        .size(10.5)
                        .color(STATUS_RED),
                    );
                } else {
                    ui.label(
                        RichText::new("Preview: 0 pts would be removed")
                            .size(10.5)
                            .color(TEXT_MUTED),
                    );
                }
            }

            ui.add_space(5.0);

            if labeled_slider(
                ui,
                "Outlier Std Ratio",
                &mut self.outlier_std_ratio,
                0.5..=5.0,
                |v| format!("{v:.2} σ"),
            ) && self.live_preview
            {
                if self.preview_mode != CleanupPreviewMode::All {
                    self.preview_mode = CleanupPreviewMode::Outliers;
                }
                self.preview_dirty = true;
            }
            if secondary_button(ui, "Remove Statistical Outliers", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands.push(UiCommand::Edit(EditCmd::RemoveOutliers {
                    target,
                    std_ratio: self.outlier_std_ratio,
                }));
                if self.live_preview {
                    self.preview_dirty = true;
                }
            }

            ui.add_space(8.0);
            if labeled_slider(
                ui,
                "Min Island Ratio",
                &mut self.isolated_min_ratio,
                0.01..=0.50,
                |v| format!("{:.0}%", v * 100.0),
            ) && self.live_preview
            {
                if self.preview_mode != CleanupPreviewMode::All {
                    self.preview_mode = CleanupPreviewMode::Islands;
                }
                self.preview_dirty = true;
            }
            if secondary_button(ui, "Remove Isolated Islands", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::RemoveIsolatedComponents {
                        target,
                        min_ratio: self.isolated_min_ratio,
                    }));
                if self.live_preview {
                    self.preview_dirty = true;
                }
            }

            ui.add_space(8.0);
            if labeled_slider(
                ui,
                "Min Scan Quality",
                &mut self.min_quality,
                0.05..=0.95,
                |v| format!("{:.0}%", v * 100.0),
            ) && self.live_preview
            {
                if self.preview_mode != CleanupPreviewMode::All {
                    self.preview_mode = CleanupPreviewMode::Quality;
                }
                self.preview_dirty = true;
            }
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
                if self.live_preview {
                    self.preview_dirty = true;
                }
            }

            if self.live_preview
                && self.preview_dirty
                && let Some(target) = target_id
            {
                let due = self
                    .last_preview_sent
                    .is_none_or(|t| t.elapsed().as_millis() >= 120);
                if due {
                    self.emit_preview(target, ctx.commands);
                } else {
                    ui.ctx()
                        .request_repaint_after(std::time::Duration::from_millis(60));
                }
            }
        });
    }
}
