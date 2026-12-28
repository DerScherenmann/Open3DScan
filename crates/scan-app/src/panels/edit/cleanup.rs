//! One cleanup threshold at a time. Preview highlights use the cloud selection buffer.
use super::{EditCmd, PanelCtx, SceneNodeId, Tool, UiCommand, tr};
use crate::ui_kit::{fields, format_count};
use std::{
    ops::RangeInclusive,
    time::{Duration, Instant},
};

pub(super) const STD: RangeInclusive<f64> = 0.5..=5.0;
pub(super) const DENSITY: RangeInclusive<u8> = 3..=12;
pub(super) const ISLAND: RangeInclusive<f64> = 0.01..=0.50;
pub(super) const QUALITY: RangeInclusive<f64> = 0.05..=0.95;

struct Preview {
    epoch: u64,
    target: SceneNodeId,
    filter: Tool,
    threshold: f64,
    sent: Instant,
}

pub(super) struct CleanupTool {
    pub(super) density_cap: u8,
    pub(super) std_ratio: f64,
    pub(super) min_ratio: f64,
    pub(super) min_quality: f64,
    preview: Option<Preview>,
    preview_enabled: bool,
}
impl Default for CleanupTool {
    fn default() -> Self {
        Self {
            density_cap: 3,
            std_ratio: 2.,
            min_ratio: 0.05,
            min_quality: 0.20,
            preview: None,
            preview_enabled: true,
        }
    }
}

fn percent(v: f64) -> String {
    format!("{:.0}%", v * 100.)
}

impl CleanupTool {
    pub(super) fn has_preview(&self) -> bool {
        self.preview.is_some()
    }

    pub(super) fn release(&mut self) {
        self.preview = None;
        self.preview_enabled = true;
    }

    pub(super) fn pending_matches(
        &self,
        tool: Tool,
        target: SceneNodeId,
        epoch: u64,
    ) -> Option<EditCmd> {
        let threshold = match tool {
            Tool::Outliers => self.std_ratio,
            Tool::Quality => self.min_quality,
            Tool::Islands => self.min_ratio,
            _ => return None,
        };
        // Flush a pending slider change, even if the user disabled preview.
        if self.preview.as_ref().is_some_and(|p| {
            p.target == target && p.epoch == epoch && p.filter == tool && p.threshold == threshold
        }) {
            return None;
        }
        Some(Self::preview_command(target, tool, threshold))
    }

    fn preview_command(target: SceneNodeId, tool: Tool, threshold: f64) -> EditCmd {
        EditCmd::PreviewCleanup {
            target,
            std_ratio: (tool == Tool::Outliers).then_some(threshold as f32),
            min_island_ratio: (tool == Tool::Islands).then_some(threshold as f32),
            min_quality: (tool == Tool::Quality).then_some(threshold as f32),
        }
    }

    pub(super) fn cancel(&mut self, ctx: &mut PanelCtx<'_>) {
        self.preview_enabled = true;
        self.clear_preview(ctx);
    }

    fn clear_preview(&mut self, ctx: &mut PanelCtx<'_>) {
        if let Some(p) = self.preview.take()
            && p.epoch == ctx.snap.project_epoch
            && ctx.snap.scene.iter().any(|n| n.id == p.target)
        {
            // Cancel can coincide with a throttled refresh. Only the clear
            // should reach the worker, including when an older mask is visible.
            ctx.commands.retain(|cmd| {
                !matches!(cmd, UiCommand::Edit(EditCmd::PreviewCleanup { target, .. }) if *target == p.target)
            });
            ctx.commands.push(UiCommand::Edit(EditCmd::ClearSelection {
                target: p.target,
            }));
        }
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        target: SceneNodeId,
        tool: Tool,
        de: bool,
    ) {
        let threshold = match tool {
            Tool::Balance => {
                ui.strong(tr(de, "Bereich: ganze Messzeitleiste", "Scope: entire scan timeline"));
                if ctx.selected_points > 0 {
                    ui.label(tr(de, "Mit Punktauswahl gesperrt. Auswahl aufheben, um die ganze Zeitleiste auszugleichen.",
                        "Blocked with selected points. Clear the selection to balance the entire timeline."));
                    return;
                }
                let Some(t) = super::balance_timeline(ctx.snap) else {
                    ui.weak(tr(de, "Keine Messzeitleiste verfügbar.", "No scan timeline available."));
                    return;
                };
                ui.small(format!("{} {} / {} · {:.3} mm", tr(de, "Messstand", "Scan step"),
                    t.cursor, t.frames, t.voxel_mm));
                fields::slider(ui, tr(de, "Max. Messschritte je Stelle", "Max. steps per location"),
                    &mut self.density_cap, DENSITY, |n| n.to_string());
                ui.small(tr(de,
                    "Niedrigere Werte begrenzen Wiederholungen stärker. Laser+ zählt jede Linie separat.",
                    "Lower values limit repeated measurements more strongly. Laser+ counts each line separately."));
                ui.label(tr(de,
                    "Erstellt eine Kopie mit Zuschnitt, Bereinigung und Ausrichtung. Quelle und Messverlauf bleiben erhalten.",
                    "Creates a copy with the current crop, cleanup and alignment. The source and timeline are preserved."));
                return; // Replay only on confirmation, never as a selection preview.
            }
            Tool::Outliers => {
                let (de_tip, en_tip) = tool.item().tip;
                ui.colored_label(crate::theme::STATUS_YELLOW, tr(de, de_tip, en_tip));
                fields::slider(
                    ui,
                    tr(de, "Ausreißergrenze", "Outlier threshold"),
                    &mut self.std_ratio,
                    STD,
                    |v| format!("{v:.2} σ"),
                );
                self.std_ratio
            }
            Tool::Islands => {
                fields::slider(
                    ui,
                    tr(de, "Mindestanteil pro Insel", "Minimum island ratio"),
                    &mut self.min_ratio,
                    ISLAND,
                    percent,
                );
                self.min_ratio
            }
            Tool::Quality => {
                fields::slider(
                    ui,
                    tr(de, "Mindestqualität", "Minimum scan quality"),
                    &mut self.min_quality,
                    QUALITY,
                    percent,
                );
                self.min_quality
            }
            _ => return,
        };
        let epoch = ctx.snap.project_epoch;
        if self
            .preview
            .as_ref()
            .is_some_and(|p| p.target != target || p.epoch != epoch || p.filter != tool)
        {
            self.cancel(ctx);
        }
        if self.preview.is_none() && ctx.selected_points > 0 {
            ui.small(tr(
                de,
                "Nur ausgewählte Punkte werden bearbeitet. Vorschau hier deaktiviert; für eine Vorschau die Auswahl als Teilwolke erstellen.",
                "Only selected points will be edited. Preview is disabled here; extract the selection as a subcloud for preview.",
            ));
            return;
        }
        fields::toggle(
            ui,
            &mut self.preview_enabled,
            tr(de, "Vorschau im Modell", "Live preview"),
        );
        if !self.preview_enabled {
            self.clear_preview(ctx);
            return;
        }
        ui.small(format!(
            "{}: {}",
            tr(de, "Markierte Treffer", "Highlighted matches"),
            format_count(ctx.selected_points)
        ));
        if let Some(p) = &self.preview {
            if p.threshold == threshold {
                return;
            }
            let wait = Duration::from_millis(120).saturating_sub(p.sent.elapsed());
            if !wait.is_zero() {
                ui.ctx().request_repaint_after(wait);
                return;
            }
        }
        // A previous tool may already have queued a mask clear this frame.
        if ctx
            .commands
            .iter()
            .any(|cmd| matches!(cmd, UiCommand::Edit(_)))
        {
            ui.ctx().request_repaint();
            return;
        }
        ctx.commands
            .push(UiCommand::Edit(Self::preview_command(target, tool, threshold)));
        self.preview = Some(Preview {
            epoch,
            target,
            filter: tool,
            threshold,
            sent: Instant::now(),
        });
    }
}
