//! Studio-only replay. A request owns its cancellation signal until adoption.
use super::{PanelCtx, localized_target, number, tr};
use crate::ui_kit::{fields, primary_button};
use scan_api::{AppStateSnapshot, FusionRequest, MeshCmd, SceneNodeKind, UiCommand};
use serde_json::{Value, json};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

pub(super) struct FusionTool {
    voxel: f32,
    band_cells: f32,
    support: u16,
    filter: bool,
    robust: bool,
    balance: bool,
    optimize: bool,
    thin: bool,
    raster: f32,
    compare: bool,
    pending: Option<(FusionRequest, Arc<AtomicBool>)>,
}

impl Default for FusionTool {
    fn default() -> Self {
        Self {
            voxel: 0.25,
            band_cells: 2.,
            support: 1,
            filter: false,
            robust: false,
            balance: false,
            optimize: false,
            thin: false,
            raster: 0.5,
            compare: false,
            pending: None,
        }
    }
}

impl FusionTool {
    pub(super) fn parameters(&self) -> Value {
        json!({"voxel": self.voxel, "band_cells": self.band_cells, "support": self.support,
            "filter": self.filter, "robust": self.robust, "balance": self.balance,
            "optimize": self.optimize, "thin": self.thin, "raster": self.raster})
    }

    pub(super) fn restore(&mut self, data: &Value) -> bool {
        let parse = || {
            Some(Self {
                voxel: number(&data["voxel"], 0.02..=2.)? as f32,
                band_cells: number(&data["band_cells"], 0.5..=8.)? as f32,
                support: u16::try_from(data["support"].as_u64()?).ok()?,
                filter: data["filter"].as_bool()?,
                robust: data["robust"].as_bool()?,
                balance: data["balance"].as_bool()?,
                optimize: data["optimize"].as_bool()?,
                thin: data["thin"].as_bool()?,
                raster: number(&data["raster"], 0.02..=50.)? as f32,
                ..Default::default()
            })
        };
        let Some(mut next) = parse() else {
            return false;
        };
        if data.as_object().is_none_or(|o| o.len() != 9)
            || !(1..=16).contains(&next.support)
            || (next.thin && next.raster < next.voxel)
        {
            return false;
        }
        next.pending = self.pending.take();
        *self = next;
        true
    }

    pub(super) fn cancel(&mut self, ctx: &mut PanelCtx<'_>) {
        if let Some((_, stop)) = self.pending.take() {
            stop.store(true, Ordering::Release);
            ctx.commands.push(UiCommand::Mesh(MeshCmd::FusionCancel));
        }
        self.compare = false;
    }

    pub(super) fn visible(&self, snap: &AppStateSnapshot) -> bool {
        !self.compare && self.source(snap).is_some()
    }

    pub(super) fn source(&self, snap: &AppStateSnapshot) -> Option<scan_api::SceneNodeId> {
        let (r, _) = self.pending.as_ref()?;
        let cursor = snap
            .timelines
            .iter()
            .find(|t| t.node == r.source && (1..=t.frames).contains(&t.cursor))
            .map_or(0, |t| t.cursor);
        (snap.project_epoch == r.epoch
            && cursor == r.cursor
            && super::preview_source(snap, r.source, r.revision)
            && snap.fusion_preview.as_ref()?.request == *r)
            .then_some(r.source)
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        de: bool,
        input: Option<scan_api::CloudSourceInfo>,
    ) {
        let text = |d, e| tr(de, d, e);
        let s = ctx.snap;
        if let Some(job) = &s.active_job {
            ui.label(&job.label);
            if self.pending.is_some() && ui.button(text("Abbrechen", "Cancel")).clicked() {
                self.cancel(ctx);
            }
            return;
        }
        let (source, revision, oriented) = if let Some(info) = input {
            if !super::offline_ready(s, info) {
                self.cancel(ctx);
                return;
            }
            (info.node, Some(info.revision), info.oriented_import)
        } else {
            match localized_target(s, SceneNodeKind::PointCloud, de) {
                Ok(node) => (node.id, s.active_cloud_revision, s.active_oriented_import),
                Err(reason) => {
                    self.cancel(ctx);
                    ui.label(reason);
                    return;
                }
            }
        };
        if ctx.selected_points != 0 {
            self.cancel(ctx);
            ui.label(text(
                "Für die Fusion zuerst die Punktauswahl aufheben.",
                "Clear the point selection before fusion.",
            ));
            return;
        }
        let timeline = s
            .timelines
            .iter()
            .find(|t| t.node == source && (1..=t.frames).contains(&t.cursor));
        let mut steps = 0;
        let mut poses = 0;
        if let Some(t) = timeline {
            let mut cursor = t.cursor;
            while cursor > 0 {
                let Some(step) = t.steps.get(cursor - 1).filter(|step| step.parent < cursor) else {
                    self.cancel(ctx);
                    ui.label(text(
                        "Messzweig unvollständig",
                        "Incomplete timeline branch",
                    ));
                    return;
                };
                steps += 1;
                poses += usize::from(step.laser.is_some());
                cursor = step.parent;
            }
            ui.strong(format!(
                "{steps} {} · {:.3} mm",
                text("Messschritte", "scan steps"),
                t.voxel_mm
            ));
        } else {
            self.cancel_if_scan(ctx, oriented);
            ui.strong(text("Keine Messzeitleiste", "No scan timeline"));
            if !oriented {
                ui.label(text("Für die Neufusion einen Originalscan mit Einzelmessungen im vollständigen Projekt auswählen.", "Select an original scan with observations in a full project to replay measurements."));
                return;
            }
            ui.label(text("Nur die importierte Oberfläche mit Normalen neu abtasten. Keine Einzelmessungen oder Kameraposen.", "Resample the oriented imported surface only. No individual observations or camera poses."));
        }
        let Some(revision) = revision else {
            self.cancel(ctx);
            return;
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(text("Fusionsraster", "Fusion grid"));
            fields::number(ui, &mut self.voxel, 0.02..=2., 0.01, " mm");
        });
        if self.voxel < 0.1 {
            ui.small(text(
                "Experimentell – hoher Speicherbedarf",
                "Experimental – high memory use",
            ));
        }
        let can_optimize = (2..=64).contains(&steps) && poses == steps;
        // Keep the result and adoption actions above the fold on a docked panel.
        let reviewing = self
            .pending
            .as_ref()
            .is_some_and(|(r, _)| s.fusion_preview.as_ref().is_some_and(|p| p.request == *r));
        self.actions(ui, ctx, steps, can_optimize, source, revision, de);
        if !reviewing {
            fields::advanced(
                ui,
                "fusion_options",
                text("Erweitert", "Advanced"),
                false,
                |ui| {
                    self.settings(ui, steps, can_optimize, de);
                },
            );
        }
    }

    fn settings(&mut self, ui: &mut egui::Ui, steps: usize, can_optimize: bool, de: bool) {
        let text = |d, e| tr(de, d, e);
        if steps > 0 {
            fields::toggle(
                ui,
                &mut self.robust,
                text("Robuste Gewichtung", "Robust weighting"),
            );
            ui.small(text(
                "Huber: widersprüchliche Messungen zählen weniger. Keine kalibrierte Unsicherheit.",
                "Huber reduces the influence of conflicting samples. Not calibrated uncertainty.",
            ));
            fields::toggle(
                ui,
                &mut self.balance,
                text("Messdichte begrenzen", "Balance density"),
            );
            ui.small(text(
                "Ein Beitrag pro Voxel und Aufnahme.",
                "One contribution per voxel per frame.",
            ));
            ui.add_enabled_ui(can_optimize, |ui| {
                let mut enabled = can_optimize && self.optimize;
                if fields::toggle(
                    ui,
                    &mut enabled,
                    text("Positionen optimieren", "Optimize poses"),
                ) {
                    self.optimize = enabled;
                }
            });
            if !can_optimize {
                ui.small(text(
                    "Erfordert 2–64 überlappende Aufnahmen mit Laser+ Posen.",
                    "Requires 2–64 overlapping frames with Laser+ poses.",
                ));
            }
        }
        ui.vertical(|ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(text("Bandbreite", "Band width"));
                fields::number(ui, &mut self.band_cells, 0.5..=8., 0.1, " voxel");
            });
            if steps > 0 {
                ui.horizontal_wrapped(|ui| {
                    ui.label(text("Min. Beobachtungen", "Min. observations"));
                    fields::number(ui, &mut self.support, 1..=16, 1., "");
                });
            }
            fields::toggle(
                ui,
                &mut self.filter,
                text("Kleine Inseln entfernen", "Remove small islands"),
            );
            fields::toggle(
                ui,
                &mut self.thin,
                text("Ausgabewolke ausdünnen", "Thin output cloud"),
            );
            if self.thin {
                fields::number(ui, &mut self.raster, self.voxel..=50., 0.01, " mm");
            }
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn actions(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        steps: usize,
        can_optimize: bool,
        source: scan_api::SceneNodeId,
        revision: u64,
        de: bool,
    ) {
        let text = |d, e| tr(de, d, e);
        let s = ctx.snap;
        if self.thin {
            self.raster = self.raster.max(self.voxel);
        }
        let request = FusionRequest {
            source,
            epoch: s.project_epoch,
            cursor: s
                .timelines
                .iter()
                .find(|t| t.node == source && (1..=t.frames).contains(&t.cursor))
                .map_or(0, |t| t.cursor),
            revision,
            voxel: self.voxel,
            band: self.voxel * self.band_cells,
            filter: self.filter,
            support: if steps > 0 { self.support } else { 1 },
            optimize: can_optimize && self.optimize,
            robust: steps > 0 && self.robust,
            balance: steps > 0 && self.balance,
            raster: if self.thin { self.raster } else { 0. },
        };
        if self.pending.as_ref().is_some_and(|(r, _)| *r != request) {
            self.cancel(ctx);
        }
        let ready = ctx.commands.is_empty();
        if let Some(p) = s
            .fusion_preview
            .as_ref()
            .filter(|p| self.pending.is_some() && p.request == request)
        {
            fields::step(ui, text("02 · Ergebnis", "02 · Result"), |ui| {
                ui.strong(format!(
                    "{} · {} {}",
                    text("Vorschau", "Preview"),
                    p.cloud.positions.len(),
                    text("Punkte", "points")
                ));
                ui.small(format!(
                    "TSDF · {} MiB · {} {:.1} %",
                    p.bytes >> 20,
                    text("relative Qualität", "relative quality"),
                    p.quality * 100.
                ));
                if let Some(rms) = p.rms {
                    ui.small(format!(
                        "RMS {rms:.4} mm · {} {}",
                        p.pairs,
                        text("Paare", "pairs")
                    ));
                }
                fields::toggle(
                    ui,
                    &mut self.compare,
                    text("Quelle zum Vergleich zeigen", "Show source for comparison"),
                );
                ui.push_id(("adopt_fusion", p.cloud.revision), |ui| {
                    ui.add_enabled_ui(ready, |ui| {
                        if primary_button(ui, text("Modell erstellen", "Create model"), ready)
                            .clicked()
                        {
                            self.pending = None;
                            self.compare = false;
                            ctx.commands.push(UiCommand::Mesh(MeshCmd::FusionModel(
                                request,
                                p.cloud.revision,
                            )));
                        } else if ui
                            .button(text(
                                "Als neue Punktwolke übernehmen",
                                "Apply as new point cloud",
                            ))
                            .clicked()
                        {
                            self.pending = None;
                            self.compare = false;
                            ctx.commands
                                .push(UiCommand::Mesh(MeshCmd::FusionApply(request)));
                        } else if ui
                            .button(text("Vorschau verwerfen", "Discard preview"))
                            .clicked()
                        {
                            self.cancel(ctx);
                        }
                    });
                });
                ui.small(text(
                    "Modell: sichtbares Netz mit separater Fusionswolke. Kein Solid.",
                    "Model: visible mesh with a separate fusion cloud. Not a solid.",
                ));
            });
        } else {
            fields::step(ui, text("01 · Vorschau", "01 · Preview"), |ui| {
                let label = if steps > 0 {
                    text("Vorschau berechnen", "Compute preview")
                } else {
                    text("Einzelfläche voranzeigen", "Preview single surface")
                };
                if primary_button(ui, label, ready).clicked() {
                    let stop = Arc::new(AtomicBool::new(false));
                    self.pending = Some((request, stop.clone()));
                    ctx.commands
                        .push(UiCommand::Mesh(MeshCmd::FusionPreview(request, stop)));
                }
                ui.small(text(
                    "Danach Netz oder Punktwolke erstellen. Das Original bleibt erhalten.",
                    "Next, create a mesh or point cloud. The original is preserved.",
                ));
            });
        }
    }

    fn cancel_if_scan(&mut self, ctx: &mut PanelCtx<'_>, oriented: bool) {
        if !oriented || self.pending.as_ref().is_some_and(|(r, _)| r.cursor != 0) {
            self.cancel(ctx);
        }
    }
}
