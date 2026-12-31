//! Studio-only replay. A request owns its cancellation signal until adoption.
use super::{PanelCtx, localized_target, number, tr};
use crate::ui_kit::{fields, primary_button};
use scan_api::{AppStateSnapshot, FusionRequest, FusionV2, MeshCmd, SceneNodeKind, UiCommand};
use serde_json::{Value, json};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

pub(super) struct FusionTool {
    voxel: f32,
    grid_source: Option<(u64, scan_api::SceneNodeId, Option<u32>)>,
    preset_before_source: bool,
    band_cells: f32,
    support: u16,
    filter: bool,
    local_normals: bool,
    v2: Option<FusionV2>,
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
            grid_source: None,
            preset_before_source: false,
            band_cells: 2.,
            support: 1,
            filter: false,
            local_normals: false,
            v2: None,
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

fn grid_stops(scan: Option<f32>) -> Vec<f32> {
    let mut stops = vec![
        0.02, 0.03, 0.04, 0.05, 0.075, 0.1, 0.125, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.75, 1.,
        1.5, 2.,
    ];
    stops.extend(scan);
    stops.sort_by(f32::total_cmp);
    stops.dedup();
    stops
}

impl super::EditPanel {
    pub(crate) fn valid_fusion_preset(data: &Value) -> bool {
        FusionTool::default().restore(data)
    }

    pub(crate) fn fusion_grid(
        ui: &mut egui::Ui,
        de: bool,
        voxel: &mut f32,
        scan: Option<f32>,
    ) -> bool {
        let before = *voxel;
        let scan = scan.filter(|v| (0.02..=2.).contains(v));
        let stops = grid_stops(scan);
        ui.horizontal_wrapped(|ui| {
            ui.label(tr(de, "Fusionsraster", "Fusion grid"));
            fields::number(ui, voxel, 0.02..=2., 0.01, " mm");
        });
        ui.horizontal_wrapped(|ui|{
            let mut index=(0..stops.len()).min_by(|&a,&b| (stops[a]-*voxel).abs().total_cmp(&(stops[b]-*voxel).abs())).unwrap();
            if ui.add(egui::Slider::new(&mut index,0..=stops.len()-1).integer().show_value(false)).on_hover_text(tr(de,"Feiner: mehr Speicher, evtl. Lücken. Gröber: weniger Details. Messdaten bleiben erhalten.","Finer: more memory, possible gaps. Coarser: less detail. Measurements are preserved.")).changed(){ *voxel=stops[index]; }
            if let Some(mm)=scan && ui.small_button(format!("Scan: {mm} mm")).on_hover_text(tr(de,"Scanraster übernehmen","Use scan grid")).clicked(){*voxel=mm;}
        });
        before != *voxel
    }
    /// Only explicit profile clicks return a new (grid in mm, band in cells).
    /// A redraw, preset load or reopening a recipe must not reset edited values.
    pub(crate) fn fusion_method(
        ui: &mut egui::Ui,
        de: bool,
        multi_frame: bool,
        voxel: f32,
        v2: &mut Option<FusionV2>,
        enabled: &mut bool,
    ) -> Option<(f32, f32)> {
        let text = |d, e| tr(de, d, e);
        let v1 = text("V1 (Vergleich)", "V1 (comparison)");
        if !multi_frame {
            let reason = text(
                "V2 benötigt mindestens zwei Messschritte. Für Ultra Detail einen Laser+ Scan mit mehreren Messschritten wählen.",
                "V2 requires at least two frames. For Ultra Detail select a multi-frame Laser+ scan.",
            );
            ui.add_enabled(false, egui::Button::new("Ultra Detail"))
                .on_disabled_hover_text(reason);
            if v2.is_some() {
                ui.label(reason);
                if ui.button(v1).clicked() {
                    *v2 = None;
                }
            }
            return None;
        }
        let mut method = v2.map(|v| v.ultra);
        let changed = fields::segment(
            ui,
            &mut method,
            &[
                (None, v1),
                (Some(false), "V2"),
                (Some(true), "Ultra Detail"),
            ],
        );
        if changed {
            *v2 = method.map(|ultra| {
                if ultra {
                    FusionV2 {
                        ultra: true,
                        supported: true,
                        radius_mm: FusionV2::default().radius_mm.min(8. * voxel),
                        isolated: false,
                        outliers: false,
                    }
                } else {
                    FusionV2::default()
                }
            });
        }
        if let Some(options) = v2 {
            if options.ultra {
                ui.small(text(
                    "Nur Laser+ · Raster selbst wählen. Vorabprüfung: Originaldaten, Bauteilgröße und freier RAM (> 8 GB).",
                    "Laser+ only · Choose the grid. Preflight checks original data, part size and free RAM (> 8 GB).",
                ));
            }
            ui.small(text(
                "Lokale Normalen · immer aktiv",
                "Local normals · always on",
            ));
            ui.horizontal_wrapped(|ui| {
                ui.label(text("Seitlicher Radius", "Lateral radius"))
                    .on_hover_text(text(
                        "Reichweite entlang der Oberfläche. Die Bandbreite gilt senkrecht dazu.",
                        "Reach along the surface. Band width applies perpendicular to it.",
                    ));
                // Keep invalid drafts visible: changing the grid must not rewrite a radius.
                fields::number(ui, &mut options.radius_mm, f32::MIN..=f32::MAX, 0.01, " mm");
            });
            let max = (voxel * 8.).min(1.);
            let range = format!("0.05–{max} mm · {}", text("max. 8 Voxel", "max. 8 voxels"));
            if options.valid_for(voxel) {
                ui.small(range);
            } else {
                ui.colored_label(
                    crate::theme::STATUS_YELLOW,
                    format!("{}: {range}", text("Radius korrigieren", "Adjust radius")),
                );
            }
            crate::panels::support_weighting(ui, de, &mut options.supported);
            ui.label(text(
                "Vor der Fusion ausschließen:",
                "Exclude before fusion:",
            ));
            fields::toggle(
                ui,
                &mut options.isolated,
                text("Isolierte Messungen", "Isolated measurements"),
            );
            fields::toggle(
                ui,
                &mut options.outliers,
                text("Lokale Ausreißer", "Local outliers"),
            );
            ui.small(text(
                "Filter können dünne Strukturen entfernen. Vorschau mit der Quelle vergleichen.",
                "Filters can remove thin features. Compare the preview with the source.",
            ));
            return (changed && options.ultra).then_some((voxel, 3.));
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(enabled, text("Lokale Normalen (Test)", "Local normals (test)"))
                .on_hover_text(text(
                    "Normalen aus benachbarten Messpunkten mehrerer Frames schätzen. Empfohlen: 0,25 mm Raster und 2 Voxel Bandbreite.",
                    "Estimate local normals across multiple frames. Recommended: 0.25 mm grid and 2-voxel band width.",
                ));
            ui.button(text("W3g-Profil", "W3g profile"))
                .on_hover_text(text(
                    "Lokale Normalen, 0,25 mm, Bandbreite 2 Voxel, eine Beobachtung. Filter, Ausdünnung, robuste Gewichtung, Dichtebegrenzung und Optimierung ausschalten.",
                    "Local normals, 0.25 mm, 2-voxel band, one observation. Turn off filtering, thinning, robust weighting, density balancing and optimization.",
                ))
                .clicked()
        }).inner.then_some((0.25, 2.))
    }
}

impl FusionTool {
    fn bind_grid(&mut self, epoch: u64, source: scan_api::SceneNodeId, pitch: Option<f32>) {
        let key = Some((epoch, source, pitch.map(f32::to_bits)));
        if self.grid_source != key {
            if !self.preset_before_source {
                self.voxel = pitch.unwrap_or(0.25);
            }
            self.preset_before_source = false;
            self.grid_source = key;
        }
    }
    pub(super) fn parameters(&self) -> Value {
        let mut data = json!({"voxel": self.voxel, "band_cells": self.band_cells, "support": self.support,
            "filter": self.filter, "local_normals": self.local_normals, "robust": self.robust, "balance": self.balance,
            "optimize": self.optimize, "thin": self.thin, "raster": self.raster});
        // Retain the V1 payload shape so existing named presets still match.
        if let Some(v) = self.v2 {
            data["v2"] =
                json!({"radius_mm": v.radius_mm, "isolated": v.isolated, "outliers": v.outliers});
            if v.supported {
                data["v2"]["supported"] = json!(true);
            }
            if v.ultra {
                data["v2"]["ultra"] = json!(true);
            }
        }
        data
    }

    pub(super) fn restore(&mut self, data: &Value) -> bool {
        let parse = || {
            Some(Self {
                voxel: number(&data["voxel"], f64::from(0.02_f32)..=2.)? as f32,
                band_cells: number(&data["band_cells"], 0.5..=8.)? as f32,
                support: u16::try_from(data["support"].as_u64()?).ok()?,
                filter: data["filter"].as_bool()?,
                local_normals: data
                    .get("local_normals")
                    .map_or(Some(false), Value::as_bool)?,
                v2: match data.get("v2") {
                    None => None,
                    Some(v)
                        if v.as_object()?.len() == 3 + usize::from(v.get("ultra").is_some())
                            + usize::from(v.get("supported").is_some()) =>
                    {
                        Some(FusionV2 {
                            ultra: v.get("ultra").map_or(Some(false), Value::as_bool)?,
                            supported: v.get("supported").map_or(Some(false), Value::as_bool)?,
                            radius_mm: number(&v["radius_mm"], 0.05..=1.)? as f32,
                            isolated: v["isolated"].as_bool()?,
                            outliers: v["outliers"].as_bool()?,
                        })
                    }
                    Some(_) => return None,
                },
                robust: data["robust"].as_bool()?,
                balance: data["balance"].as_bool()?,
                optimize: data["optimize"].as_bool()?,
                thin: data["thin"].as_bool()?,
                raster: number(&data["raster"], f64::from(0.02_f32)..=50.)? as f32,
                ..Default::default()
            })
        };
        let Some(mut next) = parse() else {
            return false;
        };
        if data.as_object().is_none_or(|o| {
            o.len()
                != 9 + usize::from(o.contains_key("local_normals")) + usize::from(next.v2.is_some())
        }) || !(1..=16).contains(&next.support)
            || (next.thin && next.raster < next.voxel)
            || next.v2.is_some_and(|v| !v.valid_for(next.voxel))
        {
            return false;
        }
        next.pending = self.pending.take();
        next.grid_source = self.grid_source;
        next.preset_before_source = self.grid_source.is_none();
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
        let pitch = timeline
            .map(|t| t.voxel_mm)
            .filter(|v| (0.02..=2.).contains(v));
        self.bind_grid(s.project_epoch, source, pitch);
        super::EditPanel::fusion_grid(ui, de, &mut self.voxel, pitch);
        if self.voxel < 0.1 {
            ui.small(text(
                "Experimentell – hoher Speicherbedarf",
                "Experimental – high memory use",
            ));
        }
        if let Some((voxel, band_cells)) = super::EditPanel::fusion_method(
            ui,
            de,
            steps >= 2,
            self.voxel,
            &mut self.v2,
            &mut self.local_normals,
        ) {
            *self = Self {
                voxel,
                band_cells,
                v2: self.v2,
                local_normals: true,
                grid_source: self.grid_source,
                pending: self.pending.take(),
                ..Self::default()
            };
        }
        if self
            .v2
            .is_some_and(|v| steps < 2 || !v.valid_for(self.voxel))
        {
            self.cancel(ctx);
            return;
        }
        let can_optimize = (2..=64).contains(&steps) && poses == steps;
        if self.v2.is_some() {
            self.output_controls(ui, steps, de);
        }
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
                ui.small(format!("{:.3} mm", self.voxel * self.band_cells));
            });
            if self.v2.is_none() {
                self.output_controls(ui, steps, de);
            }
        });
    }

    fn output_controls(&mut self, ui: &mut egui::Ui, steps: usize, de: bool) {
        let text = |d, e| tr(de, d, e);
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
            local_normals: steps >= 2 && self.local_normals,
            v2: self.v2,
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
                if request.v2.is_some() {
                    ui.small(format!(
                        "{} · {}: {} · {}: {}",
                        text("Ausgeschlossen", "Excluded"),
                        text("Isolierte Messungen", "Isolated measurements"),
                        p.isolated_removed,
                        text("Lokale Ausreißer", "Local outliers"),
                        p.outliers_removed,
                    ));
                }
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

#[test]
fn fusion_grid_tracks_scan_not_redraws() {
    let mut t = FusionTool::default();
    let id = scan_api::SceneNodeId(4);
    t.bind_grid(1, id, Some(0.137));
    assert_eq!(t.voxel, 0.137);
    assert!(grid_stops(Some(0.137)).contains(&0.137));
    t.voxel = 0.4;
    t.bind_grid(1, id, Some(0.137));
    assert_eq!(t.voxel, 0.4);
    let preset = t.parameters();
    t.bind_grid(2, id, Some(0.5));
    assert_eq!(t.voxel, 0.5);
    assert!(t.restore(&preset));
    t.bind_grid(2, id, Some(0.5));
    assert_eq!(t.voxel, 0.4);
    t.bind_grid(2, scan_api::SceneNodeId(5), None);
    assert_eq!(t.voxel, 0.25);
}

#[test]
fn fusion_v2_preset_validates_all_fields_before_restore() {
    let mut tool = FusionTool::default();
    let legacy = tool.parameters();
    assert!(legacy.get("v2").is_none());
    let mut preset = legacy.clone();
    let mut fine = legacy.clone();
    fine["voxel"] = json!(0.04);
    fine["v2"] = json!({"radius_mm": 0.35, "isolated": true, "outliers": true});
    assert!(!tool.restore(&fine));
    assert_eq!(tool.parameters(), legacy);
    fine["v2"]["radius_mm"] = json!(0.32);
    assert!(tool.restore(&fine));
    preset["v2"] = json!({"radius_mm": 0.5, "isolated": false, "outliers": true});
    assert!(tool.restore(&preset));
    assert_eq!(tool.parameters(), preset);
    for invalid in [
        json!(null),
        json!({"radius_mm": 0.5, "isolated": false}),
        json!({"radius_mm": 0.049, "isolated": false, "outliers": true}),
        json!({"radius_mm": 1.01, "isolated": true, "outliers": true}),
        json!({"radius_mm": 0.5, "isolated": true, "outliers": 1}),
    ] {
        let mut bad = preset.clone();
        bad["v2"] = invalid;
        assert!(!tool.restore(&bad));
        assert_eq!(tool.parameters(), preset);
    }
    assert!(tool.restore(&legacy));
    assert_eq!(tool.parameters(), legacy);
}

#[test]
fn fusion_local_normals_preset_is_opt_in_and_atomic() {
    let mut tool = FusionTool::default();
    let mut legacy = tool.parameters();
    legacy.as_object_mut().unwrap().remove("local_normals");
    let mut enabled = legacy.clone();
    enabled["local_normals"] = json!(true);
    assert!(tool.restore(&enabled));
    assert_eq!(tool.parameters(), enabled);
    let mut bad = enabled.clone();
    bad["local_normals"] = json!(1);
    assert!(!tool.restore(&bad));
    assert_eq!(tool.parameters(), enabled);
    assert!(tool.restore(&legacy));
    assert_eq!(tool.parameters()["local_normals"], false);
}
