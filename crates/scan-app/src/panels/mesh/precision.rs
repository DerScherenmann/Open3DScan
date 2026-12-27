use super::{PanelCtx, primary_button, source_cloud, tr};
use crate::interaction::SinglePickMode;
use scan_api::{MeshCmd, PrecisionAction, PrecisionRecipe, SceneCmd, UiCommand};

#[derive(Default)]
pub(super) struct Editor {
    pub open: bool,
    epoch: Option<u64>,
    seen: usize,
    pending: Option<[f32; 4]>,
    draft: Option<PrecisionRecipe>,
    original: bool,
}

impl Editor {
    pub(super) fn settings(&self) -> [f32; 4] {
        self.pending
            .or_else(|| {
                self.draft
                    .map(|r| [r.strength, r.sigma, r.limit_mm, r.import_mm])
            })
            .unwrap_or([0.5, 0., 0.025, 0.5])
    }
    pub(super) fn set_settings(&mut self, values: [f32; 4]) {
        self.pending = Some(values);
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, limit: Option<f32>, de: bool) {
        let snap = ctx.snap;
        let epoch = snap.project_epoch;
        let reports = &snap.cylinder_measurements;
        ctx.interaction.precision_overlay = None;
        ctx.interaction.feature_overlay = None;
        if self.epoch != Some(epoch) {
            *self = Self {
                pending: self.pending,
                epoch: Some(epoch),
                ..Default::default()
            };
            if ctx.interaction.single_pick_mode == SinglePickMode::PrecisionWall {
                ctx.interaction.cancel_single_pick();
            }
        }
        self.open = true;
        let picking = ctx.interaction.single_pick_mode == SinglePickMode::PrecisionWall;
        let cloud = source_cloud(snap).filter(|n| n.visible);
        if picking && cloud.is_none() {
            ctx.interaction.cancel_single_pick();
        }
        ui.small(tr(
            de,
            "Einzelwand · unabhängiges Profil Metrologie · Original bleibt erhalten",
            "Single wall · independent metrology profile · original preserved",
        ));
        for (i, h) in snap.precision_history.iter().enumerate().rev() {
            let Some(report) = reports.get(h.recipe.report) else {
                continue;
            };
            let label = match h.result {
                Some(id) => snap
                    .scene
                    .iter()
                    .find(|n| n.id == id)
                    .map(|n| n.name.clone())
                    .unwrap_or_else(|| {
                        if de {
                            format!("Netz {}", id.0)
                        } else {
                            format!("Mesh {}", id.0)
                        }
                    }),
                None => {
                    if de {
                        format!("Entwurf {}", i + 1)
                    } else {
                        format!("Draft {}", i + 1)
                    }
                }
            };
            let response = ui
                .push_id(i, |ui| {
                    ui.button(if de {
                        format!("{label} · weiterbearbeiten")
                    } else {
                        format!("{label} · resume editing")
                    })
                })
                .inner;
            response.context_menu(|ui| {
                ui.label(tr(
                    de,
                    "Netz behalten, gespeichertes Rezept entfernen?",
                    "Keep the mesh and remove the saved recipe?",
                ));
                if ui.button(tr(de, "Rezept lösen", "Detach recipe")).clicked() {
                    ctx.commands.push(UiCommand::Mesh(MeshCmd::DetachPrecision {
                        project_epoch: epoch,
                        index: i,
                        expected: *h,
                    }));
                    ui.close();
                }
            });
            if response.clicked() {
                self.draft = Some(h.recipe);
                self.pending = None;
                self.seen = reports.len();

                if let Some(node) = snap.scene.iter().find(|n| n.id == report.node) {
                    if !node.visible {
                        ctx.commands
                            .push(UiCommand::Scene(SceneCmd::SetNodeVisible(node.id, true)));
                    }
                    ctx.commands
                        .push(UiCommand::Scene(SceneCmd::SelectNode(Some(node.id))));
                }
                return;
            }
        }
        let Some(node) = cloud else {
            ui.label(tr(
                de,
                "Eine sichtbare Quellwolke wählen oder ein Rezept öffnen.",
                "Select a visible source cloud or open a recipe.",
            ));
            return;
        };
        if ui
            .button(if picking {
                tr(de, "Auswahl abbrechen", "Cancel selection")
            } else {
                tr(de, "Wand anklicken", "Pick a wall")
            })
            .clicked()
        {
            ctx.interaction.hole_tool.close();
            ctx.interaction.single_pick_mode = if picking {
                SinglePickMode::None
            } else {
                SinglePickMode::PrecisionWall
            };
        }
        let valid = |r: &PrecisionRecipe| reports.get(r.report).is_some_and(|m| m.node == node.id);
        if self.seen != reports.len() || !self.draft.as_ref().is_some_and(valid) {
            self.seen = reports.len();
            self.draft = reports
                .iter()
                .rposition(|m| m.node == node.id)
                .map(|report| PrecisionRecipe {
                    report,
                    ..Default::default()
                });
        }
        let Some(r) = &mut self.draft else { return };

        if let Some(values) = self.pending.take() {
            [r.strength, r.sigma, r.limit_mm, r.import_mm] = values;
        }
        egui::ComboBox::from_id_salt("precision-wall")
            .selected_text(if de {
                format!("Wand {}", r.report + 1)
            } else {
                format!("Wall {}", r.report + 1)
            })
            .show_ui(ui, |ui| {
                for (i, m) in reports
                    .iter()
                    .enumerate()
                    .filter(|(_, m)| m.node == node.id)
                {
                    if ui
                        .selectable_label(
                            i == r.report,
                            if de {
                                format!("Wand {} · {} Punkte", i + 1, m.region.len())
                            } else {
                                format!("Wall {} · {} points", i + 1, m.region.len())
                            },
                        )
                        .clicked()
                    {
                        *r = PrecisionRecipe {
                            report: i,
                            ..Default::default()
                        };
                    }
                }
            });
        let report = &reports[r.report];
        if report.needs_recompute {
            ui.label(tr(
                de,
                "Quelle geändert – Wand neu auswählen.",
                "Source changed – pick the wall again.",
            ));
            return;
        }
        ui.add(egui::Slider::new(&mut r.strength, 0.0..=1.0).text(tr(de, "Glättung", "Smoothing")));
        ui.add(egui::Slider::new(&mut r.import_mm, 0.2..=2.0).text(tr(
            de,
            "Voxel mm · nur Import",
            "Voxel mm · imports only",
        )));
        ui.add(
            egui::Slider::new(&mut r.limit_mm, 0.001..=0.5)
                .fixed_decimals(3)
                .text("Limit mm"),
        );
        ui.add(egui::Slider::new(&mut r.sigma, 0.0..=6.0).text("σ · 0 = Auto"));
        for (value, label) in r
            .inset
            .iter_mut()
            .zip([tr(de, "Anfang mm", "Start mm"), tr(de, "Ende mm", "End mm")])
        {
            ui.add(egui::Slider::new(value, 0.0..=report.length_mm as f32).text(label));
        }
        ui.checkbox(
            &mut self.original,
            tr(de, "Originalpositionen zeigen", "Show original positions"),
        );
        let recipe = *r;
        let cmd = |action| {
            UiCommand::Mesh(MeshCmd::Precision {
                project_epoch: epoch,
                recipe,
                action,
            })
        };
        let Some(p) = snap
            .precision_preview
            .as_ref()
            .filter(|p| p.recipe == recipe)
        else {
            if ui
                .button(tr(de, "Vorschau aktualisieren", "Update preview"))
                .clicked()
            {
                ctx.commands.push(cmd(PrecisionAction::Preview));
            }
            return;
        };
        ctx.interaction.precision_overlay = Some((recipe, self.original));
        ui.strong(if de {
            format!("IST Ø {:.4} mm · RMS {:.4} mm", p.diameter, p.rms_mm)
        } else {
            format!("Actual Ø {:.4} mm · RMS {:.4} mm", p.diameter, p.rms_mm)
        });
        ui.label(if de {
            format!("{} Punkte im Fit · {} angezeigt", p.used, p.samples.len())
        } else {
            format!("{} points fitted · {} displayed", p.used, p.samples.len())
        });
        ui.small(tr(de,"Punktvorschau (durchscheinend), kein fertiges Netz. Radialfehler: blau innen, rot außen, grün nahe null, grau ausgeschlossen.","Translucent point preview, not a finished mesh. Radial error: blue inside, red outside, green near zero, grey excluded."));
        if p.robust {
            ui.small(tr(de, "Robuster Fit aktiv", "Robust fit enabled"));
        }
        if p.wall_axis {
            ui.small(tr(
                de,
                "Achse durch längere Wand gestützt",
                "Axis supported by longer wall",
            ));
        }
        if ui
            .button(tr(de, "Rezept speichern", "Save recipe"))
            .clicked()
        {
            ctx.commands.push(cmd(PrecisionAction::Save));
        }
        if primary_button(
            ui,
            tr(de, "Neues Netz erstellen", "Create new mesh"),
            !picking,
        )
        .clicked()
        {
            ctx.commands.push(super::reconstruction(
                MeshCmd::Precision {
                    project_epoch: epoch,
                    recipe,
                    action: PrecisionAction::Mesh,
                },
                limit,
            ));
        }
    }
}
