use super::*;
use scan_api::{AppStateSnapshot, FusionAction, FusionRecipe, SceneNodeId};

#[derive(Default)]
pub(super) struct Editor {
    target: Option<(u64, SceneNodeId)>,
    pub(super) recipe: FusionRecipe,
    original: bool,
}

impl Editor {
    fn current<'a>(&self, snap: &'a AppStateSnapshot) -> Option<&'a scan_api::SmoothingPreview> {
        snap.smoothing_preview.as_ref().filter(|p| {
            crate::panels::edit::preview_source(snap, p.source, p.source_revision)
                && p.project_epoch == snap.project_epoch
                && p.recipe == self.recipe
                && self.target == Some((p.project_epoch, p.source))
        })
    }

    fn command(&self, source: SceneNodeId, project_epoch: u64, action: FusionAction) -> UiCommand {
        UiCommand::Mesh(MeshCmd::SmoothFusion {
            source,
            project_epoch,
            recipe: self.recipe,
            action,
        })
    }

    pub(super) fn cancel(&mut self, ctx: &mut PanelCtx<'_>) {
        if let Some((epoch, source)) = self.target.take()
            && epoch == ctx.snap.project_epoch
        {
            ctx.commands
                .push(self.command(source, epoch, FusionAction::Discard));
        }
        self.original = false;
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        de: bool,
        input: Option<scan_api::CloudSourceInfo>,
    ) {
        use crate::ui_kit::fields;
        let t = |g, e| tr(de, g, e);
        let snap = ctx.snap;
        let source = if let Some(info) = input {
            if info.kind != scan_api::CloudSourceKind::Original
                || !crate::panels::edit::offline_ready(snap, info)
            {
                return;
            }
            info.node
        } else {
            match crate::panels::edit::localized_target(snap, SceneNodeKind::PointCloud, de) {
                Ok(node) => node.id,
                Err(reason) => {
                    fields::validation(ui, &reason);
                    return;
                }
            }
        };
        let epoch = snap.project_epoch;
        ui.small(t("Nur für gespeicherte Original-Fusionsvolumen. Wirkt vor der Vernetzung. Das Original bleibt erhalten.", "Requires an original fusion volume. Smoothing runs before meshing and preserves the source."));
        for (label, value) in [
            (
                t("Flächenglättung", "Flat smoothing"),
                &mut self.recipe.flat,
            ),
            (
                t("Rundungsglättung", "Curve smoothing"),
                &mut self.recipe.round,
            ),
            (t("Kantenschutz", "Edge protection"), &mut self.recipe.edge),
            (
                t("Detailerhalt", "Detail retention"),
                &mut self.recipe.detail,
            ),
            (
                t("Messpunktbindung", "Sample anchoring"),
                &mut self.recipe.anchor,
            ),
        ] {
            fields::slider(ui, label, value, 0.0..=1., |v| format!("{v:.2}"));
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(t("Max. Verschiebung", "Max. displacement"));
            fields::number(ui, &mut self.recipe.limit_mm, 0.001..=1., 0.001, " mm");
        });
        ui.small(t("Bindung nutzt Gewicht, Beobachtungen und Streuung der Fusion. Die Grenze gilt für diesen Glättungsschritt, nicht für das spätere Netz.", "Anchoring uses fusion weights, observations and spread. The limit applies to this step, not the final mesh."));
        let ready =
            ctx.selected_points == 0 && (input.is_some() || snap.active_cloud_revision.is_some());
        if !ready {
            fields::validation(
                ui,
                t(
                    "Punktauswahl aufheben und Wolkenrevision abwarten.",
                    "Clear the point selection and wait for the cloud revision.",
                ),
            );
        }
        if primary_button(ui, t("Glättung vorschauen", "Preview smoothing"), ready).clicked() {
            self.target = Some((epoch, source));
            self.original = false;
            ctx.commands
                .push(self.command(source, epoch, FusionAction::Preview));
        }
        let preview = self.current(snap);
        let staged = snap
            .smoothing_preview
            .as_ref()
            .is_some_and(|p| p.source == source && p.project_epoch == epoch);
        if let Some(p) = preview {
            let count = format_count(p.supported);
            let total = format_count(p.cloud.positions.len());
            let changed = format_count(p.changed_voxels);
            ui.label(if de {
                format!("{count} von {total} Punkten gestützt · {changed} Voxel geändert")
            } else {
                format!("{count} of {total} points supported · {changed} voxels changed")
            });
            ui.label(format!(
                "{} · RMS {:.5} mm",
                t("Verschiebung", "Displacement"),
                p.rms_mm
            ));
            ui.small(if de {
                format!(
                    "Blau: 0 · Rot: {:.5} mm (Maximum) · Grau: ohne Stütze",
                    p.peak_mm
                )
            } else {
                format!(
                    "Blue: 0 · Red: {:.5} mm (peak) · Grey: unsupported",
                    p.peak_mm
                )
            });
            ui.checkbox(
                &mut self.original,
                t(
                    "Original zum Vergleich zeigen",
                    "Show original for comparison",
                ),
            );
        } else if staged {
            fields::validation(
                ui,
                t(
                    "Vorschau nicht aktuell. Bitte neu berechnen.",
                    "Preview out of date. Recompute it first.",
                ),
            );
        }
        ui.push_id(preview.map(|p| p.cloud.revision), |ui| {
            if secondary_button(
                ui,
                t("Als Fusionskopie übernehmen", "Apply as fusion copy"),
                ready && preview.is_some(),
            )
            .clicked()
                && let Some(p) = preview
            {
                ctx.commands.push(self.command(
                    source,
                    epoch,
                    FusionAction::Apply(p.cloud.revision),
                ));
            }
        });
        if staged
            && ui
                .button(t("Vorschau verwerfen", "Discard preview"))
                .clicked()
        {
            self.target = None;
            self.original = false;
            ctx.commands
                .push(self.command(source, epoch, FusionAction::Discard));
        }
    }
}

impl MeshPanel {
    pub(crate) fn smoothing_source(&self, snap: &AppStateSnapshot) -> Option<SceneNodeId> {
        self.smoothing.current(snap).map(|p| p.source)
    }

    pub(crate) fn show_smoothing(&self, snap: &mut AppStateSnapshot) -> bool {
        if self.smoothing.original {
            return false;
        }
        let Some(p) = self.smoothing.current(snap) else {
            return false;
        };
        // Reuse the display-only point buffer. Never substitute the edit/save source.
        snap.timeline_preview = Some((p.source, p.cloud.clone()));
        true
    }
}
