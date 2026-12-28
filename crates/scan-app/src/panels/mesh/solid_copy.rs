use super::*;
use crate::ui_kit::fields;

pub(super) struct Editor {
    pub(super) grid: f32,
    pub(super) base: f32,
    pub(super) trim: f32,
    pub(super) keep: f32,
    pub(super) gap: f32,
    pub(super) floor: bool,
    pub(super) preserve: bool,
    pub(super) pca: bool,
    pub(super) end_arc: bool,
}
impl Default for Editor {
    fn default() -> Self {
        Self {
            grid: 0.4,
            base: 2.,
            trim: 0.,
            keep: 1.,
            gap: 9.,
            floor: true,
            preserve: true,
            pca: false,
            end_arc: false,
        }
    }
}
impl MeshPanel {
    pub(crate) fn valid_solid_copy(&self) -> bool {
        self.solid_copy.valid()
    }
}

impl Editor {
    pub(super) fn valid(&self) -> bool {
        !self.floor || self.base >= 2. * self.grid
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui, de: bool) {
        let t = |g, e| tr(de, g, e);
        ui.small(t("Erzeugt eine geprüfte Kopie. Auch absichtliche Ausschnitte können überbrückt werden. Geschlossene Netze werden nur vereinfacht.", "Creates a checked copy. Even intentional cutouts may be bridged. Closed meshes are only simplified."));
        ui.checkbox(&mut self.floor, t("Boden erzeugen", "Create base"))
            .on_hover_text(t(
                "Ebene: tiefster Punkt plus Beschnitt.",
                "Plane: lowest point plus bottom trim.",
            ));
        ui.checkbox(
            &mut self.pca,
            t("Hauptachsen verwenden", "Use principal axes"),
        )
        .on_hover_text(t(
            "Hauptachsen statt lokaler Z-Achse verwenden.",
            "Use principal axes instead of the local Z axis.",
        ));
        ui.checkbox(
            &mut self.preserve,
            t(
                "Senkrechte Durchgänge schützen",
                "Protect vertical passages",
            ),
        );
        if !self.preserve {
            ui.colored_label(
                STATUS_YELLOW,
                t(
                    "Echte Öffnungen können geschlossen werden.",
                    "Real openings may be closed.",
                ),
            );
            ui.checkbox(
                &mut self.end_arc,
                t("Bogen am +X-Ende ergänzen", "Complete arc at +X end"),
            )
            .on_hover_text(t(
                "Nur für Werkstücke mit rundem Längsende. Lokale Anpassung aus Netzflächen.",
                "Only for parts with a round end. Fits an arc to local mesh faces.",
            ));
        }
        for (value, label, min, max, enabled, suffix) in [
            (&mut self.grid, t("Raster", "Grid"), 0.2, 1.5, true, " mm"),
            (
                &mut self.base,
                t("Bodenstärke", "Base thickness"),
                0.,
                10.,
                self.floor,
                " mm",
            ),
            (
                &mut self.trim,
                t("Beschnitt unten", "Bottom trim"),
                0.,
                20.,
                true,
                " mm",
            ),
            (
                &mut self.gap,
                t("Lokale Lücken", "Local gaps"),
                0.,
                15.,
                true,
                " mm",
            ),
            (
                &mut self.keep,
                t("Dreiecksanteil", "Triangle fraction"),
                0.2,
                1.,
                true,
                "",
            ),
        ] {
            ui.horizontal_wrapped(|ui| {
                ui.label(label);
                ui.add_enabled_ui(enabled, |ui| {
                    fields::number(ui, value, min..=max, 0.01, suffix)
                });
            });
        }
        if !self.valid() {
            fields::validation(
                ui,
                t(
                    "Boden mindestens zwei Rasterzellen stark wählen.",
                    "Make the base at least two grid cells thick.",
                ),
            );
        }
        ui.small(t("Ohne Boden und Beschnitt zuerst lokal reparieren, sonst Volumen neu aufbauen. Öffnungen vor Export prüfen.", "Without a base or trim, try local repairs first. Otherwise rebuild the volume. Check openings before export."));
    }

    pub(super) fn apply(&self, ctx: &mut PanelCtx<'_>) -> bool {
        let Ok(node) = crate::panels::edit::copy_target(ctx.snap, SceneNodeKind::Mesh, true) else {
            return false;
        };
        if !self.valid() {
            return false;
        }
        ctx.interaction.hole_tool.close();
        ctx.commands.push(UiCommand::Mesh(MeshCmd::SolidCopy {
            target: node.id,
            project_epoch: ctx.snap.project_epoch,
            grid_mm: self.grid,
            base_mm: if self.floor { self.base } else { 0. },
            trim_mm: self.trim,
            keep: self.keep,
            gap_mm: self.gap,
            preserve: self.preserve,
            pca: self.pca,
            end_arc: !self.preserve && self.end_arc,
        }));
        true
    }
}
