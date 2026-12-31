//! The bake operation targets only the explicitly selected mesh. Shading remains immediate.
use scan_api::{SceneCmd, ShadingMode, UiCommand};
use super::PanelCtx;
use crate::ui_kit::segmented_pills;

#[derive(Default)]
pub struct TexturePanel;

impl TexturePanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        ui.label(if de { "UV-Atlas und Textur für das ausgewählte Netz berechnen." } else { "Compute the UV atlas and texture for the selected mesh." });
        ui.separator();
        ui.label(if de { "Vorschau" } else { "Preview shading" });
        let opts = [
            (ShadingMode::Textured, "UV"),
            (ShadingMode::VertexColor, if de { "Farbe" } else { "Color" }),
            (ShadingMode::Matcap, "Matcap"),
            (ShadingMode::Solid, if de { "Einfarbig" } else { "Solid" }),
        ];
        if let Some(m) = segmented_pills(ui, ctx.snap.shading_mode, &opts) {
            ctx.commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(m)));
        }
    }
}
