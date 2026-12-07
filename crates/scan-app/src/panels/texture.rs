//! UV & Texture mapping inspector.

use egui::RichText;
use scan_api::{MeshCmd, SceneCmd, SceneNodeKind, ShadingMode, UiCommand};

use super::PanelCtx;
use crate::theme::TEXT_MUTED;
use crate::ui_kit::{card, primary_button, section_title, segmented_pills, target_badge};

#[derive(Default)]
pub struct TexturePanel;

impl TexturePanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_mesh = ctx
            .snap
            .active_node
            .and_then(|id| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.id == id && n.kind == SceneNodeKind::Mesh)
            })
            .or_else(|| {
                ctx.snap
                    .scene
                    .iter()
                    .find(|n| n.kind == SceneNodeKind::Mesh)
            });

        target_badge(ui, "Target Mesh", active_mesh.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        card(ui, |ui| {
            section_title(ui, "UV Atlas & Color Blending");
            ui.add_space(3.0);
            if active_mesh.is_none() {
                ui.label(
                    RichText::new("Generate a mesh first in the Mesh stage.")
                        .size(11.5)
                        .color(TEXT_MUTED),
                );
                ui.add_space(4.0);
            }
            if primary_button(ui, "Compute UV & Texture", active_mesh.is_some()).clicked()
                && let Some(target) = active_mesh
            {
                ctx.commands.push(UiCommand::Mesh(MeshCmd::ComputeTexture {
                    target: target.id,
                }));
            }

            ui.add_space(10.0);
            section_title(ui, "Preview Shading");
            ui.add_space(3.0);
            let opts = [
                (ShadingMode::Textured, "UV"),
                (ShadingMode::VertexColor, "Color"),
                (ShadingMode::Matcap, "Matcap"),
                (ShadingMode::Solid, "Solid"),
            ];
            if let Some(m) = segmented_pills(ui, ctx.snap.shading_mode, &opts) {
                ctx.commands
                    .push(UiCommand::Scene(SceneCmd::SetShadingMode(m)));
            }
        });
    }
}
