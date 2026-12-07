//! Point-cloud cleanup inspector composing dedicated editing tool cards:
//! - [`selection`]: Interactive point selection + clickable 3D marker selection
//! - [`floor_removal`]: Auto RANSAC + 3-Point Plane floor removal via cursor or markers
//! - [`cleanup`]: Statistical Outlier & Isolated Island filters

mod cleanup;
mod floor_removal;
mod selection;

use scan_api::{SceneCmd, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::ui_kit::{secondary_button, target_badge};
use cleanup::CleanupTool;
use floor_removal::FloorRemovalTool;

#[derive(Default)]
pub struct EditPanel {
    floor_removal: FloorRemovalTool,
    cleanup: CleanupTool,
}

impl EditPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_cloud = ctx.snap.active_node.and_then(|id| {
            ctx.snap
                .scene
                .iter()
                .find(|n| n.id == id && n.kind == SceneNodeKind::PointCloud)
        });
        let target_id = active_cloud.map(|n| n.id);

        target_badge(ui, "Target Cloud", active_cloud.map(|n| n.name.as_str()));
        ui.add_space(6.0);

        ui.columns(2, |cols| {
            if secondary_button(&mut cols[0], "Undo", ctx.snap.can_undo)
                .on_hover_text("Undo last edit (Ctrl+Z)")
                .clicked()
            {
                ctx.commands.push(UiCommand::Scene(SceneCmd::Undo));
            }
            if secondary_button(&mut cols[1], "Redo", ctx.snap.can_redo)
                .on_hover_text("Redo last edit (Ctrl+Shift+Z / Ctrl+Y)")
                .clicked()
            {
                ctx.commands.push(UiCommand::Scene(SceneCmd::Redo));
            }
        });
        ui.add_space(8.0);

        selection::ui_selection_card(ui, ctx, target_id);
        ui.add_space(8.0);

        self.floor_removal.ui(ui, ctx, target_id);
        ui.add_space(8.0);

        self.cleanup.ui(ui, ctx, target_id);
    }
}
