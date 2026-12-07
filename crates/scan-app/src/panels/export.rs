//! Project Persistence (`.raptor-proj`) and 3D/CAD Export inspector.

use std::path::PathBuf;

use egui::RichText;
use scan_api::{ExportFormat, ProjectCmd, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::theme::TEXT_MUTED;
use crate::ui_kit::{card, primary_button, secondary_button, section_title, target_badge};

pub struct ExportPanel {
    project_path: String,
    export_path: String,
    format: ExportFormat,
}

impl Default for ExportPanel {
    fn default() -> Self {
        Self {
            project_path: "scan_session.raptor-proj".into(),
            export_path: "raptor_export.ply".into(),
            format: ExportFormat::Ply,
        }
    }
}

impl ExportPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let active_node = ctx
            .snap
            .active_node
            .and_then(|id| ctx.snap.scene.iter().find(|n| n.id == id));

        target_badge(ui, "Export Target", active_node.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        // Card 1: Export Active Node
        card(ui, |ui| {
            section_title(ui, "Export 3D / CAD File");
            ui.add_space(3.0);

            let is_mesh = active_node.is_some_and(|n| n.kind == SceneNodeKind::Mesh);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for (fmt, label, ext, enabled) in [
                    (ExportFormat::Ply, "PLY", "ply", active_node.is_some()),
                    (ExportFormat::Stl, "STL", "stl", is_mesh),
                    (ExportFormat::Obj, "OBJ", "obj", is_mesh),
                    (ExportFormat::Glb, "GLB", "glb", is_mesh),
                    (
                        ExportFormat::DxfCrossSection,
                        "DXF",
                        "dxf",
                        active_node.is_some(),
                    ),
                ] {
                    let resp = ui.add_enabled(
                        enabled,
                        egui::Button::selectable(
                            self.format == fmt,
                            RichText::new(label).monospace().size(11.5),
                        ),
                    );
                    if resp.clicked() {
                        self.format = fmt;
                        self.export_path = format!("raptor_export.{ext}");
                    } else if !enabled {
                        resp.on_hover_text("Requires a Mesh node");
                    }
                }
            });

            if !is_mesh && active_node.is_some() {
                ui.add_space(2.0);
                ui.label(
                    RichText::new("STL / OBJ / GLB require a generated Mesh.")
                        .size(10.5)
                        .color(TEXT_MUTED),
                );
            }

            ui.add_space(5.0);
            ui.add(
                egui::TextEdit::singleline(&mut self.export_path)
                    .desired_width(ui.available_width()),
            );
            let can_export = match self.format {
                ExportFormat::Stl | ExportFormat::Obj | ExportFormat::Glb => is_mesh,
                _ => active_node.is_some(),
            };
            ui.add_space(6.0);
            if primary_button(ui, "Export File", can_export).clicked()
                && let Some(node) = active_node
            {
                ctx.commands
                    .push(UiCommand::Project(ProjectCmd::ExportNode {
                        target: node.id,
                        format: self.format,
                        path: PathBuf::from(&self.export_path),
                    }));
            }
        });

        ui.add_space(8.0);

        // Card 2: Project Persistence
        card(ui, |ui| {
            section_title(ui, "Project (.raptor-proj)");
            ui.add_space(3.0);
            ui.add(
                egui::TextEdit::singleline(&mut self.project_path)
                    .desired_width(ui.available_width()),
            );
            ui.add_space(5.0);
            ui.columns(3, |cols| {
                if secondary_button(&mut cols[0], "Save", !ctx.snap.scene.is_empty()).clicked() {
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::SaveProject(PathBuf::from(
                            &self.project_path,
                        ))));
                }
                if secondary_button(&mut cols[1], "Open", true).clicked() {
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::OpenProject(PathBuf::from(
                            &self.project_path,
                        ))));
                }
                if secondary_button(&mut cols[2], "New", true).clicked() {
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::NewProject));
                }
            });
        });
    }
}
