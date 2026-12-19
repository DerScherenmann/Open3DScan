//! Project Persistence (`.raptor-proj`) and 3D/CAD Export inspector.

use std::path::PathBuf;

use egui::RichText;
use scan_api::{ExportFormat, ProjectCmd, SceneNodeId, SceneNodeKind, UiCommand};

use super::PanelCtx;
use super::file_dialog::{AsyncFileDialog, format_meta, sanitize_filename};
use crate::theme::TEXT_MUTED;
use crate::ui_kit::{card, primary_button, secondary_button, section_title, target_badge};

enum ExportDialogAction {
    ExportNow {
        target: SceneNodeId,
        format: ExportFormat,
    },
    PickExportPath,
    SaveProject,
    OpenProject,
}

pub struct ExportPanel {
    project_path: String,
    export_path: String,
    format: ExportFormat,
    dialog: AsyncFileDialog<ExportDialogAction>,
}

impl Default for ExportPanel {
    fn default() -> Self {
        let dialog = AsyncFileDialog::default();
        let dir = dialog.last_dir().to_path_buf();
        Self {
            project_path: dir.join("scan_session.raptor-proj").display().to_string(),
            export_path: dir.join("raptor_export.ply").display().to_string(),
            format: ExportFormat::Ply,
            dialog,
        }
    }
}

impl ExportPanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        if let Some(res) = self.dialog.poll(ui.ctx())
            && let Some(path) = res.path
        {
            match res.payload {
                ExportDialogAction::ExportNow { target, format } => {
                    self.export_path = path.display().to_string();
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::ExportNode {
                            target,
                            format,
                            path,
                        }));
                }
                ExportDialogAction::PickExportPath => {
                    self.export_path = path.display().to_string();
                }
                ExportDialogAction::SaveProject => {
                    self.project_path = path.display().to_string();
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::SaveProject(path)));
                }
                ExportDialogAction::OpenProject => {
                    self.project_path = path.display().to_string();
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::OpenProject(path)));
                }
            }
        }

        let active_node = ctx
            .snap
            .active_node
            .and_then(|id| ctx.snap.scene.iter().find(|n| n.id == id));

        target_badge(ui, "Export Target", active_node.map(|n| n.name.as_str()));
        ui.add_space(8.0);

        let dialog_busy = self.dialog.is_open();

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
                        let mut p = PathBuf::from(&self.export_path);
                        p.set_extension(ext);
                        self.export_path = p.display().to_string();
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
            ui.horizontal(|ui| {
                let browse_w = 72.0;
                let edit_w = (ui.available_width() - browse_w - ui.spacing().item_spacing.x).max(60.0);
                ui.add(
                    egui::TextEdit::singleline(&mut self.export_path).desired_width(edit_w),
                );
                if ui
                    .add_enabled(!dialog_busy, egui::Button::new("Browse…").min_size(egui::vec2(browse_w, 0.0)))
                    .clicked()
                {
                    let (ext, filter_label) = format_meta(self.format);
                    let suggested = active_node.map_or_else(
                        || self.export_path.clone(),
                        |n| format!("{}.{ext}", sanitize_filename(&n.name)),
                    );
                    self.dialog.pick_save(
                        format!("Choose {filter_label} Export Path"),
                        &suggested,
                        ext,
                        filter_label,
                        ExportDialogAction::PickExportPath,
                    );
                }
            });

            let can_export = !dialog_busy
                && match self.format {
                    ExportFormat::Stl | ExportFormat::Obj | ExportFormat::Glb => is_mesh,
                    _ => active_node.is_some(),
                };
            ui.add_space(6.0);
            if primary_button(ui, "Export File…", can_export).clicked()
                && let Some(node) = active_node
            {
                let (ext, filter_label) = format_meta(self.format);
                let suggested = format!("{}.{ext}", sanitize_filename(&node.name));
                self.dialog.pick_save(
                    format!("Export {} ({filter_label})", node.name),
                    &suggested,
                    ext,
                    filter_label,
                    ExportDialogAction::ExportNow {
                        target: node.id,
                        format: self.format,
                    },
                );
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
                if secondary_button(
                    &mut cols[0],
                    "Save…",
                    !dialog_busy && !ctx.snap.scene.is_empty(),
                )
                .clicked()
                {
                    self.dialog.pick_save(
                        "Save Project",
                        &self.project_path,
                        "raptor-proj",
                        "Open3DScan Project",
                        ExportDialogAction::SaveProject,
                    );
                }
                if secondary_button(&mut cols[1], "Open…", !dialog_busy).clicked() {
                    self.dialog.pick_open(
                        "Open Project",
                        &self.project_path,
                        "raptor-proj",
                        "Open3DScan Project",
                        ExportDialogAction::OpenProject,
                    );
                }
                if secondary_button(&mut cols[2], "New", true).clicked() {
                    ctx.commands
                        .push(UiCommand::Project(ProjectCmd::NewProject));
                }
            });
        });
    }
}
