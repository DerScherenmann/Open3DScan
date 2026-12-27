//! Project Persistence (`.raptor-proj`) and 3D/CAD Export inspector.

use std::path::PathBuf;

use crate::app::ribbon::catalog::Tool;
use egui::RichText;
use scan_api::{
    AppStateSnapshot, ExportFormat, ProjectCmd, ScanSessionState, SceneNode, SceneNodeId,
    SceneNodeKind, UiCommand,
};
use serde_json::{Value, json};

use super::PanelCtx;
use super::file_dialog::{AsyncFileDialog, format_meta, sanitize_filename};
use crate::theme::STATUS_YELLOW;
use crate::ui_kit::{card, primary_button, secondary_button, section_title};

enum ExportDialogAction {
    ExportNow {
        target: SceneNodeId,
        format: ExportFormat,
    },
    PickExportPath {
        target: SceneNodeId,
        format: ExportFormat,
    },
    SaveProject,
    ExportPortable,
    ImportPortable,
}

fn can_save_project(snapshot: &scan_api::AppStateSnapshot) -> bool {
    !snapshot.scene.is_empty() || snapshot.capture_integrity_report.is_some()
}

pub struct ExportPanel {
    pub(crate) request_dashboard: bool,
    discard_epoch: Option<u64>,
    project_path: String,
    export_path: String,
    format: ExportFormat,
    dialog: AsyncFileDialog<(u64, ExportDialogAction)>,
    error: Option<Message>,
    de: bool,
}

impl Default for ExportPanel {
    fn default() -> Self {
        let dialog = AsyncFileDialog::default();
        let dir = dialog.last_dir().to_path_buf();
        Self {
            request_dashboard: false,
            discard_epoch: None,
            project_path: dir.join("scan_session.raptor-proj").display().to_string(),
            export_path: String::new(),
            error: None,
            de: false,
            format: ExportFormat::Ply,
            dialog,
        }
    }
}

type Message = (&'static str, &'static str);
fn tr(de: bool, (german, english): Message) -> &'static str {
    if de { german } else { english }
}

// 3MF and E57 have file filters, but no backend writer yet.
const FORMATS: [ExportFormat; 6] = [
    ExportFormat::Ply,
    ExportFormat::StepSolid,
    ExportFormat::Stl,
    ExportFormat::Obj,
    ExportFormat::Glb,
    ExportFormat::DxfCrossSection,
];
fn active(s: &AppStateSnapshot) -> Option<&SceneNode> {
    s.scene.iter().find(|n| Some(n.id) == s.active_node)
}
fn requirement(node: Option<&SceneNode>, format: ExportFormat) -> Option<Message> {
    use SceneNodeKind::*;
    let Some(node) = node else {
        return Some(("Objekt auswählen.", "Select an object."));
    };
    match format {
        ExportFormat::Ply => (!matches!(
            node.kind,
            PointCloud | Mesh | CadReference | FittedPrimitive
        ))
        .then_some((
            "PLY benötigt eine Punktwolke oder ein Netz.",
            "PLY requires a point cloud or mesh.",
        )),
        ExportFormat::StepSolid => (node.kind != Mesh).then_some((
            "STEP benötigt ein geschlossenes Netz mit Volumen.",
            "STEP requires a closed mesh enclosing a volume.",
        )),
        ExportFormat::Stl | ExportFormat::Obj | ExportFormat::Glb => {
            (node.kind != Mesh).then_some((
                "STL, OBJ und GLB benötigen ein Netz.",
                "STL, OBJ and GLB require a mesh.",
            ))
        }
        ExportFormat::DxfCrossSection => (!matches!(node.kind, PointCloud | CrossSection))
            .then_some((
                "DXF benötigt einen Querschnitt oder eine Punktwolke.",
                "DXF requires a cross-section or point cloud.",
            )),
        _ => Some(("Format nicht unterstützt.", "Unsupported format.")),
    }
}
pub(super) fn can_request_export(s: &AppStateSnapshot, target: SceneNodeId) -> bool {
    if s.active_node != Some(target) || blocked(s).is_some() {
        return false;
    }
    let node = active(s);
    FORMATS.iter().any(|&format| requirement(node, format).is_none())
}

fn blocked(s: &AppStateSnapshot) -> Option<Message> {
    if s.recording_raw {
        Some(("Aufzeichnung zuerst beenden.", "Stop recording first."))
    } else if s.active_job.is_some()
        || matches!(
            s.device.session_state,
            ScanSessionState::Scanning | ScanSessionState::Paused
        )
    {
        Some((
            "Scan oder Auftrag zuerst beenden.",
            "Finish the scan or job first.",
        ))
    } else {
        None
    }
}

impl ExportPanel {
    pub(crate) fn dialog_open(&self) -> bool {
        self.dialog.is_open() || self.discard_epoch.is_some()
    }

    pub(crate) fn parameters(&self, tool: Tool) -> Value {
        if tool == Tool::ExportObject {
            json!({"format":format_meta(self.format).0})
        } else {
            Value::Null
        }
    }
    pub(crate) fn restore(&mut self, tool: Tool, data: &Value) -> bool {
        if tool != Tool::ExportObject || !data.as_object().is_some_and(|o| o.len() == 1) {
            return false;
        }
        let Some(format) = FORMATS
            .into_iter()
            .find(|&f| data["format"] == format_meta(f).0)
        else {
            return false;
        };
        self.select_format(format);
        true
    }
    fn select_format(&mut self, format: ExportFormat) {
        self.format = format;
        if !self.export_path.is_empty() {
            self.export_path = PathBuf::from(&self.export_path)
                .with_extension(format_meta(format).0)
                .display()
                .to_string();
        }
    }
    pub(crate) fn cancel_operation(&mut self, _tool: Tool, _ctx: &mut PanelCtx<'_>) {
        // OK also closes the inspector. A launched dialog owns its own target.
    }
    pub(crate) fn poll_dialog(
        &mut self,
        ctx: &egui::Context,
        snap: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
    ) {
        if let Some(epoch) = self.discard_epoch {
            if snap.project_epoch != epoch || blocked(snap).is_some() {
                self.discard_epoch = None;
                return;
            }
            let de = self.de;
            let mut cancel = false;
            let mut confirm = false;
            let modal = egui::Modal::new(egui::Id::unique(("discard-project", epoch))).show(ctx, |ui| {
                ui.set_width((ctx.content_rect().width() - 48.).clamp(220., 420.));
                ui.heading(tr(de, ("Aktuelles Projekt verwerfen?", "Discard current project?")));
                ui.label(tr(de, (
                    "Ein neues Projekt wird geöffnet. Ungespeicherte Änderungen gehen verloren und die automatischen Sicherungen des aktuellen Projekts werden gelöscht.",
                    "A new project will open. Unsaved changes will be lost and automatic backups for the current project will be deleted.",
                )));
                ui.label(tr(de, (
                    "Gespeicherte Projekte und RAW-Aufnahmen bleiben erhalten. Ein Projektwechsel ohne Verwerfen behält vorhandene Absturzsicherungen für ungespeicherte Änderungen.",
                    "Saved projects and RAW recordings are kept. Switching without discarding keeps existing crash recovery files for unsaved changes.",
                )));
                ui.add_space(8.);
                ui.horizontal_wrapped(|ui| {
                    cancel = ui.button(tr(de, ("Abbrechen", "Cancel"))).clicked();
                    confirm = ui.button(tr(de, ("Projekt verwerfen", "Discard project"))).clicked();
                });
            });
            if cancel || modal.should_close() {
                self.discard_epoch = None;
            } else if confirm {
                self.discard_epoch = None;
                commands.push(UiCommand::Project(ProjectCmd::DiscardProject { epoch }));
            }
        }
        if let Some(result) = self.dialog.poll(ctx) {
            self.apply_dialog_result(snap, result, commands);
        }
    }
    fn apply_dialog_result(
        &mut self,
        snap: &AppStateSnapshot,
        result: super::file_dialog::DialogResult<(u64, ExportDialogAction)>,
        commands: &mut Vec<UiCommand>,
    ) {
        let Some(path) = result.path else {
            return;
        };
        let (epoch, action) = result.payload;
        self.error = if epoch != snap.project_epoch {
            Some((
                "Projekt gewechselt. Vorgang abgebrochen.",
                "Project changed. Operation cancelled.",
            ))
        } else {
            blocked(snap)
        };
        if self.error.is_some() {
            return;
        }
        let command = match action {
            ExportDialogAction::ExportNow { target, format }
            | ExportDialogAction::PickExportPath { target, format } => {
                if snap.active_node != Some(target) || requirement(active(snap), format).is_some() {
                    self.error = Some((
                        "Exportziel geändert. Export abgebrochen.",
                        "Export target changed. Export cancelled.",
                    ));
                    return;
                }
                self.export_path = path.display().to_string();
                if matches!(action, ExportDialogAction::PickExportPath { .. }) {
                    self.select_format(self.format);
                    return;
                }
                ProjectCmd::ExportNode {
                    target,
                    format,
                    path,
                }
            }
            ExportDialogAction::SaveProject if !can_save_project(snap) => {
                self.error = Some(("Projekt ist leer.", "Project is empty."));
                return;
            }
            ExportDialogAction::SaveProject => {
                self.project_path = path.display().to_string();
                ProjectCmd::SaveProject(path)
            }
            ExportDialogAction::ExportPortable => ProjectCmd::ExportPortable {
                out: path,
                extras: Vec::new(),
            },
            ExportDialogAction::ImportPortable => ProjectCmd::OpenProject(path),
        };
        commands.push(UiCommand::Project(command));
    }

    pub(crate) fn apply_operation(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        tool == Tool::ExportObject && self.object_dialog(ctx.snap, false)
    }
    fn object_dialog(&mut self, s: &AppStateSnapshot, browse: bool) -> bool {
        if self.dialog.is_open() {
            return false;
        }
        let node = active(s);
        self.error = blocked(s).or_else(|| requirement(node, self.format));
        let Some(node) = node.filter(|_| self.error.is_none()) else {
            return false;
        };
        let format = self.format;
        let target = node.id;
        let (ext, en) = format_meta(format);
        let filter = if self.de {
            match format {
                ExportFormat::Ply => "PLY-Punktwolke / Netz",
                ExportFormat::Stl => "STL-Netz",
                ExportFormat::StepSolid => "STEP-Volumenkörper (planare Flächen)",
                ExportFormat::Obj => "Wavefront OBJ-Netz",
                ExportFormat::Glb => "glTF-Binärnetz",
                ExportFormat::DxfCrossSection => "DXF-Querschnitt",
                _ => en,
            }
        } else {
            en
        };
        let suggested = if self.export_path.trim().is_empty() {
            format!("{}.{ext}", sanitize_filename(&node.name))
        } else {
            self.export_path.clone()
        };
        let (title, action) = if browse {
            (
                tr(self.de, ("Exportpfad wählen", "Choose export path")),
                ExportDialogAction::PickExportPath { target, format },
            )
        } else {
            (
                tr(self.de, ("Exportieren", "Export")),
                ExportDialogAction::ExportNow { target, format },
            )
        };
        self.dialog.pick_save(
            format!("{title}: {} ({filter})", node.name),
            &suggested,
            ext,
            filter,
            (s.project_epoch, action),
        );
        true
    }
    pub(crate) fn operation_ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
    ) {
        self.de = de;
        let busy = self.dialog.is_open();
        let reason = blocked(ctx.snap);
        ui.add_enabled_ui(!busy && reason.is_none(), |ui| {
            card(ui, |ui| match tool {
                Tool::ExportObject => self.object_ui(ui, ctx.snap),
                Tool::ExportProject => self.project_ui(ui, ctx),
                Tool::Portable => self.portable_ui(ui, ctx.snap),
                _ => {}
            })
        });
        if busy {
            ui.weak(tr(de, ("Dateidialog geöffnet …", "File dialog open…")));
        }
        if let Some(message) = reason.or(self.error) {
            ui.colored_label(STATUS_YELLOW, tr(de, message));
        }
    }
    fn object_ui(&mut self, ui: &mut egui::Ui, s: &AppStateSnapshot) {
        let de = self.de;
        section_title(ui, tr(de, ("Dateiformat", "File format")));
        let node = active(s);
        ui.horizontal_wrapped(|ui| {
            for format in FORMATS {
                let missing = requirement(node, format);
                let label = format_meta(format).0.to_ascii_uppercase();
                let response = ui.add_enabled(
                    missing.is_none(),
                    egui::Button::selectable(self.format == format, label),
                );
                if response.clicked() {
                    self.select_format(format);
                    self.error = None;
                }
                if let Some(message) = missing {
                    response.on_disabled_hover_text(tr(de, message));
                }
            }
        });
        if self.format == ExportFormat::StepSolid {
            ui.small(tr(de, ("Nur ein geschlossener Körper. Jede Dreiecksfläche wird eine STEP-Fläche. Große Netze vorher vereinfachen.", "One closed solid only. Each triangle becomes a STEP face. Simplify large meshes first.")));
        }
        let missing = requirement(node, self.format);
        if let Some(message) = missing {
            ui.colored_label(STATUS_YELLOW, tr(de, message));
        }
        let hint = node
            .map(|n| {
                format!(
                    "{}.{}",
                    sanitize_filename(&n.name),
                    format_meta(self.format).0
                )
            })
            .unwrap_or_default();
        ui.add(
            egui::TextEdit::singleline(&mut self.export_path)
                .desired_width(ui.available_width())
                .hint_text(hint),
        );
        if secondary_button(ui, tr(de, ("Durchsuchen …", "Browse…")), missing.is_none()).clicked()
        {
            self.object_dialog(s, true);
        }
        ui.small(tr(
            de,
            (
                "OK oder Anwenden öffnet den Speicherdialog.",
                "OK or Apply opens the save dialog.",
            ),
        ));
    }
    fn project_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        let de = self.de;
        let epoch = ctx.snap.project_epoch;
        let filter = tr(de, ("Open3DScan-Projekt", "Open3DScan Project"));
        section_title(
            ui,
            tr(de, ("Projekt (.raptor-proj)", "Project (.raptor-proj)")),
        );
        ui.add(
            egui::TextEdit::singleline(&mut self.project_path).desired_width(ui.available_width()),
        );
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    can_save_project(ctx.snap),
                    egui::Button::new(tr(de, ("Speichern …", "Save…"))),
                )
                .on_hover_text(tr(de, ("Vollständiges Projekt inklusive Originalpunktwolken, TSDF und Messverlauf speichern; ohne externe Kameradateien.", "Save the full project including original clouds, TSDF and measurement history; excluding external camera files.")))
                .on_disabled_hover_text(tr(de, ("Projekt ist leer.", "Project is empty.")))
                .clicked()
            {
                self.error = None;
                self.dialog.pick_save(
                    tr(de, ("Projekt speichern", "Save Project")),
                    &self.project_path,
                    "raptor-proj",
                    filter,
                    (epoch, ExportDialogAction::SaveProject),
                );
            }
            if ui.button(tr(de, ("Öffnen …", "Open…"))).clicked() {
                self.error = None;
                self.request_dashboard = true;
            }
            if ui.button(tr(de, ("Neu", "New"))).clicked() {
                self.error = None;
                self.discard_epoch = Some(epoch);
            }
        });
    }
    fn portable_ui(&mut self, ui: &mut egui::Ui, s: &AppStateSnapshot) {
        let de = self.de;
        let filter = tr(
            de,
            ("Portables Open3DScan-Archiv", "Open3DScan Portable Archive"),
        );
        section_title(
            ui,
            tr(
                de,
                ("Portables Aufnahmeprojekt", "Portable Capture Project"),
            ),
        );
        ui.label(tr(de,("Aktuelle Szene, Rohdaten, abgeleitete Dateien, Kalibrierung, Verlauf und Integritätsbericht. Keine Dateien werden überschrieben.","Current scene, original raw data, derived sidecars, calibration, history and integrity report. No files are overwritten.")));
        if primary_button(
            ui,
            tr(de, ("Archiv exportieren …", "Export Portable…")),
            true,
        )
        .clicked()
        {
            self.error = None;
            self.dialog.pick_save(
                tr(
                    de,
                    (
                        "Portables Aufnahmeprojekt exportieren",
                        "Export Portable Capture Project",
                    ),
                ),
                "capture.raptor-archive",
                "raptor-archive",
                filter,
                (s.project_epoch, ExportDialogAction::ExportPortable),
            );
        }
        if secondary_button(
            ui,
            tr(de, ("Archiv importieren …", "Import Portable…")),
            true,
        )
        .clicked()
        {
            self.error = None;
            self.dialog.pick_open(
                tr(
                    de,
                    (
                        "Portables Aufnahmeprojekt importieren",
                        "Import Portable Capture Project",
                    ),
                ),
                "capture.raptor-archive",
                "raptor-archive",
                filter,
                (s.project_epoch, ExportDialogAction::ImportPortable),
            );
        }
        ui.small(tr(de,("Der Import prüft alle Einträge und öffnet einen neuen .imported-Ordner neben dem Archiv. Vorhandene Ziele und doppelte Dateinamen werden abgelehnt.","Import verifies every entry and opens a new sibling .imported folder. Existing destinations and duplicate basenames are rejected.")));
        if let Some(report) = &s.capture_integrity_report {
            egui::CollapsingHeader::new(tr(
                de,
                (
                    "Integritätsbericht der Aufnahme",
                    "Capture Integrity Report",
                ),
            ))
            .default_open(true)
            .show(ui, |ui| {
                egui::ScrollArea::vertical()
                    .max_height(240.0)
                    .show(ui, |ui| {
                        ui.label(RichText::new(report).monospace());
                    });
            });
        } else {
            ui.small(tr(
                de,
                (
                    "Noch kein Integritätsbericht vorhanden.",
                    "No capture integrity report available yet.",
                ),
            ));
        }
    }
}
#[cfg(test)]
mod portable_ui_tests {
    use super::super::file_dialog::DialogResult;
    use super::*;
    #[test]
    fn new_project_requires_confirmation_for_the_same_epoch() {
        let mut panel = ExportPanel::default();
        let ctx = egui::Context::default();
        let mut commands = Vec::new();
        let mut snap = AppStateSnapshot::default();
        snap.project_epoch = 7;
        let mut click = |label: &str, snap: &AppStateSnapshot, commands: &mut Vec<UiCommand>| {
            let mut frame = |events| {
                let mut out = ctx.run_ui(egui::RawInput { events, ..Default::default() }, |ui| {
                    panel.poll_dialog(ui.ctx(), snap, commands);
                    panel.operation_ui(ui, &mut PanelCtx {
                        snap, commands, fit_node: &mut None, selected_points: 0,
                        interaction: &mut Default::default(),
                    }, Tool::ExportProject, true);
                });
                out.textures_delta.clear();
                out.shapes
            };
            for _ in 0..3 { frame(vec![]); }
            let pos = frame(vec![]).iter().find_map(|s| match &s.shape {
                egui::epaint::Shape::Text(t) if t.galley.text() == label => Some(t.visual_bounding_rect().center()),
                _ => None,
            }).unwrap_or_else(|| panic!("missing {label}"));
            for pressed in [true, false] {
                frame(vec![egui::Event::PointerMoved(pos), egui::Event::PointerButton {
                    pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
                }]);
            }
        };
        click("Neu", &snap, &mut commands);
        assert!(commands.is_empty(), "New must not immediately replace the project");
        click("Abbrechen", &snap, &mut commands);
        click("Neu", &snap, &mut commands);
        snap.project_epoch += 1;
        click("Neu", &snap, &mut commands);
        assert!(commands.is_empty());
        click("Projekt verwerfen", &snap, &mut commands);
        assert!(matches!(commands.as_slice(), [UiCommand::Project(ProjectCmd::DiscardProject { epoch: 8 })]));
    }

    #[test]
    fn german_operations_render_only_their_own_controls_without_dispatch() {
        let mut panel = ExportPanel::default();
        let snap = AppStateSnapshot::default();
        let mut commands = Vec::new();
        for (tool, expected, absent) in [
            (Tool::ExportObject, "Durchsuchen", "Projekt ("),
            (Tool::ExportProject, "Speichern", "Archiv importieren"),
            (Tool::Portable, "Archiv importieren", "Durchsuchen"),
        ] {
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| {
                panel.operation_ui(
                    ui,
                    &mut PanelCtx {
                        snap: &snap,
                        commands: &mut commands,
                        fit_node: &mut None,
                        selected_points: 0,
                        interaction: &mut Default::default(),
                    },
                    tool,
                    true,
                );
            });
            output.textures_delta.clear();
            let labels: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::epaint::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect();
            assert!(
                labels.iter().any(|label| label.contains(expected)),
                "{labels:?}"
            );
            assert!(!labels.iter().any(|label| label.contains(absent)));
            assert!(commands.is_empty() && !panel.dialog.is_open());
        }
    }

    #[test]
    fn archive_completion_rechecks_recording() {
        let mut panel = ExportPanel::default();
        let snap = AppStateSnapshot {
            recording_raw: true,
            ..Default::default()
        };
        let mut commands = Vec::new();
        panel.dialog.complete_for_test(DialogResult {
            path: Some("capture.raptor-archive".into()),
            payload: (snap.project_epoch, ExportDialogAction::ImportPortable),
        });
        panel.poll_dialog(&egui::Context::default(), &snap, &mut commands);
        assert!(commands.is_empty());
        assert!(panel.error.is_some());
    }

    #[test]
    fn only_supported_formats_are_reusable_and_restore_is_atomic() {
        let mut panel = ExportPanel::default();
        for format in ["ply", "stl", "obj", "glb", "dxf"] {
            let data = json!({"format":format});
            assert!(panel.restore(Tool::ExportObject, &data));
            assert_eq!(panel.parameters(Tool::ExportObject), data);
        }
        for bad in [
            json!({"format":"ply","path":"other"}),
            json!({"format":"e57"}),
            json!({"format":"3mf"}),
            Value::Null,
        ] {
            assert!(!panel.restore(Tool::ExportObject, &bad));
            assert_eq!(panel.format, ExportFormat::DxfCrossSection);
        }
        for tool in [Tool::ExportProject, Tool::Portable] {
            assert_eq!(panel.parameters(tool), Value::Null);
            assert!(!panel.restore(tool, &json!({"format":"ply"})));
        }
    }

    #[test]
    fn object_completion_is_single_use_and_bound_to_target_and_project() {
        use scan_api::ScannerBackend;
        let mut snap = scan_backend::MockScannerBackend::new().snapshot();
        let target = snap.scene[0].id;
        snap.scene[0].kind = SceneNodeKind::PointCloud;
        snap.active_node = Some(target);
        let epoch = snap.project_epoch;
        let mut panel = ExportPanel::default();
        let mut commands = Vec::new();
        let ctx = egui::Context::default();
        let mut complete = |snap: &AppStateSnapshot, format| {
            panel.dialog.complete_for_test(DialogResult {
                path: Some("part.ply".into()),
                payload: (epoch, ExportDialogAction::ExportNow { target, format }),
            });
            panel.poll_dialog(&ctx, snap, &mut commands);
            panel.poll_dialog(&ctx, snap, &mut commands);
            std::mem::take(&mut commands)
        };
        assert!(complete(&snap, ExportFormat::Stl).is_empty());
        snap.scene[0].kind = SceneNodeKind::Mesh;
        assert!(complete(&snap, ExportFormat::DxfCrossSection).is_empty());
        snap.scene[0].kind = SceneNodeKind::CrossSection;
        assert!(complete(&snap, ExportFormat::Ply).is_empty());
        snap.scene[0].kind = SceneNodeKind::PointCloud;
        snap.active_job = Some(scan_api::JobProgress {
            label: "Processing".into(),
            fraction: None,
        });
        assert!(!can_request_export(&snap, target));
        assert!(complete(&snap, ExportFormat::Ply).is_empty());
        snap.active_job = None;
        snap.active_node = None;
        assert!(!can_request_export(&snap, target));
        assert!(complete(&snap, ExportFormat::Ply).is_empty());
        snap.active_node = Some(target);
        snap.project_epoch += 1;
        assert!(complete(&snap, ExportFormat::Ply).is_empty());
        snap.project_epoch = epoch;
        assert!(
            matches!(complete(&snap,ExportFormat::Ply).as_slice(), [UiCommand::Project(ProjectCmd::ExportNode{target:id,format:ExportFormat::Ply,path})] if *id == target && path == &PathBuf::from("part.ply"))
        );
    }

    #[test]
    fn completed_capture_without_scene_can_be_saved_from_export_panel() {
        let mut snapshot = scan_api::AppStateSnapshot::default();
        assert!(!can_save_project(&snapshot));
        snapshot.capture_integrity_report =
            Some("Capture integrity: FAIL / INCOMPLETE\nRGB: MISSING".into());
        assert!(snapshot.scene.is_empty());
        assert!(
            can_save_project(&snapshot),
            "archived captures are project content even without geometry"
        );
    }

    #[test]
    fn headless_export_panel_polls_dialog_and_renders_integrity_report() {
        let mut panel = ExportPanel::default();
        let ctx = egui::Context::default();
        let snapshot = scan_api::AppStateSnapshot {
            capture_integrity_report: Some("RawRecordReplay: PASS; RGB: MISSING".into()),
            ..Default::default()
        };
        panel
            .dialog
            .complete_for_test(super::super::file_dialog::DialogResult {
                path: Some(PathBuf::from("offline.raptor-archive")),
                payload: (snapshot.project_epoch, ExportDialogAction::ExportPortable),
            });
        let mut commands = Vec::new();
        let mut fit_node = None;
        let mut interaction = crate::interaction::ViewportInteraction::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(800.0, 1800.0),
                )),
                ..Default::default()
            },
            |ui| {
                panel.poll_dialog(ui.ctx(), &snapshot, &mut commands);
                panel.operation_ui(
                    ui,
                    &mut PanelCtx {
                        snap: &snapshot,
                        commands: &mut commands,
                        fit_node: &mut fit_node,
                        selected_points: 0,
                        interaction: &mut interaction,
                    },
                    Tool::Portable,
                    false,
                );
            },
        );
        output.textures_delta.clear(); // Headless test intentionally has no renderer.
        assert!(
            matches!(&commands[0],UiCommand::Project(ProjectCmd::ExportPortable {out,..}) if out==&PathBuf::from("offline.raptor-archive"))
        );
        let rendered: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::epaint::Shape::Text(t) => Some(t.galley.text().to_string()),
                _ => None,
            })
            .collect();
        assert!(
            rendered.iter().any(|t| t.contains("Export Portable")),
            "{rendered:?}"
        );
        assert!(rendered.iter().any(|t| t.contains("Import Portable")));
        assert!(
            rendered
                .iter()
                .any(|t| t.contains("RawRecordReplay: PASS; RGB: MISSING"))
        );
    }

    #[test]
    fn portable_ui_save_export_relocate_import_open_replays_original_artifacts() {
        use scan_api::ScannerBackend;
        use scan_io::{derived::*, project::*, raw_recording::*};
        use std::{fs::File, io::BufReader};
        let root = std::env::temp_dir().join(format!("portable-ui-e2e-{}", std::process::id()));
        // All generated data is synthetic and isolated from user captures.
        std::fs::create_dir(&root).unwrap();
        let original = root.join("original");
        let relocated = root.join("unrelated-relocation");
        std::fs::create_dir(&original).unwrap();
        std::fs::create_dir(&relocated).unwrap();
        let raw = original.join("synthetic.raptor-raw");
        let raw_record = RawRecord {
            kind: StreamKind::Ir1,
            width: 2,
            height: 1,
            fourcc: u32::from_le_bytes(*b"GREY"),
            sequence: 7,
            timestamp_us: 100,
            payload: vec![17, 29],
        };
        let mut writer = RawWriter::create(File::create(&raw).unwrap()).unwrap();
        writer.write_record(&raw_record).unwrap();
        writer.write_end_record(101).unwrap();
        drop(writer);
        let raw_before = std::fs::read(&raw).unwrap();
        let derived = raw.with_extension("raptor-derv");
        let frame = DerivedRecord::Frame(FrameDerived {
            frame_seq: 7,
            timestamp_us: 100,
            pose: [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.],
            tracking_quality: 0.8,
            points: vec![[1., 2., 3.]],
            normals: vec![[0., 0., 1.]],
            sigmas_mm: vec![],
        });
        let mut writer = DerivedWriter::create(
            File::create(&derived).unwrap(),
            &RawReference {
                name: "synthetic.raptor-raw".into(),
                size_bytes: raw_before.len() as u64,
                crc32: crc32(&raw_before),
            },
        )
        .unwrap();
        writer.write_record(&frame).unwrap();
        writer.finish().unwrap();
        let derived_before = std::fs::read(&derived).unwrap();
        let report = scan_io::capture_integrity::inspect_capture(&raw, Some(&derived))
            .unwrap()
            .to_text();
        assert!(report.contains("RGB: MISSING"));
        assert!(report.contains("UNKNOWN sigma=1"));
        std::fs::write(raw.with_extension("integrity.txt"), &report).unwrap();
        let mut backend = scan_backend::MockScannerBackend::new();
        let seed = original.join("seed.raptor-proj");
        backend
            .send(UiCommand::Project(ProjectCmd::SaveProject(seed.clone())))
            .unwrap();
        let (mut project, _) =
            RaptorProject::load_with_metadata(BufReader::new(File::open(&seed).unwrap())).unwrap();
        assert!(!project.nodes.is_empty());
        for id in [21, 22] {
            project.nodes[0].iterations.push(ProjectIteration {
                id,
                created_us: 100 + id as i64,
                algorithm: "capture-rc/1:synthetic-ui-routing-fixture".into(),
                calibration_ref: "synthetic-test-context-not-hardware".into(),
                source_raw: Some(raw.to_str().unwrap().into()),
                goals: [0.; 8],
                vertex_count: 1,
                face_count: 0,
                deviation_rms_mm: 0.,
                edge_dihedral_deg: 0.,
                detail: None,
            });
        }
        project
            .save_with_metadata(
                File::create(&seed).unwrap(),
                &ProjectCaptureMetadata {
                    // Capture RC projects record explicit artifact ownership.
                    // Do not rely on filename inference that would also attach
                    // unrelated preexisting sidecars after publication failure.
                    dependencies: vec![
                        scan_io::project::ProjectDependency {
                            path: raw.to_str().unwrap().into(),
                            kind: scan_io::archive::ArchiveEntryKind::RawRecording,
                        },
                        scan_io::project::ProjectDependency {
                            path: derived.to_str().unwrap().into(),
                            kind: scan_io::archive::ArchiveEntryKind::Derived,
                        },
                        scan_io::project::ProjectDependency {
                            path: raw.with_extension("integrity.txt").to_str().unwrap().into(),
                            kind: scan_io::archive::ArchiveEntryKind::Other,
                        },
                    ],
                    integrity_report: Some(report.clone()),
                    color_keyframes: Vec::new(),
                    cylinders: Vec::new(),
                },
            )
            .unwrap();
        let mut panel = ExportPanel::default();
        let ctx = egui::Context::default();
        let mut route = |action, path: PathBuf, backend: &mut scan_backend::MockScannerBackend| {
            let snapshot = backend.snapshot();
            panel.dialog.complete_for_test(DialogResult {
                path: Some(path),
                payload: (snapshot.project_epoch, action),
            });
            let mut commands = Vec::new();
            panel.poll_dialog(&ctx, &snapshot, &mut commands);
            assert_eq!(commands.len(), 1);
            for command in commands {
                backend.send(command).unwrap();
            }
        };
        backend.send(UiCommand::Project(ProjectCmd::OpenProject(seed))).unwrap();
        let saved = original.join("saved.raptor-proj");
        route(ExportDialogAction::SaveProject, saved.clone(), &mut backend);
        let archive = original.join("portable.raptor-archive");
        route(
            ExportDialogAction::ExportPortable,
            archive.clone(),
            &mut backend,
        );
        assert_eq!(backend.snapshot().project_path.as_ref(), Some(&saved));
        assert_eq!(std::fs::read(&raw).unwrap(), raw_before);
        assert_eq!(std::fs::read(&derived).unwrap(), derived_before);
        let moved = relocated.join("moved.raptor-archive");
        std::fs::rename(archive, &moved).unwrap();
        std::fs::remove_dir_all(&original).unwrap();
        route(ExportDialogAction::ImportPortable, moved, &mut backend);
        let imported = backend.snapshot().project_path.unwrap();
        backend.send(UiCommand::Project(ProjectCmd::OpenProject(imported.clone()))).unwrap();
        let (project, metadata) =
            RaptorProject::load_with_metadata(File::open(&imported).unwrap()).unwrap();
        assert_eq!(metadata.integrity_report.as_deref(), Some(report.as_str()));
        assert_eq!(
            backend.snapshot().capture_integrity_report.as_deref(),
            Some(report.as_str())
        );
        assert_eq!(
            project.nodes[0]
                .iterations
                .iter()
                .map(|i| i.id)
                .collect::<Vec<_>>(),
            vec![21, 22]
        );
        assert!(
            project.nodes[0]
                .iterations
                .iter()
                .all(|i| i.source_raw.as_deref() == Some("synthetic.raptor-raw")
                    && i.calibration_ref == "synthetic-test-context-not-hardware")
        );
        let imported_dir = imported.parent().unwrap();
        assert_eq!(metadata.dependencies.len(), 3);
        for dep in &metadata.dependencies {
            assert!(imported_dir.join(&dep.path).is_file());
        }
        assert_eq!(
            std::fs::read(imported_dir.join("synthetic.raptor-raw")).unwrap(),
            raw_before
        );
        assert_eq!(
            std::fs::read(imported_dir.join("synthetic.raptor-derv")).unwrap(),
            derived_before
        );
        let mut reader =
            RawReader::open(File::open(imported_dir.join("synthetic.raptor-raw")).unwrap())
                .unwrap();
        assert_eq!(reader.next_record().unwrap(), Some(raw_record));
        assert_eq!(
            reader.next_record().unwrap().unwrap().kind,
            StreamKind::RecordingEnd
        );
        assert!(reader.next_record().unwrap().is_none());
        let mut reader =
            DerivedReader::open(File::open(imported_dir.join("synthetic.raptor-derv")).unwrap())
                .unwrap();
        assert_eq!(reader.next_record().unwrap(), Some(frame));
        assert!(reader.next_record().unwrap().is_none());
        let replay = scan_io::capture_integrity::inspect_capture(
            &imported_dir.join("synthetic.raptor-raw"),
            Some(&imported_dir.join("synthetic.raptor-derv")),
        )
        .unwrap();
        assert!(
            replay.raw_record_replay_passed
                && replay.derived.replay_passed
                && replay.derived.raw_reference_matches
        );
        assert!(
            !replay.passed(),
            "missing streams/unknown sigma must remain visible after relocation"
        );
        println!(
            "headless egui dialog→UI command→mock backend save/export/relocate/import/open + raw/derived record replay: {}",
            root.display()
        );
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn portable_native_dialog_result_routes_real_backend_commands_and_cancel_is_noop() {
        let mut panel = ExportPanel::default();
        let mut commands = Vec::new();
        let path = PathBuf::from("/chosen/session.raptor-archive");
        panel.apply_dialog_result(
            &AppStateSnapshot::default(),
            DialogResult {
                path: Some(path.clone()),
                payload: (
                    AppStateSnapshot::default().project_epoch,
                    ExportDialogAction::ExportPortable,
                ),
            },
            &mut commands,
        );
        assert!(
            matches!(&commands[0], UiCommand::Project(ProjectCmd::ExportPortable {out,extras}) if out==&path && extras.is_empty())
        );
        panel.apply_dialog_result(
            &AppStateSnapshot::default(),
            DialogResult {
                path: Some(path.clone()),
                payload: (
                    AppStateSnapshot::default().project_epoch,
                    ExportDialogAction::ImportPortable,
                ),
            },
            &mut commands,
        );
        assert!(matches!(&commands[1], UiCommand::Project(ProjectCmd::OpenProject(p)) if p==&path));
        panel.apply_dialog_result(
            &AppStateSnapshot::default(),
            DialogResult {
                path: None,
                payload: (
                    AppStateSnapshot::default().project_epoch,
                    ExportDialogAction::ExportPortable,
                ),
            },
            &mut commands,
        );
        assert_eq!(commands.len(), 2);
    }
}
