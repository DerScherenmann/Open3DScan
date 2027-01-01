use super::*;
use Tool::*;

impl RaptorStudioApp {
    pub(crate) fn missing(&self, t: Tool, s: &AppStateSnapshot) -> Option<String> {
        let tr = |de, en| self.settings.tr(de, en).to_owned();
        if capture_active(s) && t.owner() == Owner::Scan && !matches!(t, Exposure | ScanDiagnostics) {
            return Some(tr("Zuerst Aufnahme beenden", "Stop capture first"));
        }
        if t.owner() == Owner::Scan && self.stage != WorkflowStage::Scan {
            return Some(tr("Nur im Scanmodus", "Scan mode only"));
        }
        if capture_active(s)
            && !matches!(t.owner(), Owner::Scan)
            && !matches!(t, Fit | Grid | ResetView)
        {
            return Some(tr("Zuerst Aufnahme beenden", "Stop capture first"));
        }
        // Raw reconstruction reads a recording, not the selected scene node.
        #[cfg(feature = "experimental-t14")]
        if t == Reconstruct
            && s.active_job.is_none()
            && !matches!(
                s.device.session_state,
                ScanSessionState::Scanning | ScanSessionState::Paused
            )
        {
            return None;
        }
        if matches!(t, Generate | SmoothFusion | FusionCloud) && !s.cloud_sources.is_empty() {
            return self.cloud_unavailable(t,s);
        }
        self.missing_for_apply(t, s)
    }

    pub(crate) fn missing_for_apply(&self, t: Tool, s: &AppStateSnapshot) -> Option<String> {
        let tr = |de, en| self.settings.tr(de, en).to_owned();
        let de = self.settings.saved.language == crate::preferences::Language::Deutsch;
        let target = |kind| crate::panels::edit::localized_target(s, kind, de);
        if matches!(t, Generate | SmoothFusion | FusionCloud) && !s.cloud_sources.is_empty() {
            if self.inspected_tool() != Some(t) || self.bound_cloud().is_none() {
                return Some(tr("Quellpunktwolke wählen", "Choose a source cloud"));
            }
            return self.missing(t, s);
        }
        let selected = s.scene.iter().any(|n| Some(n.id) == s.active_node);
        let mesh = || crate::hole_tool::HoleTool::target(s);
        match t {
            Grid | ResetView | Coordinates | Multi | Register | Merge | ImportCad | Reports
            | Variants | Deviation | Features | Precision => None,
            CaptureMode | Device | CaptureSetup | Exposure | Fusion | MarkerMap | ScanProfiles | ScanDiagnostics
            | ExportProject | Portable | Preferences | Diagnostics => None,
            ExportObject => (!selected).then(|| tr("Objekt wählen", "Select an object")),
            CalibrationWizard => (!crate::calibration_library::can_open(s)).then(|| {
                tr(
                    "Verifizierten, inaktiven Scanner auswählen",
                    "Select a verified idle scanner",
                )
            }),
            Decimate => target(SceneNodeKind::Mesh).err(),
            Fit => (!selected).then(|| tr("Objekt wählen", "Select an object")),
            Paint => crate::paint::target(s, de).err().map(str::to_owned),
            Undo | Redo => (!(if t == Undo { s.can_undo } else { s.can_redo }))
                .then(|| tr("Kein Eintrag", "No history entry")),
            Smooth => target(SceneNodeKind::Mesh).err(),
            SolidCopy => crate::panels::edit::copy_target(s, SceneNodeKind::Mesh, de).err(),
            SmoothFusion | FusionCloud => target(SceneNodeKind::PointCloud).err(),
            CloneCloud => target(SceneNodeKind::PointCloud).err().or_else(|| {
                (!s.cloud_originals.iter().any(|o| Some(o.node) == s.active_node))
                    .then(|| tr("Kein Ausgangsstand verfügbar", "No original available"))
            }),
            Fill | Manual
                if mesh().is_none()
                    || (t == Manual
                        && mesh()
                            .and_then(|n| self.backend.mesh_buffer(n.id))
                            .is_none()) =>
            {
                Some(tr("Bearbeitbares Netz wählen", "Select an editable mesh"))
            }
            Fill | Manual | Bake => target(SceneNodeKind::Mesh).err(),
            UV | Color | Matcap | Solid => (!s
                .scene
                .iter()
                .any(|n| n.kind == SceneNodeKind::Mesh && n.triangle_count > 0))
            .then(|| tr("Netz erforderlich", "Requires a mesh")),
            Generate if self.mesh_panel.precision_open() => {
                Some(tr("Präzisionsdialog schließen", "Close precision dialog"))
            }
            Balance => target(SceneNodeKind::PointCloud).err().or_else(|| {
                crate::panels::edit::balance_timeline(s).is_none().then(|| {
                    tr("Punktwolke mit Messzeitleiste wählen", "Select a cloud with a scan timeline")
                })
            }),
            BoxPick | Lasso | Brush | ConnectedBody | Clear | Invert | Generate | Outliers | Reconstruct
            | Selection | DeletePoints | DeleteMarkers | Islands | Quality | Floor => {
                target(SceneNodeKind::PointCloud).err()
            }
            Datum => Some(self.text(Datum.item().tip).into()),
            Base | Transform | Cylinder | Plane | Sphere | FitCylinder | Cone | Section
            | Heatmap => (!selected
                || s.active_job.is_some()
                || !s.scene.iter().any(|n| {
                    Some(n.id) == s.active_node
                        && (t != Heatmap || n.vertex_count > 0)
                        && matches!(n.kind, SceneNodeKind::PointCloud | SceneNodeKind::Mesh)
                }))
            .then(|| {
                tr(
                    "Punktwolke oder Netz wählen und Verarbeitung abwarten",
                    "Select a cloud or mesh and wait for processing",
                )
            }),
        }
    }
    pub(crate) fn execute_tool(
        &mut self,
        t: Tool,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        fit: &mut Option<SceneNodeId>,
    ) {
        if self.missing(t, s).is_some() {
            return;
        }
        if t == Paint && self.inspected_tool() == Some(Paint) {
            return; // A second click must not silently replace uncommitted strokes.
        }
        if matches!(t, Preferences | Diagnostics) {
            use crate::settings_nav::Page;
            self.settings.begin_page(if t == Preferences { Page::Look } else { Page::System });
            return;
        }
        if t == CaptureMode {
            self.scan_panel.open_gallery(s, self.settings.saved.capture);
            return;
        }
        if t.interaction() == Interaction::Live {
            self.select_scan_section(t);
            return;
        }
        if t.interaction() == Interaction::Wizard {
            self.open_calibration(s, commands);
            return;
        }
        if let Some(stage) = t.stage() {
            self.set_stage(stage, s, commands);
            if self.stage != stage {
                return;
            }
            if stage == WorkflowStage::Export {
                self.ribbon.export_tool = Some(t);
            }
        }
        // Preview and regular selection share the same mask. Do not clear the
        // mask while transferring it to a selection command or delete confirmation.
        if matches!(
            t,
            DeletePoints | Selection | Invert | Clear | BoxPick | Lasso | Brush | ConnectedBody
        ) {
            self.edit_panel.keep_selection();
        }
        if !matches!(t, Fit | Grid | ResetView | UV | Color | Matcap | Solid) {
            self.finish_operation(s, commands, false);
        }
        match t {
            CloneCloud => {
                if let Some(node) = s.active_node {
                    commands.push(UiCommand::Project(scan_api::ProjectCmd::CloneOriginal {
                        node, epoch: s.project_epoch,
                    }));
                }
            }
            Fit => *fit = s.active_node,
            Grid => self.viewport.show_grid = !self.viewport.show_grid,
            ResetView => self.viewport.reset_camera(s),
            Undo | Redo => commands.push(UiCommand::Scene(if t == Undo {
                SceneCmd::Undo
            } else {
                SceneCmd::Redo
            })),
            UV | Color | Matcap | Solid => {
                commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(match t {
                    UV => ShadingMode::Textured,
                    Color => ShadingMode::VertexColor,
                    Matcap => ShadingMode::Matcap,
                    _ => ShadingMode::Solid,
                })))
            }
            BoxPick | Lasso | Brush | ConnectedBody => {
                let tool = match t {
                    BoxPick => SelectionTool::Box,
                    ConnectedBody => SelectionTool::ConnectedBody,
                    Lasso => SelectionTool::Lasso,
                    _ => SelectionTool::Brush {
                        radius_px: self.viewport.brush_radius_px,
                    },
                };
                commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                    if std::mem::discriminant(&s.selection_tool) == std::mem::discriminant(&tool) {
                        SelectionTool::None
                    } else {
                        tool
                    },
                )));
            }
            Clear | Invert => {
                let Some(target) = s.active_node else { return };
                commands.push(UiCommand::Edit(if t == Clear {
                    EditCmd::ClearSelection { target }
                } else {
                    EditCmd::InvertSelection { target }
                }));
            }
            _ => self.begin_operation(t, s, commands),
        }
    }
}
