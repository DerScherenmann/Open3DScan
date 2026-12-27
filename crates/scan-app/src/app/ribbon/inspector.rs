//! One operation session, independent of how its controls are hosted.
use super::*;
use crate::preferences::Language;
use Tool::*;
use serde_json::Value;
use std::collections::HashMap;

struct Session {
    tool: Tool,
    target: (u64, Option<SceneNodeId>),
    baseline: Value,
}
#[derive(Default)]
pub(super) struct Inspector {
    session: Option<Session>,
    presets: presets::Presets,
    drafts: HashMap<Tool, Value>,
    previous_target: Option<(u64, Option<SceneNodeId>)>,
    pending_clear: Option<(u64, SceneNodeId)>,
    error: Option<String>,
}
#[derive(Clone, Copy)]
enum Intent {
    SelectMatches,
    Apply,
    Ok,
    Cancel,
    Close,
}

// A panel owns its values and validation. Only the inspector controls the session lifetime.
macro_rules! panel {
    ($app:expr,$tool:expr,$method:ident($($arg:expr),*),$other:expr) => {
        match $tool.owner() {
            Owner::Edit => $app.edit_panel.$method($($arg),*),
            Owner::Align => $app.align_panel.$method($($arg),*),
            Owner::Mesh => $app.mesh_panel.$method($($arg),*),
            Owner::Metrology => $app.metrology_panel.$method($($arg),*),
            Owner::Export => $app.export_panel.$method($($arg),*),
            Owner::Shell | Owner::Special | Owner::Scan => $other,
        }
    };
}
impl RaptorStudioApp {
    pub(crate) fn inspected_tool(&self) -> Option<Tool> {
        self.ribbon.inspector.session.as_ref().map(|op| op.tool)
    }
    pub(crate) fn preset_modal(&self) -> bool {
        self.ribbon.inspector.presets.modal()
    }
    fn values(&self, t: Tool) -> Value {
        panel!(
            self,
            t,
            parameters(t),
            if t == Manual {
                self.interaction.hole_tool.parameters()
            } else {
                Value::Null
            }
        )
    }
    fn restore_values(&mut self, t: Tool, values: &Value) -> bool {
        panel!(
            self,
            t,
            restore(t, values),
            t == Manual && self.interaction.hole_tool.restore(values)
        )
    }
    pub(super) fn begin_operation(
        &mut self,
        t: Tool,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
    ) {
        if let Some(values) = self.ribbon.inspector.drafts.remove(&t) {
            self.restore_values(t, &values);
        }
        self.ribbon.inspector.session = Some(Session {
            tool: t,
            target: (s.project_epoch, s.active_node),
            baseline: self.values(t),
        });
        if s.selection_tool != SelectionTool::None && !matches!(t, Selection | DeletePoints) {
            commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                SelectionTool::None,
            )));
        }
        match t {
            Base => self.interaction.single_pick_mode = SinglePickMode::CoordThreePoint,
            Cylinder | Plane => {
                self.interaction.surface = Default::default();
                self.interaction.surface.plane = t == Plane;
                self.interaction.single_pick_mode = SinglePickMode::MetrologyCyl;
            }
            Manual => self.interaction.hole_tool.active = true,
            _ => {}
        }
    }
    pub(crate) fn finish_operation(
        &mut self,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        revert: bool,
    ) {
        let Some(op) = self.ribbon.inspector.session.take() else {
            return;
        };
        let t = op.tool;
        let values = if revert { op.baseline } else { self.values(t) };
        let mut ctx = PanelCtx {
            snap: s,
            commands,
            fit_node: &mut None,
            selected_points: 0,
            interaction: &mut self.interaction,
        };
        let first = ctx.commands.len();
        panel!(self, t, cancel_operation(t, &mut ctx), ());
        if matches!(t, Quality | Outliers | Islands)
            && s.active_job.is_some()
            && let Some(UiCommand::Edit(EditCmd::ClearSelection { target })) = commands.get(first)
        {
            // Escape/close can arrive before the worker publishes the preview.
            self.ribbon.inspector.pending_clear = Some((s.project_epoch, *target));
            commands.remove(first);
        }
        self.interaction.hole_tool.close();
        self.interaction.cancel_single_pick();
        self.interaction.preview_transform = None;
        self.interaction.feature_overlay = None;
        self.interaction.precision_overlay = None;
        self.interaction.force_grid = false;
        self.interaction.split_align.active = false;
        self.interaction.coord_pick_points.clear();
        self.interaction.floor_pick_points.clear();
        self.ribbon.inspector.presets.clear();
        self.ribbon.inspector.error = None;
        if reusable(&values) {
            if revert {
                self.restore_values(t, &values);
            }
            // Resolution and gap controls share backing fields across these tools.
            // Other panels can still receive external preset edits after Cancel.
            if !revert || matches!(t, Generate | Reconstruct | Precision | Features) {
                self.ribbon.inspector.drafts.insert(t, values);
            }
        }
    }
    pub(crate) fn sync_operation(&mut self, s: &AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        if s.active_job.is_none()
            && let Some((epoch, target)) = self.ribbon.inspector.pending_clear.take()
            && epoch == s.project_epoch
            && s.scene.iter().any(|node| node.id == target)
        {
            commands.push(UiCommand::Edit(EditCmd::ClearSelection { target }));
        }
        let target = (s.project_epoch, s.active_node);
        if self
            .ribbon
            .inspector
            .previous_target
            .replace(target)
            .is_some_and(|old| old != target)
        {
            self.interaction.selected_markers.clear();
        }
        if self
            .ribbon
            .inspector
            .session
            .as_ref()
            .is_some_and(|op| op.target != target)
        {
            self.finish_operation(s, commands, false);
        }
    }
    pub(crate) fn inspector_ui(
        &mut self,
        ui: &mut Ui,
        s: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        fit_node: &mut Option<SceneNodeId>,
        selected_points: usize,
    ) {
        let Some(t) = self.inspected_tool() else {
            ui.separator();
            ui.weak(
                self.settings
                    .tr("Werkzeug oben auswählen", "Choose a tool above"),
            );
            return;
        };
        let de = self.settings.saved.language == Language::Deutsch;
        let filter = matches!(t, Quality | Outliers | Islands);
        let no_quality = t == Quality
            && s.active_node
                .and_then(|id| self.backend.point_cloud_buffer(id))
                .is_some_and(|cloud| {
                    cloud
                        .quality
                        .as_ref()
                        .is_none_or(|q| q.len() != cloud.positions.len())
                });
        let title = self.text(t.item().label);
        let mut open = true;
        let mut intent = None;
        let floating = self.settings.saved.floating_tools;
        let mut contents = |ui: &mut Ui| {
            // A release over Apply must still refer to the step shown on pointer-down.
            let step = if matches!(t, Balance | FusionCloud) {
                crate::panels::edit::balance_timeline(s).map(|timeline| timeline.cursor)
            } else {
                None
            };
            ui.push_id((t, s.project_epoch, s.active_node, step, s.active_cloud_revision), |ui| {
                if !floating {
                    ui.separator();
                    ui.strong(title);
                }
                if no_quality {
                    ui.label(self.settings.tr("Keine gültigen Qualitätswerte in dieser Punktwolke.", "This cloud has no valid quality data."));
                    if ui.button(self.settings.tr("Schließen", "Close")).clicked() {
                        intent = Some(Intent::Cancel);
                    }
                    return;
                }
                let height = (ui.available_height() - if filter { 88. } else { 44. }).max(60.);
                ScrollArea::vertical()
                    .id_salt("operation_body")
                    .auto_shrink([false, false])
                    .max_height(height)
                    .show(ui, |ui| {
                        // Guided tools dispatch from their body, bypassing Apply.
                        // Never draw an active whole-node action over a point ROI.
                        if crate::panels::edit::EditPanel::needs_subcloud(t)
                            && let Some(reason) = self.edit_panel.scope_block_reason(s, t, selected_points, de)
                        {
                            self.interaction.cancel_single_pick();
                            ui.strong(reason);
                            let mut ctx = PanelCtx {
                                snap: s, commands, fit_node, selected_points, interaction: &mut self.interaction,
                            };
                            self.edit_panel.operation_ui(ui, &mut ctx, Selection, de);
                            return;
                        }
                        let current = self.values(t);
                        if reusable(&current)
                            && let Some(data) =
                                self.ribbon.inspector.presets.ui(ui, t, &current, de)
                        {
                            if !self.restore_values(t, &data) {
                                self.ribbon.inspector.presets.clear();
                                self.ribbon.inspector.error = Some(
                                    self.settings
                                        .tr("Vorlage ist ungültig", "Invalid preset")
                                        .into(),
                                );
                            } else {
                                self.ribbon.inspector.error = None;
                            }
                        }
                        if let Some(n) = s.scene.iter().find(|n| Some(n.id) == s.active_node) {
                            ui.add(
                                egui::Label::new(format!(
                                    "{} · {}",
                                    self.settings.tr("Aktiv", "Active"),
                                    n.name
                                ))
                                .truncate(),
                            );
                        }
                        let mut ctx = PanelCtx {
                            snap: s,
                            commands,
                            fit_node,
                            selected_points,
                            interaction: &mut self.interaction,
                        };
                        panel!(
                            self,
                            t,
                            operation_ui(ui, &mut ctx, t, de),
                            match t {
                                Bake => self.texture_panel.ui(ui, &mut ctx, de),
                                Manual => ctx.interaction.hole_tool.controls(
                                    ui,
                                    s.active_node.and_then(|id| self.backend.mesh_buffer(id)),
                                    de
                                ),
                                _ => {}
                            }
                        );
                        let values = self.values(t);
                        self.ribbon.inspector.presets.sync(t, &values);
                        if let Some(err) = &self.ribbon.inspector.error {
                            ui.colored_label(STATUS_YELLOW, err);
                        }
                    });
                ui.separator();
                if filter {
                    ui.small(self.settings.tr("Nur im angezeigten Bereich: Treffer auswählen oder löschen.", "Select or delete matches only within the indicated scope."));
                }
                let specialized = t.interaction() == Interaction::Guided;
                ui.horizontal_wrapped(|ui| {
                    if specialized {
                        if ui.button(self.settings.tr("Schließen", "Close")).clicked() {
                            intent = Some(Intent::Close);
                        }
                        return;
                    }
                    let reason = if t == Smooth {
                        self.mesh_panel.smooth_target(s).err()
                    } else {
                        self.missing_for_apply(t, s)
                    };
                    let reason = reason.or_else(|| self.edit_panel.scope_block_reason(s, t, selected_points, de).map(str::to_owned));
                    let ready = reason.is_none()
                        && (!filter || !commands.iter().any(|cmd| matches!(cmd, UiCommand::Edit(_))))
                        && s.active_job.is_none()
                        && !matches!(
                            s.device.session_state,
                            ScanSessionState::Scanning | ScanSessionState::Paused
                        );
                    if filter || t == DeletePoints {
                        if filter && ui.add_enabled(ready, Button::new(self.settings.tr("Treffer auswählen", "Select matches"))).clicked() {
                            intent = Some(Intent::SelectMatches);
                        }
                        let delete = if filter {
                            self.settings.tr("Treffer löschen", "Delete matches")
                        } else {
                            self.settings.tr("Auswahl löschen", "Delete selection")
                        };
                        if ui.add_enabled(ready && (filter || selected_points > 0), Button::new(egui::RichText::new(delete).color(crate::theme::STATUS_RED))).clicked() {
                            intent = Some(Intent::Ok);
                        }
                        if ui.button(self.settings.tr("Abbrechen", "Cancel")).clicked() {
                            intent = Some(Intent::Cancel);
                        }
                        return;
                    }
                    for (label, choice) in [
                        ("OK", Intent::Ok),
                        (self.settings.tr("Anwenden", "Apply"), Intent::Apply),
                    ] {
                        if ui
                            .add_enabled(ready, Button::new(label))
                            .on_disabled_hover_text(
                                reason
                                    .as_deref()
                                    .unwrap_or(self.settings.tr("Bitte warten", "Please wait")),
                            )
                            .clicked()
                        {
                            intent = Some(choice);
                        }
                    }
                    if ui.button(self.settings.tr("Abbrechen", "Cancel")).clicked() {
                        intent = Some(Intent::Cancel);
                    }
                });
            });
        };
        if floating {
            let screen = ui.ctx().content_rect();
            egui::Window::new(title)
                .id(egui::Id::unique("studio.operation"))
                .open(&mut open)
                .collapsible(false)
                .resizable(true)
                .default_pos(pos2((screen.right() - 670.).max(20.), 165.))
                .default_size(vec2(334., 410.))
                .min_size(vec2(255., 160.))
                .show(ui.ctx(), contents);
        } else {
            contents(ui);
        }
        if !open {
            intent = Some(Intent::Cancel);
        }
        match intent {
            Some(Intent::Cancel) => self.finish_operation(s, commands, true),
            Some(Intent::Close) => self.finish_operation(s, commands, false),
            Some(Intent::SelectMatches | Intent::Apply | Intent::Ok) => {
                if self.missing_for_apply(t, s).is_some()
                    || self.edit_panel.scope_block_reason(s, t, selected_points, de).is_some()
                    || commands
                        .iter()
                        .any(|c| matches!(c, UiCommand::Scene(SceneCmd::SelectNode(_))))
                {
                    return;
                }
                if matches!(intent, Some(Intent::SelectMatches)) {
                    if self.edit_panel.select_matches(t, s, selected_points, commands) {
                        self.finish_operation(s, commands, false);
                    }
                    return;
                }
                let mut ctx = PanelCtx {
                    snap: s,
                    commands,
                    fit_node,
                    selected_points,
                    interaction: &mut self.interaction,
                };
                let applied = panel!(
                    self,
                    t,
                    apply_operation(&mut ctx, t),
                    match (t, s.active_node) {
                        (Bake, Some(target)) => {
                            commands.push(UiCommand::Mesh(scan_api::MeshCmd::ComputeTexture {
                                target,
                            }));
                            true
                        }
                        (Manual, Some(id)) => self
                            .backend
                            .mesh_buffer(id)
                            .is_some_and(|mesh| self.interaction.hole_tool.apply(mesh, commands)),
                        _ => false,
                    }
                );
                if !applied {
                    self.ribbon.inspector.error = Some(
                        self.settings
                            .tr(
                                "Auswahl und Parameter prüfen.",
                                "Check selection and parameters.",
                            )
                            .into(),
                    );
                    return;
                }
                self.ribbon.inspector.error = None;
                if matches!(intent, Some(Intent::Ok)) {
                    self.finish_operation(s, commands, false);
                } else {
                    let values = self.values(t);
                    if let Some(op) = &mut self.ribbon.inspector.session {
                        op.baseline = values;
                    }
                }
            }
            None => {}
        }
    }
}
fn reusable(data: &Value) -> bool {
    data.as_object().is_some_and(|o| !o.is_empty())
}
