//! One operation session, independent of how its controls are hosted.
use super::*;
use crate::preferences::Language;
use Tool::*;
use serde_json::Value;
use std::collections::HashMap;

mod cloud;
use scan_api::CloudSourceInfo;
struct Session {
    cloud: Option<CloudSourceInfo>,
    independent: bool,
    tool: Tool,
    target: (u64, Option<SceneNodeId>),
    baseline: Value,
}
#[derive(Default)]
pub(super) struct Inspector {
    session: Option<Session>,
    last_cloud: HashMap<Tool,(u64,CloudSourceInfo)>,
    presets: presets::Presets,
    drafts: HashMap<Tool, Value>,
    previous_target: Option<(u64, Option<SceneNodeId>)>,
    reviewed_outliers: Option<(Option<u64>, Value)>,
    pending_clear: Option<(u64, SceneNodeId)>,
    pending_paint: Option<(u64, UiCommand)>,
    pending_smoothing: Option<(u64, Option<CloudSourceInfo>, UiCommand)>,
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
        if matches!(t, Cylinder | Plane) {
            let mut values = self.metrology_panel.parameters(t);
            let pick = &self.interaction.surface;
            values["search"] = serde_json::json!({"multi":pick.multi,"automatic":pick.automatic});
            return values;
        }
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
        if matches!(t, Cylinder | Plane) {
            let Some(mut recipe) = values.as_object().cloned() else { return false };
            let (multi, automatic) = match recipe.remove("search") {
                None if t == Cylinder => (false, 0), // Build 114 cylinder recipe
                Some(Value::Object(search)) if search.len() == 2 => {
                    match (search.get("multi").and_then(Value::as_bool),
                           search.get("automatic").and_then(Value::as_u64)) {
                        (Some(multi), Some(n @ 0..=16)) => (multi, n as u8),
                        _ => return false,
                    }
                }
                _ => return false,
            };
            if !self.metrology_panel.restore(t, &Value::Object(recipe)) {
                return false;
            }
            let pick = &mut self.interaction.surface;
            if pick.multi != multi {
                pick.seeds.clear();
                pick.source = None;
            }
            pick.multi = multi;
            pick.automatic = automatic;
            return true;
        }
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
        if matches!(t, Cylinder | Plane) {
            self.interaction.surface = Default::default();
            self.interaction.surface.plane = t == Plane;
        }
        if let Some(values) = self.ribbon.inspector.drafts.remove(&t) {
            self.restore_values(t, &values);
        }
        self.ribbon.inspector.session = Some(Session {
            tool: t,
            independent: cloud::supported(t) && !s.cloud_sources.is_empty(),
            cloud: if cloud::supported(t) { self.cloud_choice(t, s) } else { None },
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
                self.interaction.single_pick_mode = SinglePickMode::MetrologyCyl;
            }
            Paint => crate::paint::begin(&self.egui_ctx, s),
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
        if t == Paint && let Some(discard) = crate::paint::close(&self.egui_ctx, s) {
            if s.active_job.is_some() || capture_active(s) {
                self.ribbon.inspector.pending_paint = Some((s.project_epoch, discard));
            } else {
                commands.push(discard);
            }
        }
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
        if let Some(info) = op.cloud {
            if op.target.0 == s.project_epoch && !capture_active(s) && cloud::valid(s, t, info) {
                cloud::wrap(&mut commands[first..], s.project_epoch, info);
                if !revert {
                    self.ribbon.inspector.last_cloud.insert(t, (s.project_epoch, info));
                }
            } else if t == SmoothFusion || op.target.0 != s.project_epoch {
                commands.truncate(first);
            }
        }
        // Unlike FusionCancel, SmoothFusion::Discard is an ordinary worker job.
        // Closing the inspector while previewing must wait for the worker slot.
        if t == SmoothFusion && s.active_job.is_some() && commands.len() > first {
            self.ribbon.inspector.pending_smoothing = Some((s.project_epoch, op.cloud, commands.remove(first)));
        }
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
        self.ribbon.inspector.reviewed_outliers = None;
        self.ribbon.inspector.error = None;
        if reusable(&values) {
            if revert {
                self.restore_values(t, &values);
            }
            // Resolution and gap controls share backing fields across these tools.
            // Other panels can still receive external preset edits after Cancel.
            if !revert || matches!(t, Generate | Reconstruct | Precision | Features | Cylinder | Plane) {
                self.ribbon.inspector.drafts.insert(t, values);
            }
        }
    }
    pub(crate) fn sync_operation(&mut self, s: &AppStateSnapshot, commands: &mut Vec<UiCommand>) {
        if s.active_job.is_none() && !capture_active(s)
            && let Some((epoch, discard)) = self.ribbon.inspector.pending_paint.take()
            && epoch == s.project_epoch
        {
            commands.push(discard);
        }
        if s.active_job.is_none()
            && let Some((epoch, info, discard)) = self.ribbon.inspector.pending_smoothing.take()
            && info.is_none_or(|i| cloud::valid(s, SmoothFusion, i))
            && epoch == s.project_epoch && !capture_active(s)
        {
            commands.push(discard);
        }
        if s.active_job.is_none()
            && let Some((epoch, target)) = self.ribbon.inspector.pending_clear.take()
            && epoch == s.project_epoch
            && s.scene.iter().any(|node| node.id == target)
        {
            commands.push(UiCommand::Edit(EditCmd::ClearSelection { target }));
        }
        self.ribbon.inspector.last_cloud.retain(|&t, (epoch, info)| {
            *epoch == s.project_epoch && cloud::valid(s, t, *info)
        });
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
            .is_some_and(|op| {
                let independent = cloud::supported(op.tool) && !s.cloud_sources.is_empty();
                op.target.0 != s.project_epoch
                    || (!independent && op.target != target)
                    || (op.tool == Paint && crate::paint::stale(&self.egui_ctx, s))
                    || op.independent != independent
                    || (cloud::supported(op.tool) && capture_active(s))
                    || op.cloud.is_some_and(|i| !cloud::valid(s, op.tool, i))
            })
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
        let independent = cloud::supported(t) && !s.cloud_sources.is_empty();
        let source = self.bound_cloud();
        // The viewport count belongs only to the active node. Other sources were
        // checked via CloudSourceInfo::has_selection before binding.
        let selected_points = if source.is_some_and(|i| Some(i.node) != s.active_node) {
            0
        } else {
            selected_points
        };
        let input = source.map(|i| i.node).or(s.active_node);
        let revision = source.map(|i| i.revision).or(s.active_cloud_revision);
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
            let step = if matches!(t, Balance | FusionCloud | SmoothFusion) {
                s.timelines.iter().find(|tl|Some(tl.node)==input).map(|tl|tl.cursor)
            } else {
                None
            };
            ui.push_id((t, s.project_epoch, s.active_node, input, step, revision), |ui| {
                if !floating {
                    ui.separator();
                    ui.strong(title);
                }
                if t == Paint {
                    if crate::paint::inspector(ui, s, commands, de) {
                        intent = Some(Intent::Close);
                    }
                    return;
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
                        if independent && !self.cloud_picker(ui, s, t, de, commands) {
                            return;
                        }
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
                        let valid = match t {
                            SolidCopy => self.mesh_panel.valid_solid_copy(),
                            FusionCloud => crate::panels::edit::EditPanel::valid_fusion_preset(&current),
                            _ => true,
                        };
                        if reusable(&current)
                            && let Some(data) =
                                self.ribbon.inspector.presets.ui(ui, t, &current, de, valid)
                        {
                            if !self.restore_values(t, &data) {
                                self.ribbon.inspector.presets.offer_invalid_removal(
                                    self.settings.tr("Vorlage ist ungültig", "Invalid preset"),
                                );
                            } else {
                                self.ribbon.inspector.error = None;
                            }
                        }
                        if !independent && let Some(n) = s.scene.iter().find(|n| Some(n.id) == s.active_node) {
                            ui.add(
                                egui::Label::new(format!(
                                    "{} · {}",
                                    if matches!(t, Generate | SmoothFusion | FusionCloud) {
                                        self.settings.tr("Quellpunktwolke", "Source cloud")
                                    } else { self.settings.tr("Aktiv", "Active") },
                                    n.name
                                ))
                                .truncate(),
                            );
                        }
                        if t == Deviation {
                            self.mesh_panel.comparison.ui(ui, s, |id| self.backend.mesh_buffer(id), de);
                        }
                        let first = commands.len();
                        let mut ctx = PanelCtx {
                            snap: s,
                            commands,
                            fit_node,
                            selected_points,
                            interaction: &mut self.interaction,
                        };
                        if let Some(info) = source {
                            if t == FusionCloud {
                                self.edit_panel.fusion_ui(ui, &mut ctx, de, info);
                            } else {
                                self.mesh_panel.cloud_ui(ui, &mut ctx, t, de, Some(info));
                            }
                            cloud::wrap(&mut commands[first..], s.project_epoch, info);
                        } else { panel!(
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
                        ); }
                        let values = self.values(t);
                        self.ribbon.inspector.presets.sync(t, &values);
                        if let Some(err) = &self.ribbon.inspector.error {
                            ui.colored_label(STATUS_YELLOW, err);
                        }
                    });
                ui.separator();
                if t == Outliers {
                    // A change of threshold or source invalidates the previous review.
                    let preview = (s.active_cloud_revision, self.values(t));
                    let reviewed = &mut self.ribbon.inspector.reviewed_outliers;
                    let mut checked = reviewed.as_ref() == Some(&preview);
                    ui.checkbox(&mut checked, self.settings.tr("Treffer geprüft", "Matches reviewed"));
                    *reviewed = checked.then_some(preview);
                } else if filter {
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
                    let reason = if t == SolidCopy && !self.mesh_panel.valid_solid_copy() {
                        Some(self.settings.tr("Boden mindestens zwei Rasterzellen stark wählen.", "Make the base at least two grid cells thick.").into())
                    } else if t == Smooth {
                        self.mesh_panel.smooth_target(s).err()
                    } else {
                        self.missing_for_apply(t, s)
                    };
                    let reason = reason.or_else(|| self.edit_panel.scope_block_reason(s, t, selected_points, de).map(str::to_owned));
                    let ready = (!independent || source.is_some()) && reason.is_none()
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
                        let reviewed = t != Outliers || self.ribbon.inspector.reviewed_outliers.is_some();
                        if ui.add_enabled(ready && reviewed && (filter || selected_points > 0), Button::new(egui::RichText::new(delete).color(crate::theme::STATUS_RED))).clicked() {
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
                if (independent && source.is_none()) || self.missing_for_apply(t, s).is_some()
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
                let first = commands.len();
                let mut ctx = PanelCtx {
                    snap: s,
                    commands,
                    fit_node,
                    selected_points,
                    interaction: &mut self.interaction,
                };
                let applied = if let Some(info) = source {
                    self.mesh_panel.apply_with_source(&mut ctx, t, Some(info))
                } else { panel!(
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
                ) };
                if let Some(info) = source {
                    cloud::wrap(&mut commands[first..], s.project_epoch, info);
                }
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

#[test]
fn catalog_preset_defaults_roundtrip_through_json() {
    use crate::app::app_variant_tests::mesh_test_app;
    use crate::panels::mesh::variants::tests::fixture;
    let mut app = mesh_test_app(&fixture());
    for &tool in ALL {
        let values = app.values(tool);
        if reusable(&values) {
            let bytes = serde_json::to_vec(&values).unwrap();
            let decoded = serde_json::from_slice(&bytes).unwrap();
            assert!(app.restore_values(tool, &decoded), "{tool:?}: {decoded}");
            assert_eq!(app.values(tool), values, "{tool:?}");
        }
    }
}

#[test]
fn regression_surface_presets_roundtrip_without_scene_bindings() {
    use crate::app::app_variant_tests::mesh_test_app;
    use crate::panels::mesh::variants::tests::fixture;
    use serde_json::json;
    let snap = fixture();
    let mut app = mesh_test_app(&snap);
    let mut commands = vec![];
    let legacy = app.metrology_panel.parameters(Cylinder);
    for t in [Cylinder, Plane] {
        app.begin_operation(t, &snap, &mut commands);
        app.interaction.surface.multi = true;
        app.interaction.surface.automatic = 7;
        app.interaction.surface.seeds.push([1., 2., 3.]);
        let recipe = app.values(t);
        assert_eq!(recipe["search"], json!({"multi":true,"automatic":7}));
        app.finish_operation(&snap, &mut commands, false);
        app.begin_operation(t, &snap, &mut commands);
        assert!(app.interaction.surface.seeds.is_empty());
        assert_eq!(app.values(t), recipe);
        let mut bad = recipe.clone();
        bad["search"]["automatic"] = json!(17);
        bad["search"]["multi"] = json!(false);
        assert!(!app.restore_values(t, &bad));
        assert_eq!(app.values(t), recipe);
        app.finish_operation(&snap, &mut commands, true);
    }
    assert!(app.restore_values(Cylinder, &legacy));
    assert_eq!(app.interaction.surface.automatic, 0);
    assert!(!app.interaction.surface.multi);
}
