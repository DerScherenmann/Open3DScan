//! Point-cloud cleanup inspector composing dedicated editing tool cards:
//! - [`selection`]: Interactive point selection + clickable 3D marker selection
//! - [`floor_removal`]: Auto RANSAC + 3-Point Plane floor removal via cursor or markers
//! - [`cleanup`]: Statistical Outlier & Isolated Island filters

mod cleanup;
mod floor_removal;
mod fusion;
mod selection;
#[cfg(test)]
mod tests;

use scan_api::{EditCmd, SceneNodeId, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::app::ribbon::catalog::Tool;
use crate::interaction::SinglePickMode;
use cleanup::CleanupTool;
use floor_removal::FloorRemovalTool;
use serde_json::{Value, json};

#[derive(Default)]
pub struct EditPanel {
    fusion: fusion::FusionTool,
    floor_removal: FloorRemovalTool,
    cleanup: CleanupTool,
    pick_target: Option<(u64, SceneNodeId)>,
}

// Both entry points resolve only the explicit selection, never the first matching node.
pub(crate) fn action_target(
    snap: &scan_api::AppStateSnapshot,
    kind: SceneNodeKind,
) -> Result<&scan_api::SceneNode, String> {
    localized_target(snap, kind, true)
}

pub(crate) fn localized_target(
    snap: &scan_api::AppStateSnapshot,
    kind: SceneNodeKind,
    de: bool,
) -> Result<&scan_api::SceneNode, String> {
    let node = copy_target(snap, kind, de)?;
    if snap.archived_variants.iter().any(|v| v.result_node == node.id) {
        return Err(tr(de, "Netz archiviert – bearbeitbares Netz auswählen.", "Archived mesh – select an editable mesh.").into());
    }
    Ok(node)
}

/// Derived copies may read archived meshes, but never edit them in place.
pub(crate) fn copy_target(
    snap: &scan_api::AppStateSnapshot,
    kind: SceneNodeKind,
    de: bool,
) -> Result<&scan_api::SceneNode, String> {
    if let Some(job) = &snap.active_job {
        return Err(format!("{}: {}", tr(de, "Bitte warten", "Please wait"), job.label));
    }
    match snap.device.session_state {
        scan_api::ScanSessionState::Scanning => return Err(tr(de, "Scan läuft – zuerst beenden.", "Stop scanning first.").into()),
        scan_api::ScanSessionState::Paused => return Err(tr(de, "Scan pausiert – zuerst beenden.", "Stop the paused scan first.").into()),
        _ => {}
    }
    let id = snap.active_node.ok_or(tr(de, "Kein Objekt ausgewählt.", "Select an object."))?;
    let node = snap
        .scene
        .iter()
        .find(|n| n.id == id)
        .ok_or(tr(de, "Auswahl nicht mehr vorhanden.", "Selection no longer available."))?;
    if node.kind != kind {
        return Err(if kind == SceneNodeKind::Mesh {
            tr(de, "Netz auswählen.", "Select a mesh.")
        } else {
            tr(de, "Punktwolke auswählen.", "Select a point cloud.")
        }
        .into());
    }
    if node.locked {
        return Err(tr(de, "Objekt gesperrt – zuerst entsperren.", "Unlock the object first.").into());
    }
    if !node.visible {
        return Err(tr(de, "Objekt ausgeblendet – zuerst einblenden.", "Show the hidden object first.").into());
    }
    if kind == SceneNodeKind::PointCloud && node.vertex_count < 3 {
        return Err(tr(de, "Mindestens drei Punkte erforderlich.", "At least three points required.").into());
    }
    if kind == SceneNodeKind::Mesh && (node.triangle_count == 0 || node.vertex_count < 3) {
        return Err(tr(de, "Netz enthält keine Dreiecke.", "Mesh has no triangles.").into());
    }
    Ok(node)
}

pub(crate) fn offline_ready(s: &scan_api::AppStateSnapshot, info: scan_api::CloudSourceInfo) -> bool {
    s.active_job.is_none() && s.cloud_sources.contains(&info) && !info.has_selection
        && s.scene.iter().any(|n| n.id == info.node && n.vertex_count >= 3)
        && preview_source(s, info.node, info.revision)
}

/// Match the preview against its own source, never the active mesh or another cloud.
pub(crate) fn preview_source(s: &scan_api::AppStateSnapshot, id: scan_api::SceneNodeId, revision: u64) -> bool {
    if crate::app::capture_active(s) { return false; }
    if s.cloud_sources.is_empty() {
        return s.active_node == Some(id) && s.active_cloud_revision == Some(revision)
            && s.scene.iter().any(|n| n.id == id && n.visible && !n.locked && n.kind == SceneNodeKind::PointCloud);
    }
    s.scene.iter().any(|n| n.id == id && !n.locked && n.kind == SceneNodeKind::PointCloud)
        && s.cloud_sources.iter().any(|i| i.node == id && i.revision == revision && !i.has_selection)
}

pub(crate) fn balance_timeline(s: &scan_api::AppStateSnapshot) -> Option<&scan_api::ScanTimeline> {
    s.timelines.iter().find(|t| {
        Some(t.node) == s.active_node && (1..=t.frames).contains(&t.cursor)
    })
}

fn tr(de: bool, german: &'static str, english: &'static str) -> &'static str {
    if de { german } else { english }
}

fn number(value: &Value, range: std::ops::RangeInclusive<f64>) -> Option<f64> {
    let n = value.as_f64()?;
    range.contains(&n).then_some(n)
}

impl EditPanel {
    pub(crate) fn fusion_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool, input: scan_api::CloudSourceInfo) {
        self.fusion.ui(ui, ctx, de, Some(input));
    }

    pub(crate) fn fusion_source(&self, snap: &scan_api::AppStateSnapshot) -> Option<scan_api::SceneNodeId> {
        self.fusion.source(snap)
    }

    pub(crate) fn show_fusion(&self, snap: &scan_api::AppStateSnapshot) -> bool {
        self.fusion.visible(snap)
    }

    pub(crate) fn needs_subcloud(tool: Tool) -> bool {
        use Tool::*;
        matches!(tool, SmoothFusion | Generate | Reconstruct | Features | Precision | Deviation
            | Coordinates | Transform | Base | Multi | Register | Merge
            | Cylinder | FitCylinder | Plane | Sphere | Cone | Section | Datum | Heatmap)
    }

    pub(crate) fn scope_block_reason(&self, snap: &scan_api::AppStateSnapshot, tool: Tool, selected: usize, de: bool) -> Option<&'static str> {
        if selected == 0 { return None; }
        if Self::needs_subcloud(tool) {
            return Some(tr(de, "Für diesen Bereich eine Teilwolke erstellen oder für das ganze Objekt die Auswahl aufheben.",
                "Extract a subcloud for this region or clear the selection to use the whole object."));
        }
        if tool == Tool::Balance {
            return Some(tr(de, "Auswahl aufheben: Balance bearbeitet die ganze Messzeitleiste.", "Clear selection: balancing processes the entire scan timeline."));
        }
        if matches!(tool, Tool::Outliers | Tool::Islands | Tool::Quality | Tool::Floor)
            && !self.cleanup.has_preview() && snap.active_cloud_revision.is_none() {
            return Some(tr(de, "Wolkenrevision fehlt – bitte warten.", "Cloud revision unavailable – please wait."));
        }
        None
    }
    pub(crate) fn parameters(&self, tool: Tool) -> Value {
        match tool {
            Tool::Outliers => json!({"std_ratio": self.cleanup.std_ratio}),
            Tool::Balance => json!({"cap": self.cleanup.density_cap}),
            Tool::FusionCloud => self.fusion.parameters(),
            Tool::Islands => json!({"min_ratio": self.cleanup.min_ratio}),
            Tool::Quality => json!({"min_quality": self.cleanup.min_quality}),
            Tool::Floor => self.floor_removal.parameters(),
            _ => json!({}),
        }
    }

    pub(crate) fn restore(&mut self, tool: Tool, v: &Value) -> bool {
        let Some(obj) = v.as_object() else {
            return false;
        };
        let (key, range, field) = match tool {
            Tool::FusionCloud => return self.fusion.restore(v),
            Tool::Balance => {
                let Some(cap) = v["cap"].as_u64().and_then(|n| u8::try_from(n).ok()) else {
                    return false;
                };
                if obj.len() != 1 || !cleanup::DENSITY.contains(&cap) {
                    return false;
                }
                self.cleanup.density_cap = cap;
                return true;
            }
            Tool::Outliers => ("std_ratio", cleanup::STD, &mut self.cleanup.std_ratio),
            Tool::Islands => ("min_ratio", cleanup::ISLAND, &mut self.cleanup.min_ratio),
            Tool::Quality => (
                "min_quality",
                cleanup::QUALITY,
                &mut self.cleanup.min_quality,
            ),
            Tool::Floor => return self.floor_removal.restore(v),
            Tool::Selection | Tool::DeletePoints | Tool::DeleteMarkers => return obj.is_empty(),
            _ => return false,
        };
        let Some(value) = number(&v[key], range) else {
            return false;
        };
        if obj.len() != 1 {
            return false;
        }
        *field = value;
        true
    }

    // Marker indices and plane coordinates belong to exactly one cloud, never a preset.
    fn sync_picks(&mut self, ctx: &mut PanelCtx<'_>, target: SceneNodeId) {
        let key = (ctx.snap.project_epoch, target);
        if self.pick_target.replace(key).is_some_and(|old| old != key) {
            ctx.interaction.selected_markers.clear();
            self.cancel_operation(Tool::Selection, ctx);
            self.cancel_operation(Tool::Floor, ctx);
        }
    }

    pub(crate) fn operation_ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        tool: Tool,
        de: bool,
    ) {
        if tool == Tool::FusionCloud {
            return self.fusion.ui(ui, ctx, de, None);
        }
        let Ok(node) = action_target(ctx.snap, SceneNodeKind::PointCloud) else {
            ui.label(tr(
                de,
                "Eine sichtbare, entsperrte Punktwolke wählen. Während eines Scans oder Auftrags bitte warten.",
                "Select a visible, unlocked point cloud. Wait for any scan or job to finish.",
            ));
            return;
        };
        let target = node.id;
        self.sync_picks(ctx, target);
        ui.add(egui::Label::new(egui::RichText::new(&node.name).strong()).truncate());
        ui.add_space(6.);
        if matches!(tool, Tool::Outliers | Tool::Islands | Tool::Quality | Tool::Floor) {
            let local = ctx.selected_points > 0 && !self.cleanup.has_preview();
            ui.strong(if local {
                format!("{}: {}", tr(de, "Bereich: ausgewählte Punkte", "Scope: selected points"), ctx.selected_points)
            } else { tr(de, "Bereich: ganze Punktwolke", "Scope: entire point cloud").into() });
            if local && ctx.snap.active_cloud_revision.is_none() {
                ui.label(tr(de, "Wolkenrevision fehlt – Anwenden gesperrt.", "Cloud revision unavailable – Apply blocked."));
            }
        }
        match tool {
            Tool::Balance | Tool::Outliers | Tool::Islands | Tool::Quality => {
                self.cleanup.ui(ui, ctx, target, tool, de)
            }
            Tool::Floor => self.floor_removal.ui(ui, ctx, de),
            Tool::Selection => selection::ui_selection_card(ui, ctx, target, de),
            Tool::DeleteMarkers | Tool::DeletePoints => {
                selection::deletion_summary(ui, ctx, tool, de)
            }
            _ => {}
        }
    }

    pub(crate) fn keep_selection(&mut self) {
        self.cleanup.release();
    }

    pub(crate) fn select_matches(
        &mut self,
        tool: Tool,
        snap: &scan_api::AppStateSnapshot,
        selected: usize,
        commands: &mut Vec<UiCommand>,
    ) -> bool {
        let Ok(node) = action_target(snap, SceneNodeKind::PointCloud) else { return false };
        if let Some(cmd) = self.cleanup.pending_matches(tool, node.id, snap.project_epoch) {
            let Some(cmd) = self.scoped_filter(snap, selected, cmd) else { return false };
            commands.push(UiCommand::Edit(cmd));
        }
        self.cleanup.release();
        true
    }

    // Both buttons use the same domain. Preview highlights share the selection
    // buffer but must not be used as input to a second, smaller filter.
    fn scoped_filter(&self, snap: &scan_api::AppStateSnapshot, selected: usize, cmd: EditCmd) -> Option<EditCmd> {
        if selected == 0 || self.cleanup.has_preview() {
            return Some(cmd);
        }
        Some(EditCmd::OnSelection {
            target: snap.active_node?,
            epoch: snap.project_epoch,
            revision: snap.active_cloud_revision?,
            command: Box::new(cmd),
        })
    }

    pub(crate) fn apply_operation(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        if self.scope_block_reason(ctx.snap, tool, ctx.selected_points, false).is_some() { return false; }
        let Ok(node) = action_target(ctx.snap, SceneNodeKind::PointCloud) else {
            return false;
        };
        let target = node.id;
        self.sync_picks(ctx, target);
        let command = match tool {
            Tool::Balance => {
                if ctx.selected_points > 0 { return false; }
                let Some(t) = balance_timeline(ctx.snap) else { return false };
                ctx.commands.push(UiCommand::Capture(scan_api::CaptureCmd::BalanceScan {
                    node: target,
                    epoch: ctx.snap.project_epoch,
                    cursor: t.cursor,
                    cap: self.cleanup.density_cap,
                }));
                return true;
            }
            Tool::Outliers => EditCmd::RemoveOutliers {
                target,
                std_ratio: self.cleanup.std_ratio as f32,
            },
            Tool::Islands => EditCmd::RemoveIsolatedComponents {
                target,
                min_ratio: self.cleanup.min_ratio as f32,
            },
            Tool::Quality => EditCmd::RemoveLowQualityPoints {
                target,
                min_quality: self.cleanup.min_quality as f32,
            },
            Tool::Floor => {
                let Some(cmd) = self.floor_removal.command(ctx, target) else {
                    return false;
                };
                cmd
            }
            Tool::DeletePoints if ctx.selected_points > 0 => EditCmd::DeleteSelectedPoints,
            Tool::DeleteMarkers if !ctx.interaction.selected_markers.is_empty() => {
                EditCmd::DeleteMarkers {
                    target,
                    indices: std::mem::take(&mut ctx.interaction.selected_markers),
                }
            }
            _ => return false,
        };
        let command = if matches!(tool, Tool::Outliers | Tool::Islands | Tool::Quality | Tool::Floor) {
            let Some(cmd) = self.scoped_filter(ctx.snap, ctx.selected_points, command) else { return false };
            cmd
        } else { command };
        if matches!(tool, Tool::Outliers | Tool::Quality | Tool::Islands) {
            // The worker accepts one edit at a time. Never queue ClearSelection
            // ahead of a filter: deleting the matches also removes their mask.
            ctx.commands.retain(|cmd| !matches!(cmd,
                UiCommand::Edit(EditCmd::PreviewCleanup { target: id, .. }) if *id == target));
            self.cleanup.release();
        } else {
            self.cancel_operation(tool, ctx);
        }
        ctx.commands.push(UiCommand::Edit(command));
        true
    }

    pub(crate) fn cancel_operation(&mut self, tool: Tool, ctx: &mut PanelCtx<'_>) {
        if tool == Tool::FusionCloud {
            self.fusion.cancel(ctx);
            return;
        }
        match tool {
            Tool::Outliers | Tool::Islands | Tool::Quality => self.cleanup.cancel(ctx),
            Tool::Floor => floor_removal::clear(ctx),
            Tool::Selection | Tool::DeleteMarkers
                if ctx.interaction.single_pick_mode == SinglePickMode::SelectMarkers =>
            {
                ctx.interaction.single_pick_mode = SinglePickMode::None
            }
            _ => {}
        }
    }
}
