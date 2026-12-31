//! Session-local comparison. The displayed threshold always describes the current copy.
#[cfg(test)]
mod tests;
use super::*;
use crate::viewport::seam::Editor;
use scan_api::{MeshCmd, OverlapMap, SeamRule};
use std::sync::Arc;

pub(in crate::viewport) fn can_repeat(s: &AppStateSnapshot, map: &OverlapMap) -> bool {
    map.replayable
        && s.project_epoch == map.epoch
        && s.active_node == Some(map.node)
        && s.scene
            .iter()
            .any(|n| n.id == map.node && !n.locked && n.visible)
        && s.fusion_preview.is_none()
        && s.precision_preview.is_none()
        && s.smoothing_preview.is_none()
        && s.timeline_preview.is_none()
        && s.rebuild_preview.is_none()
        && !s.recording_raw
        && s.cloud_sources.iter().any(|i| {
            i.node == map.source
                && i.revision == map.source_revision
                && i.retained_fields >= 2
                && crate::panels::edit::offline_ready(s, *i)
        })
}

pub(super) fn controls(
    ui: &mut egui::Ui,
    snap: &AppStateSnapshot,
    map: &OverlapMap,
    prefs: &Preferences,
    commands: &mut Vec<UiCommand>,
) -> Option<Editor> {
    let mut editor = None;
    let key = ui.scope_id().with((
        "overlap-limit",
        map.epoch,
        map.node,
        map.source,
        map.revision,
        map.source_revision,
        map.tolerance_mm.to_bits(),
    ));
    let mut limit = ui
        .data(|d| d.get_temp::<f32>(key))
        .unwrap_or(map.tolerance_mm);
    ui.push_id(key, |ui| ui.horizontal_wrapped(|ui| {
        ui.small(prefs.text("Konfliktgrenze", "Conflict threshold"));
        if ui.add(egui::DragValue::new(&mut limit).range(0.02..=2.0).speed(0.005).fixed_decimals(3).suffix(" mm")).changed() {
            ui.data_mut(|d| d.insert_temp(key, limit));
        }
        let enabled = can_repeat(snap, map) && (limit-map.tolerance_mm).abs() > 0.00049;
        if ui.add_enabled(enabled, egui::Button::new(prefs.text("Neue Kopie", "New copy")))
            .on_disabled_hover_text(prefs.text("Grenze ändern. Quelle muss unverändert und entsperrt sein.", "Change threshold. Source must be unchanged and unlocked."))
            .on_hover_text(prefs.text("Neu aus den Scan-Feldern berechnen. Bisherige Kopie ausblenden, nicht überschreiben.", "Recompute from scan fields. Hide the current copy without overwriting it."))
            .clicked() {
            commands.push(copy(map,limit,map.seam.clone()));
        }
        if ui.add_enabled(can_repeat(snap,map),egui::Button::new(prefs.text("Naht malen","Paint seam")))
            .on_hover_text(prefs.text("Lokale Konfliktgrenze auf diesem Netz markieren. Nur eine neue Kopie übernimmt die Änderung.","Mark a local conflict threshold on this mesh. Only a new copy uses the change."))
            .on_disabled_hover_text(prefs.text("Zwei erhaltene Scan-Felder und eine unveränderte, entsperrte Quelle ohne Auswahl erforderlich.","Requires two retained scan fields and an unchanged, unlocked source with no selection."))
            .clicked() {
            editor = Editor::new(snap,map);
        }
        if let Some(rule)=&map.seam {
            ui.small(format!("{} {:.3} mm",prefs.text("Lokal","Local"),rule.tolerance_mm));
        }
    }));
    editor
}

pub(in crate::viewport) fn copy(
    map: &OverlapMap,
    tolerance_mm: f32,
    seam: Option<Arc<SeamRule>>,
) -> UiCommand {
    UiCommand::WithCloudSource {
        project_epoch: map.epoch,
        source: map.source,
        revision: map.source_revision,
        command: Box::new(UiCommand::Mesh(MeshCmd::QualityMerge {
            source: map.source,
            tolerance_mm,
            seam,
        })),
    }
}
