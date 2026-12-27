//! Native, read-only archived result comparison. No source decoding lives here.
use super::tr;
use scan_api::{
    AppStateSnapshot, ArchivedVariantSelection, ArchivedVariantShow, ScanSessionState, SceneCmd,
    SceneNodeKind, UiCommand,
};
use std::time::{Duration, Instant};

#[derive(Default)]
pub(super) struct SavedVariants {
    slots: [Option<ArchivedVariantSelection>; 2],
    epoch: Option<u64>,
    pending: Option<(ArchivedVariantShow, Instant)>,
    next_request: u64,
    error: Option<ShowError>,
}

enum ShowError {
    Removed,
    Timeout,
    Backend(String),
}

fn valid(snap: &AppStateSnapshot, selection: ArchivedVariantSelection) -> bool {
    selection.project_epoch == snap.project_epoch
        && snap.archived_variants.iter().any(|v| {
            v.result_node == selection.result_node && v.iteration_id == selection.iteration_id
        })
        && snap
            .scene
            .iter()
            .any(|n| n.id == selection.result_node && n.kind == SceneNodeKind::Mesh)
}

#[cfg(test)]
#[path = "variants_tests.rs"]
pub(crate) mod tests;

impl SavedVariants {
    pub(super) fn sync_snapshot(&mut self, snap: &AppStateSnapshot) {
        if self.epoch.is_some_and(|epoch| epoch != snap.project_epoch) {
            self.slots = [None; 2];
            self.pending = None;
            self.error = None;
        }
        self.epoch = Some(snap.project_epoch);
        for slot in &mut self.slots {
            if slot.is_some_and(|s| !valid(snap, s)) {
                *slot = None;
            }
        }
        if let Some((request, since)) = self.pending {
            if !valid(snap, request.selection) || request.peer.is_some_and(|p| !valid(snap, p)) {
                self.pending = None;
                self.error = Some(ShowError::Removed);
            } else if snap.archived_variant_show == Some(request)
                && snap.selected_archived_variant == Some(request.selection)
                && snap.mesh_report_node == Some(request.selection.result_node)
                && snap.selected_archive_detail.as_ref().is_some_and(|d| {
                    d.result_node == request.selection.result_node
                        && d.iteration_id == request.selection.iteration_id
                })
                && snap.mesh_report.is_some()
            {
                self.pending = None;
            } else if since.elapsed() >= Duration::from_secs(15) {
                self.pending = None;
                self.error = Some(ShowError::Timeout);
            }
        }
    }

    pub(super) fn fail_pending(&mut self, message: &str) {
        if self.pending.take().is_some() {
            self.error = Some(ShowError::Backend(message.into()));
        }
    }

    pub(super) fn send_result(
        &mut self,
        request: Option<ArchivedVariantShow>,
        result: &Result<(), String>,
    ) {
        if request.is_some()
            && self.pending.is_some_and(|(p, _)| Some(p) == request)
            && let Err(error) = result
        {
            self.fail_pending(error);
        }
    }

    pub(super) fn ui(
        &mut self,
        ui: &mut egui::Ui,
        snap: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        de: bool,
    ) {
        self.sync_snapshot(snap);
        super::card(ui, |ui| {
            ui.heading(tr(de, "Gespeicherte Varianten", "Saved variants"));
            if snap.archived_variants.is_empty() {
                ui.label(tr(
                    de,
                    "In diesem Projekt sind noch keine Netzvarianten gespeichert.",
                    "No mesh variants saved in this project yet.",
                ));
                return;
            }
            ui.label(tr(de,"Zwei Netze wählen und mit „A anzeigen“ oder „B anzeigen“ in derselben Ansicht wechseln.","Choose two meshes and switch between them in the same view using Show A or Show B."));
            let gate = snap.active_job.is_some()
                || snap.device.session_state == ScanSessionState::Scanning
                || snap.scanner_pose.is_some_and(|p| p.attach_viewport);
            ui.add_enabled_ui(self.pending.is_none(), |ui| {
                for (index, label) in ["A", "B"].into_iter().enumerate() {
                    egui::ComboBox::from_id_salt(("saved_variant", index))
                        .selected_text(
                            self.slots[index]
                                .and_then(|s| snap.scene.iter().find(|n| n.id == s.result_node))
                                .map(|n| n.name.clone())
                                .unwrap_or_else(|| {
                                    if de {
                                        format!("{label} wählen …")
                                    } else {
                                        format!("Choose {label} …")
                                    }
                                }),
                        )
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut self.slots[index],
                                None,
                                tr(de, "Keine Auswahl", "No selection"),
                            );
                            for summary in &snap.archived_variants {
                                let selection = ArchivedVariantSelection {
                                    project_epoch: snap.project_epoch,
                                    result_node: summary.result_node,
                                    iteration_id: summary.iteration_id,
                                };
                                if valid(snap, selection) {
                                    let name = &snap
                                        .scene
                                        .iter()
                                        .find(|n| n.id == summary.result_node)
                                        .unwrap()
                                        .name;
                                    ui.selectable_value(
                                        &mut self.slots[index],
                                        Some(selection),
                                        format!("{name} · #{}", summary.iteration_id),
                                    );
                                }
                            }
                        });
                }
            });
            let self_comparison = self.slots[0].is_some() && self.slots[0] == self.slots[1];
            if self_comparison {
                ui.label(tr(
                    de,
                    "Selbstvergleich: bitte zwei verschiedene Ergebnisse wählen.",
                    "Self-comparison: select two different results.",
                ));
            }
            if gate {
                ui.label(tr(de,"Anzeige gesperrt: Verarbeitung, Scanning oder angehängte Scanneransicht. Bereits geladene Berichte bleiben lesbar; Kamera manuell bedienbar.","Display locked while processing, scanning or following the scanner. Loaded reports remain readable; camera controls are available."));
            }
            for (index, label) in [
                tr(de, "A anzeigen", "Show A"),
                tr(de, "B anzeigen", "Show B"),
            ]
            .into_iter()
            .enumerate()
            {
                if ui
                    .add_enabled(
                        !gate
                            && !self_comparison
                            && self.pending.is_none()
                            && self.slots[index].is_some(),
                        egui::Button::new(label),
                    )
                    .clicked()
                    && let Some(selection) = self.slots[index]
                    && let Some(id) = self.next_request.checked_add(1)
                {
                    self.next_request = id;
                    let request = ArchivedVariantShow {
                        selection,
                        peer: self.slots[1 - index],
                        request_id: id,
                    };
                    self.pending = Some((request, Instant::now()));
                    self.error = None;
                    commands.push(UiCommand::Scene(SceneCmd::ShowArchivedVariant(request)));
                }
            }
            if let Some((request, _)) = self.pending {
                ui.spinner();
                ui.label(if de {
                    format!(
                        "Anzeige wird bestätigt: Ergebnis {} · Iteration {}",
                        request.selection.result_node.0, request.selection.iteration_id
                    )
                } else {
                    format!(
                        "Waiting for display confirmation: result {} · iteration {}",
                        request.selection.result_node.0, request.selection.iteration_id
                    )
                });
            }
            if let Some(error) = &self.error {
                ui.label(match error {
                    ShowError::Removed=>tr(de,"Ergebnis entfernt; Anzeige nicht bestätigt","Result removed; display not confirmed"),
                    ShowError::Timeout=>tr(de,"Keine Bestätigung (Zeitlimit / Verbindung). Gespeicherten Berichtseigentümer beachten; Anzeige erneut ausdrücklich anfordern.","No confirmation (timeout or lost connection). Check the saved report owner and request display again."),
                    ShowError::Backend(message)=>message.as_str(),
                });
            }
            if let [Some(a), Some(b)] = self.slots {
                let input = |s: ArchivedVariantSelection| {
                    snap.archived_variants
                        .iter()
                        .find(|v| {
                            v.result_node == s.result_node && v.iteration_id == s.iteration_id
                        })
                        .map(|v| v.input_sha256)
                };
                if input(a) != input(b) {
                    ui.label(tr(de,"Unterschiedliche Input-SHA: kein kontrollierter Vergleich identischer archivierter Eingaben.","Different input hashes: archived inputs are not identical, so this is not a controlled comparison."));
                } else {
                    ui.label(tr(de,"Gleiche Input-SHA: identische archivierte Eingabe; keine Garantie für gemeinsame ausgewertete Abdeckung oder physische Genauigkeit.","Matching input hashes: identical archived input does not guarantee shared coverage or physical accuracy."));
                }
                ui.label(tr(de,"Nur Sichtvergleich: keine gemeinsame Abdeckung berechnet, keine Mesh-zu-Mesh-Messung, keine automatische Wertung.","Visual comparison only: no common coverage calculation, mesh-to-mesh measurement or automatic ranking."));
            }
            if let (Some(selection), Some(detail), Some(report)) = (
                snap.selected_archived_variant,
                snap.selected_archive_detail.as_ref(),
                snap.mesh_report.as_ref(),
            ) && valid(snap, selection)
                && snap.mesh_report_node == Some(selection.result_node)
                && detail.result_node == selection.result_node
                && detail.iteration_id == selection.iteration_id
            {
                ui.label(if de {
                    format!(
                        "Geladener Bericht: Ergebnis {} · Iteration {} (gespeichert, nur lesbar)",
                        selection.result_node.0, selection.iteration_id
                    )
                } else {
                    format!(
                        "Loaded report: result {} · iteration {} (saved, read-only)",
                        selection.result_node.0, selection.iteration_id
                    )
                });
                ui.label(tr(de,"Policy: approximative Legacy-TSDF-Abweichung (missing-corner mean fill; Crop ignoriert), keine strenge Stützung oder absolute physische Genauigkeit.","Policy: approximate legacy TSDF deviation (missing-corner mean fill; crop ignored), no strict support or absolute physical accuracy."));
                ui.label(tr(de,"Raw/Derived/Framepose/Kalibrierbindung: soweit nicht archiviert unbekannt. Literal gespeicherte Strings sind keine neu verifizierte physische Bindung. created_monotonic_us = monotone Mikrosekunden, kein Kalenderdatum.","Raw/derived/frame pose/calibration links are unknown unless archived. Saved strings are not reverified physical links. created_monotonic_us = monotonic microseconds, not a calendar date."));
                if report.deviation_observed_count == 0 {
                    ui.label(tr(de,"Abweichung nicht verfügbar: 0 beobachtete Stichproben; numerische gespeicherte Platzhalter sind keine Messung.","Deviation unavailable: 0 observed samples; saved numeric placeholders are not measurements."));
                }
                ui.label(tr(de,"Vollständige gespeicherte Metadaten: Wunsch-/Effektivrezepte, Repair-Defaults/-Versuche, Budget, Policy und Provenienz; None = nicht gespeichert / nicht angewendet, nicht heutige Defaults.","Saved metadata: requested/effective recipes, repair defaults/attempts, budget, policy and provenance. None means not saved or not applied, not current defaults."));
                ui.label(egui::RichText::new(format!("{detail:#?}")).monospace());
                ui.label(tr(de,"Vollständiger tatsächlicher Bericht inkl. Safety-Diagnosen: invalid zählt ungültige Vertices; nicht endliche Diagnosen separat ungültig. Verworfene Versuche sind kein angewendetes Ergebnis.","Full report with safety diagnostics: invalid counts invalid vertices; non-finite diagnostics are separately invalid. Rejected attempts were not applied."));
                for attempt in &report.safety_attempts {
                    let diagnostic = |value: f32| {
                        if value.is_finite() {
                            format!("{value}")
                        } else {
                            tr(de, "ungültig (nicht endlich)", "invalid (non-finite)").into()
                        }
                    };
                    ui.label(format!(
                        "{} #{} · {} · max_edge_mm: {} · max_aspect: {}",
                        attempt.stage,
                        attempt.attempt,
                        if attempt.accepted {
                            tr(de, "akzeptiert", "accepted")
                        } else {
                            tr(de, "verworfen / nicht angewendet", "rejected / not applied")
                        },
                        diagnostic(attempt.max_edge_mm),
                        diagnostic(attempt.max_aspect)
                    ));
                }
                ui.label(egui::RichText::new(format!("{report:#?}")).monospace());
            } else {
                ui.label(tr(
                    de,
                    "„A anzeigen“ oder „B anzeigen“ öffnet auch den gespeicherten Bericht.",
                    "Show A or Show B also opens the saved report.",
                ));
            }
        });
    }
}
