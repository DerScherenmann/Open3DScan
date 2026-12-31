use super::*;
use scan_api::{MarkerMode, MarkerRole, SceneCmd};

fn mode_label(mode: MarkerMode, de: bool) -> &'static str {
    match mode {
        MarkerMode::Local => tr(de, "Lokal", "Local"),
        MarkerMode::Reference => tr(de, "Nur Referenz", "Reference only"),
        MarkerMode::Hybrid => "Hybrid",
    }
}

fn marker_modes(ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool, idle: bool) {
    let snap = ctx.snap;
    ui.strong(format!(
        "{}: {}",
        tr(de, "Vorlagenmarker", "Template markers"),
        snap.reference_count
    ));
    ui.label(tr(de, "Nächster Scan", "Next scan"));
    let setup = (
        "marker_mode",
        snap.project_epoch,
        &snap.device.active_scanner_id,
        snap.reference_count,
        snap.marker_mode as u8,
    );
    ui.push_id(setup, |ui| {
        ui.horizontal_wrapped(|ui| {
            for (mode, hint) in [
                (MarkerMode::Local, tr(de, "Ohne Vorlage. Neue Marker zählen als Objektmarker.", "Ignore the template. New markers are object markers.")),
                (MarkerMode::Reference, tr(de, "Nur die feste Vorlage verwenden, keine neuen Marker lernen.", "Track with the fixed template only. Do not learn new markers.")),
                (MarkerMode::Hybrid, tr(de, "Vorlage und neue Marker nutzen. Neue Marker dienen zunächst nur dem Tracking.", "Use the template and learn new markers for tracking only until classified.")),
            ] {
                let selected = snap.marker_mode == mode;
                let enabled = idle && (mode == MarkerMode::Local || snap.reference_count >= 4);
                if ui.add_enabled(enabled, egui::Button::selectable(selected, mode_label(mode, de)))
                    .on_hover_text(hint).on_disabled_hover_text(hint).clicked() && !selected {
                    ctx.commands.push(UiCommand::Capture(CaptureCmd::SetMarkerMode(mode)));
                }
            }
        });
    });
    if snap.reference_count >= 4 {
        let mut leveled = snap.turntable_plane_rms_mm.is_some();
        let enabled = idle && snap.marker_mode != MarkerMode::Local;
        let hint = tr(de,
            "Nur für neue Referenz- und Hybridscans. Alle Vorlagenmarker bestimmen XY, ihr Schwerpunkt ist der Ursprung. Max. Abweichung 1 mm. Die Datei bleibt unverändert.",
            "New reference and hybrid scans only. All template markers define XY, with their centroid as origin. Maximum deviation 1 mm. File unchanged.");
        if ui.add_enabled(enabled, egui::Checkbox::new(&mut leveled,
            tr(de, "Drehteller als Z = 0", "Turntable as Z = 0")))
            .on_hover_text(hint).on_disabled_hover_text(hint).changed() {
            ctx.commands.push(UiCommand::Capture(CaptureCmd::SetTurntablePlane(leveled)));
        }
        if let Some(rms) = snap.turntable_plane_rms_mm {
            ui.small(format!("{}: {rms:.3} mm", tr(de, "Ebenen-RMS", "Plane RMS")));
        }
    }
    if snap.reference_count < 4 {
        ui.small(tr(
            de,
            "Für Referenz oder Hybrid eine Vorlage mit mindestens vier Markern laden.",
            "Load a template with at least four markers for Reference or Hybrid.",
        ));
    } else {
        ui.small(match snap.marker_mode {
            MarkerMode::Local => tr(
                de,
                "Die Vorlage bleibt geladen, wird aber nicht verwendet.",
                "The template stays loaded but is not used.",
            ),
            MarkerMode::Reference => tr(
                de,
                "Nur Vorlagenmarker, keine neuen Marker.",
                "Use only template markers. No new markers.",
            ),
            MarkerMode::Hybrid => tr(
                de,
                "Vorlage plus lokale Marker. Nach Stopp Objektmarker für die Ausrichtung wählen.",
                "Template plus local markers. After stopping, choose object markers for alignment.",
            ),
        });
    }
    if !snap.markers.is_empty() || snap.active_node.is_some() {
        ui.label(format!(
            "{}: {}",
            tr(de, "Aktueller Scan", "Current scan"),
            mode_label(snap.scan_marker_mode, de)
        ));
    }
}

impl ScanPanel {
    pub(super) fn marker_list(&self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) -> bool {
        let snap = ctx.snap;
        // The shell only installs the timeline preview on its viewport snapshot, after the sidebar.
        let preview = snap.timeline_preview.is_some()
            || self.timeline_draft.is_some_and(|(epoch, id, base, frame)| {
                epoch == snap.project_epoch && Some(id) == snap.active_node && base != frame
            });
        let idle = !crate::app::capture_active(snap) && snap.active_job.is_none() && !preview;
        marker_modes(ui, ctx, de, idle);
        let state = &mut ctx.interaction.scan_markers;
        state.sync(snap, preview);
        let count = snap.markers.len();
        let assessments = &snap.device.marker_assessments;
        let quality = assessments.len() == count;
        let selected = state.indices.len();
        ui.strong(format!(
            "{}: {selected} / {count}",
            tr(de, "Marker ausgewählt", "Markers selected")
        ));
        if count > 0 {
            if quality {
                let trusted = assessments.iter().filter(|a| a.trusted).count();
                ui.small(format!(
                    "{trusted} {} · {} {}",
                    tr(de, "verlässlich", "trusted"),
                    count - trusted,
                    tr(de, "Kandidaten", "candidates")
                ));
                ui.small(tr(
                    de,
                    "Live-Index, keine Messgenauigkeit. Details per Mauszeiger.",
                    "Live score, not accuracy. Hover for details.",
                ));
            }
            let height = ui.spacing().interact_size.y.max(
                ui.text_style_height(&egui::TextStyle::Button) + 2. * ui.spacing().button_padding.y,
            );
            // Nested scroll areas otherwise shrink to 64 pt on off-screen cards.
            const LIST_HEIGHT: f32 = 136.;
            let reveal = state.reveal.take();
            let mut list = egui::ScrollArea::vertical()
                .id_salt("scan_marker_rows")
                .min_scrolled_height(LIST_HEIGHT)
                .max_height(LIST_HEIGHT)
                .auto_shrink([false, true]);
            if let Some(i) = reveal {
                let offset =
                    (i as f32 + 0.5) * (height + ui.spacing().item_spacing.y) - LIST_HEIGHT / 2.;
                list = list.vertical_scroll_offset(offset.max(0.));
            }
            let rows = list.show_rows(ui, height, count, |ui, range| {
                for i in range {
                    let assessment = assessments.get(i).filter(|_| quality);
                    let label = if let Some(a) = assessment {
                        let score = a
                            .score
                            .map_or_else(|| "—".to_owned(), |v| format!("{v}/100"));
                        let kind = if a.trusted {
                            tr(de, "Verlässlich", "Trusted")
                        } else {
                            tr(de, "Kandidat", "Candidate")
                        };
                        format!("#{}   {score}   {kind}", i + 1)
                    } else {
                        format!("#{}   {}", i + 1, tr(de, "Ohne Bewertung", "Not rated"))
                    };
                    let label = match snap
                        .marker_roles
                        .get(i)
                        .filter(|_| snap.marker_roles.len() == count)
                    {
                        Some(MarkerRole::Reference) => {
                            format!("{label} · {}", tr(de, "Referenz", "Reference"))
                        }
                        Some(MarkerRole::Local) => {
                            format!("{label} · {}", tr(de, "Lokal", "Local"))
                        }
                        Some(MarkerRole::Object) => {
                            format!("{label} · {}", tr(de, "Objekt", "Object"))
                        }
                        None => label,
                    };
                    let on = state.indices.binary_search(&i).is_ok();
                    let button = egui::Button::selectable(on, label)
                        .truncate()
                        .min_size(egui::vec2(ui.available_width(), height));
                    let response = ui
                        .push_id((state.generation, i), |ui| {
                            ui.add_enabled(state.selectable(), button)
                        })
                        .inner;
                    if response.clicked() {
                        state.toggle(i);
                    }
                    let help = |ui: &mut egui::Ui| {
                        let [x, y, z] = snap.markers[i].position_mm;
                        ui.label(format!("XYZ: {x:.2}, {y:.2}, {z:.2} mm"));
                        if let Some(row) = assessment {
                            ui.label(format!(
                                "{}: {} · {}: {}",
                                tr(de, "Messungen", "Samples"),
                                row.samples,
                                tr(de, "Blickrichtungen", "Views"),
                                row.views
                            ));
                            for (label, value, unit) in [
                                (tr(de, "Position", "Position"), row.position_rms_mm, "mm"),
                                (tr(de, "Abstände", "Spacing"), row.spacing_rms_mm, "mm"),
                                (
                                    tr(de, "Reprojektion", "Reprojection"),
                                    row.reprojection_rms_px,
                                    "px",
                                ),
                            ] {
                                let v = value
                                    .map_or_else(|| "—".to_owned(), |x| format!("{x:.3} {unit}"));
                                ui.label(format!("{label} RMS: {v}"));
                            }
                        }
                    };
                    response.on_hover_ui(help).on_disabled_hover_ui(help);
                }
            });
            if reveal.is_some() {
                ui.scroll_to_rect(rows.inner_rect, Some(egui::Align::Center));
            }
        }
        let selected = state.indices.len();
        let edit_reason = if snap.recording_raw {
            Some(tr(de, "RAW-Aufnahme beenden.", "Stop RAW recording."))
        } else if snap.device.session_state == ScanSessionState::Scanning {
            Some(tr(
                de,
                "Scan stoppen, um den Markermodus oder Marker zu ändern.",
                "Stop scanning to change marker mode or edit markers.",
            ))
        } else if snap.device.session_state == ScanSessionState::Paused {
            Some(tr(
                de,
                "Pausierten Scan stoppen, um den Markermodus oder Marker zu ändern.",
                "Stop the paused scan to change marker mode or edit markers.",
            ))
        } else if snap.active_job.is_some() {
            Some(tr(
                de,
                "Verarbeitung abwarten.",
                "Wait for processing to finish.",
            ))
        } else if preview {
            Some(tr(
                de,
                "Zeitleistenvorschau beenden.",
                "Exit the timeline preview.",
            ))
        } else if snap
            .scene
            .iter()
            .any(|n| Some(n.id) == snap.active_node && n.locked)
        {
            Some(tr(de, "Scan entsperren.", "Unlock the scan."))
        } else if !state.selectable() {
            Some(tr(
                de,
                "Scan-Punktwolke wählen.",
                "Select a scan point cloud.",
            ))
        } else if count == 0 {
            Some(tr(de, "Keine Marker vorhanden.", "No markers available."))
        } else {
            None
        };
        let reason = edit_reason.or_else(|| {
            if count.saturating_sub(selected) < 4 || count == 4 {
                Some(tr(
                    de,
                    "Mindestens vier Marker behalten.",
                    "Keep at least four markers.",
                ))
            } else if selected == 0 {
                Some(tr(
                    de,
                    "Marker in 3D oder in der Liste anklicken.",
                    "Click markers in 3D or in the list.",
                ))
            } else {
                None
            }
        });
        if let Some(reason) = reason {
            state.confirming = false;
            ui.small(reason);
        }
        if selected > 0 && !state.confirming {
            let editable = snap.scan_marker_mode != MarkerMode::Reference
                && snap.marker_roles.len() == count
                && state.indices.iter().all(|&i| {
                    matches!(
                        snap.marker_roles.get(i),
                        Some(MarkerRole::Local | MarkerRole::Object)
                    )
                });
            if !editable {
                ui.small(tr(
                    de,
                    "Nur lokale und Objektmarker umstellen. Löschen gilt nur für diesen Scan.",
                    "Change only local and object markers. Deletion affects this scan only.",
                ));
            }
            ui.push_id(("marker_role", state.generation, &state.indices), |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (role, label, help) in [
                        (MarkerRole::Object, tr(de, "Für Ausrichtung", "Use for alignment"), tr(de, "Nur Marker am Objekt zum Ausrichten mehrerer Scans verwenden.", "Use only markers attached to the object to align scans.")),
                        (MarkerRole::Local, tr(de, "Nur Tracking", "Tracking only"), tr(de, "Für die Verfolgung behalten, nicht zum Ausrichten von Scans verwenden.", "Keep for tracking, exclude from scan alignment.")),
                    ] {
                        let selected = editable && state.indices.iter().all(|&i| snap.marker_roles[i] == role);
                        if ui.add_enabled(edit_reason.is_none() && editable, egui::Button::selectable(selected, label))
                            .on_hover_text(help).on_disabled_hover_text(help).clicked()
                            && !selected && let Some(node) = snap.active_node {
                            ctx.commands.push(UiCommand::Capture(CaptureCmd::SetMarkerRole {
                                epoch: snap.project_epoch, node, expected: snap.markers.clone(), indices: state.indices.clone(), role,
                            }));
                        }
                    }
                });
            });
        }
        // Keep the consent button in a separate ID space, scoped to the exact reviewed list.
        let consent = ui.make_persistent_id((
            "scan_delete",
            state.generation,
            state.confirming,
            &state.indices,
        ));
        ui.push_id(consent, |ui| {
            if state.confirming {
                if state
                    .indices
                    .iter()
                    .any(|&i| snap.marker_roles.get(i) == Some(&MarkerRole::Reference))
                {
                    ui.small(tr(
                        de,
                        "Referenzen nur in diesem Scan ausblenden. Die Vorlage bleibt unverändert.",
                        "Suppress references in this scan only. The template is unchanged.",
                    ));
                }
                ui.label(if de {
                    format!("{selected} Marker aus dem Scan löschen?")
                } else {
                    if selected == 1 {
                        "Delete one marker from the scan?".into()
                    } else {
                        format!("Delete {selected} markers from the scan?")
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr(de, "Abbrechen", "Cancel")).clicked() {
                        state.confirming = false;
                    }
                    if ui
                        .button(
                            RichText::new(tr(de, "Löschen bestätigen", "Confirm deletion"))
                                .color(STATUS_RED),
                        )
                        .clicked()
                        && reason.is_none()
                        && let Some(node) = snap.active_node
                    {
                        ctx.commands
                            .push(UiCommand::Capture(CaptureCmd::DeleteScanMarkers {
                                epoch: snap.project_epoch,
                                node,
                                expected: snap.markers.clone(),
                                indices: std::mem::take(&mut state.indices),
                            }));
                        state.confirming = false;
                    }
                });
            } else {
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(
                            reason.is_none(),
                            egui::Button::new(
                                RichText::new(tr(de, "Marker löschen", "Delete markers"))
                                    .color(STATUS_RED),
                            ),
                        )
                        .clicked()
                    {
                        state.confirming = true;
                    }
                    if ui
                        .add_enabled(
                            selected > 0,
                            egui::Button::new(tr(de, "Abwählen", "Deselect all")),
                        )
                        .clicked()
                    {
                        state.indices.clear();
                    }
                });
            }
        });
        if !crate::app::capture_active(snap) {
            let idle = snap.active_job.is_none() && !preview;
            ui.push_id(
                (
                    "scan_history",
                    snap.project_epoch,
                    snap.active_node,
                    state.generation,
                ),
                |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for (enabled, label, cmd) in [
                            (snap.can_undo, tr(de, "Rückgängig", "Undo"), SceneCmd::Undo),
                            (snap.can_redo, tr(de, "Wiederholen", "Redo"), SceneCmd::Redo),
                        ] {
                            if ui
                                .add_enabled(idle && enabled, egui::Button::new(label))
                                .on_hover_text(tr(
                                    de,
                                    "Projektverlauf ändern",
                                    "Change project history",
                                ))
                                .clicked()
                            {
                                state.confirming = false;
                                ctx.commands.push(UiCommand::Scene(cmd));
                            }
                        }
                    })
                },
            );
        }
        idle
    }
}
