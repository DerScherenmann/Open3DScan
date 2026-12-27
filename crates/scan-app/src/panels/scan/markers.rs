use super::*;
use scan_api::SceneCmd;

impl ScanPanel {
    pub(super) fn marker_list(&self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let snap = ctx.snap;
        let state = &mut ctx.interaction.scan_markers;
        // The shell only installs the timeline preview on its viewport snapshot, after the sidebar.
        let preview = snap.timeline_preview.is_some()
            || self.timeline_draft.is_some_and(|(epoch, id, base, frame)| {
                epoch == snap.project_epoch && Some(id) == snap.active_node && base != frame
            });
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
        let reason = if snap.recording_raw {
            Some(tr(de, "RAW-Aufnahme beenden.", "Stop RAW recording."))
        } else if snap.device.session_state == ScanSessionState::Scanning {
            Some(tr(
                de,
                "Zum Löschen den Scan stoppen.",
                "Stop scanning to delete markers.",
            ))
        } else if snap.device.session_state == ScanSessionState::Paused {
            Some(tr(
                de,
                "Zum Löschen den pausierten Scan stoppen.",
                "Stop the paused scan to delete markers.",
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
        } else if count.saturating_sub(selected) < 4 || count == 4 {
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
        };
        if let Some(reason) = reason {
            state.confirming = false;
            ui.small(reason);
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
    }
}
