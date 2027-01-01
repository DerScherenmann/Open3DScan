use super::*;

#[cfg(test)]
mod tests;
mod support;

#[derive(Debug, PartialEq)]
pub(super) enum Action {
    Close,
    Activate,
    Solve,
    Retake(usize),
    Supplement(usize, usize),
    ReviewExtras,
}

pub(super) fn show(
    ui: &mut egui::Ui,
    s: &CalibrationWizardSnapshot,
    refine: &mut bool,
    selected: &mut Option<usize>,
    de: bool,
) -> Option<Action> {
    let tr = |a: &'static str,b: &'static str| if de { a } else { b };
    let mut action = None;
    if let Some(direction) = s.supplemental_direction {
        ui.heading(if de { "CBR1 · Zusatzaufnahme (Einzelbild)" } else { "CBR1 · Supplemental view (single frame)" });
        if let Some(error) = &s.last_error {
            ui.colored_label(STATUS_RED, error);
        } else if let Some(dir) = &s.raw_directory {
            ui.label(format!("Pos. {} · {} {direction} · RAW: {}", s.active_slot + 1,
                if de { "Neigung" } else { "Tilt" }, dir.display()));
            ui.label(if de { "Separat gespeichert. Basis und aktives Profil unverändert." } else { "Saved separately. Base and active profile unchanged." });
            if ui.button(if de { "Laserflächen mit Zusatzaufnahme neu berechnen" } else { "Refit laser sheets with supplemental view" }).clicked() {
                return Some(Action::ReviewExtras);
            }
        }
        return ui.button(if de { "Schließen" } else { "Close" }).clicked().then_some(Action::Close);
    }
    let view_id = ui.make_persistent_id(("cbr1-yz", &s.raw_directory));
    let mut spatial_open = !s.spatial.is_empty() && ui.data(|d| d.get_temp::<bool>(view_id)).unwrap_or(false);
    let report = s.solve_report.as_ref();
    // The solver counts observations, including all members of each base burst.
    let base_frames: usize = s.captured_slots.iter().flatten().map(|p| p.frame_count).sum();
    let extras = report.map_or(0, |r| r.calibrated_metrics.pose_count.saturating_sub(base_frames));
    let passed = report.is_some_and(|r| r.safety_passed && r.gate_failures.is_empty());
    let saved = s.saved_override_path.is_some();
    let busy = s.solving;
    let worst = s
        .captured_slots
        .iter()
        .flatten()
        .filter_map(|p| p.solved_rms_mm.map(|v| (p.slot_index, v)))
        .max_by(|a, b| a.1.total_cmp(&b.1));
    ui.horizontal_wrapped(|ui| {
        ui.heading(if s.review_only {
            tr("CBR1 · Letzter RAW-Satz", "CBR1 · Last RAW set")
        } else {
            tr("CBR1 · Aufnahme abgeschlossen", "CBR1 · Capture complete")
        });
        if extras > 0 {
            ui.colored_label(ACCENT_CYAN, format!("{base_frames} + {extras} RAW"));
        } else {
            ui.colored_label(ACCENT_CYAN, format!("{}/9 {}",s.captured_slots.iter().flatten().count(),tr("Positionen","poses")));
        }
        if !s.spatial.is_empty() {
            let label = if spatial_open {
                if de { "Prüfwerte" } else { "Results" }
            } else if de { "Y/Z · Zusatzaufnahme" } else { "Y/Z · Supplemental view" };
            if ui.selectable_label(spatial_open, label).clicked() {
                spatial_open = !spatial_open;
                ui.data_mut(|d| d.insert_temp(view_id, spatial_open));
            }
        }
        if ui
            .add_enabled(!busy, egui::Button::new(tr("Fertig · Schließen", "Done · Close")))
            .clicked()
        {
            action = Some(Action::Close);
        }
    });
    ui.horizontal_wrapped(|ui| {
        if busy {
            ui.spinner();
            ui.label(tr("Berechnung läuft …", "Solving …"));
        } else if saved {
            ui.colored_label(STATUS_GREEN, tr("Gespeichert und aktiviert", "Saved and activated"));
        } else if passed {
            if s.review_only {
                ui.label(tr("Offline neu berechnet · Werkstereo · keine Änderung am Scanner", "Recalculated offline · Factory stereo · Scanner unchanged"));
            } else {
                ui.colored_label(STATUS_GREEN, tr("Prüfung bestanden", "Checks passed"));
                if ui
                    .add_enabled(
                        *refine == s.solved_with_stereo,
                        egui::Button::new(tr("Speichern und aktivieren", "Save and activate")),
                    )
                    .on_disabled_hover_text(tr("Geänderte Stereo-Option zuerst neu berechnen", "Recalculate with the new stereo option first"))
                    .clicked()
                {
                    action = Some(Action::Activate);
                }
            }
        } else if report.is_some() {
            ui.colored_label(STATUS_RED, tr("Prüfung nicht bestanden · Aktivierung gesperrt", "Checks failed · Activation blocked"));
        }
        if !busy && !s.review_only && !saved {
            ui.checkbox(refine, tr("Stereo mitoptimieren", "Refine stereo"));
            if ui.add_enabled(ready_to_solve(s), egui::Button::new(if de { "Neu berechnen" } else { "Recalculate" })).clicked() {
                action = Some(Action::Solve);
            }
        }
    });
    ui.separator();
    if let Some(slot) = *selected {
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("{} {}{}?",tr("Position", "Replace pose"),slot+1,tr(" ersetzen", "")));
            ui.label(if extras > 0 { tr("Neuer Basissatz ohne Zusätze. RAW bleibt erhalten.", "New base set without extras. RAW is kept.") } else { tr("Die übrigen acht Aufnahmen bleiben erhalten.", "The other eight captures are kept.") });
            if ui
                .add_enabled(!busy, egui::Button::new(tr("Kamera und Laser starten", "Start camera and laser")))
                .clicked()
            {
                action = Some(Action::Retake(slot));
            }
            if ui.button(tr("Abbrechen", "Cancel")).clicked() {
                *selected = None;
            }
        });
    } else if let Some((i, value)) = worst {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                STATUS_YELLOW,
                format!(
                    "{} {} · {value:.3} mm RMS",tr("Größte Laserabweichung: Position", "Largest laser deviation: pose"),
                    i + 1
                ),
            );
            if let Some(p) = &s.captured_slots[i] {
                ui.label(format!("{}: {:.1} %",tr("Überstrahlt", "Clipped"), p.clipped_pct));
            }
            if ui
                .add_enabled(!busy, egui::Button::new(tr("Position wiederholen", "Retake pose")))
                .clicked()
            {
                *selected = Some(i);
            }
        });
    }
    ui.separator();
    egui::ScrollArea::vertical().id_salt(("cbr1_finish_body",spatial_open)).show(ui,|ui| {
        if let Some(e)=&s.last_error {ui.colored_label(STATUS_RED,e);}
        if spatial_open {
            if let Some(target) = support::show(ui, s, de, !busy && selected.is_none()) {
                action = Some(target);
            }
            return;
        }
        if let Some(r)=report {
            for reason in &r.gate_failures {ui.colored_label(STATUS_RED,reason);}
            ui.strong(format!("{} {:.4} mm → {} {:.4} mm RMS",tr("Laser-Tiefe gesamt · Werk", "Total laser depth · Factory"),r.factory_metrics.laser_depth_rms_mm,tr("Neu","New"),r.calibrated_metrics.laser_depth_rms_mm));
        }
        if extras > 0 {
            match (&s.original_holdout, report.and_then(|r| r.holdout_calibrated_metrics.as_ref())) {
                (Some(a), Some(b)) if [a,b].iter().all(|m| m.laser_sample_count > 0 && m.laser_depth_rms_mm.is_finite()) => {
                    let label = if de { "Prüfung 4/9 · Basis → mit Zusatz" } else { "Test 4/9 · base → with extras" };
                    let text = format!("{label}: {:.5} → {:.5} mm RMS · n={} → {}", a.laser_depth_rms_mm, b.laser_depth_rms_mm, a.laser_sample_count, b.laser_sample_count);
                    if a.laser_sample_count != b.laser_sample_count {
                        ui.colored_label(STATUS_YELLOW, format!("{text} · {}", if de { "Anzahl geändert" } else { "Count changed" }));
                    } else if b.laser_depth_rms_mm > a.laser_depth_rms_mm {
                        ui.colored_label(STATUS_YELLOW, format!("{text} · {}", if de { "RMS gestiegen" } else { "RMS increased" }));
                    } else {
                        ui.label(text);
                    }
                }
                _ => { ui.colored_label(STATUS_YELLOW, if de { "Kein Prüfvergleich verfügbar" } else { "Test comparison unavailable" }); }
            }
            ui.small(if de { "Tabelle und Tiefenabdeckung: neun Basispositionen." } else { "Table and depth coverage: nine base positions." });
        } else {
            ui.small(tr("RMS in mm je Position. Überstrahlt = höherer Anteil beider Kameras. Gelb: höchster RMS oder über 10 % überstrahlt.", "RMS in mm per pose. Clipping is the higher fraction of the two cameras. Yellow: highest RMS or over 10% clipped."));
        }
        ui.add_space(5.);
        ui.small(if de { "n = Stereopaare · Mittelwert ± Standardabweichung · Zusatzaufnahme: Einzelbild" }
                 else { "n = stereo pairs · Mean ± standard deviation · Supplemental view: single frame" });
        let compact = ui.available_width() < 710.;
        let row = |ui: &mut egui::Ui, p: &scan_backend::calibration_worker::CapturedPoseSummary, selected: &mut Option<usize>| {
            let i = p.slot_index;
            let highlight = worst.is_some_and(|(slot,_)|slot==i);
            let style = |text:String,alert:bool| if alert {RichText::new(text).color(STATUS_YELLOW).strong()} else {RichText::new(text)};
            ui.label(style(format!("{} · n={}",i+1,p.frame_count),highlight));
            ui.small(pose_stats(p));
            ui.small(format!("{} {}",p.dot_count, if de {"Punkte"} else {"dots"})).on_hover_text(if de {
                format!("{} Laserbeobachtungen", p.laser_samples)
            } else { format!("{} laser observations", p.laser_samples) });
            ui.label(style(format!("{}{:.1} %",if !compact {""} else if de {"Überstrahlt: "} else {"Clipped: "},p.clipped_pct),p.clipped_pct>10.));
            let solved = p.solved_rms_mm.map_or_else(||"–".into(),|v|format!("{v:.3}"));
            if compact {
                ui.small(format!("{}: {:.3} mm",if de {"3D Werk"} else {"Factory 3D"},p.factory_cmm_rms_mm));
                ui.label(style(format!("Laser: {:.3} → {solved} mm",p.laser_rms_mm),highlight));
            } else {
                ui.label(format!("{:.3}",p.factory_cmm_rms_mm));
                ui.label(format!("{:.3}",p.laser_rms_mm));
                ui.label(style(solved,highlight));
            }
            if ui.add_enabled(!busy,egui::Button::new(if de {"Neu aufnehmen"} else {"Retake"}).small()).clicked(){*selected=Some(i);}
        };
        if compact {
            for p in s.captured_slots.iter().flatten() {
                ui.separator();
                ui.horizontal_wrapped(|ui| row(ui,p,selected));
            }
        } else {
            egui::Grid::new("pose_scores").striped(true).min_col_width(26.).spacing([7.,5.]).show(ui,|ui|{
                let titles = if de { ["Pos.","Abstand · Neigung","Punkte","Überstrahlt","3D Werk","Laser Werk","Laser neu","Aktion"] }
                    else { ["Pose","Distance · tilt","Dots","Clipped","3D factory","Laser factory","Laser fit","Action"] };
                for title in titles {ui.strong(title);}
                ui.end_row();
                for p in s.captured_slots.iter().flatten() {
                    row(ui,p,selected);
                    ui.end_row();
                }
            });
        }
        if let Some(r)=report {
            for warning in &r.warnings {ui.colored_label(STATUS_YELLOW,warning);}
            ui.add_space(8.);
            ui.collapsing(tr("Prüfwerte und einzelne Laserlinien", "Metrics and individual laser lines"),|ui|{
                let a=&r.factory_metrics;let b=&r.calibrated_metrics;
                ui.label(format!("3D-RMS: {:.4} → {:.4} mm · Maßfehler auf 180 mm: {:+.4} → {:+.4} mm",a.cmm_rms_3d_mm,b.cmm_rms_3d_mm,a.mean_scale_error_180mm_mm,b.mean_scale_error_180mm_mm));
                ui.label(format!("Stereo: {:.3} → {:.3} px · Basis: {:.3} → {:.3} mm · Drehung: {:.3}° · Tiefe: {:.1} mm",a.stereo_reproj_rms_px,b.stereo_reproj_rms_px,r.baseline_factory_mm,r.baseline_calibrated_mm,r.stereo_rotation_delta_deg,b.depth_span_mm));
                if let Some(h)=&r.holdout_calibrated_metrics {ui.label(format!("Zurückgehaltene Positionen: 3D {:.4} mm · Laser {:.4} mm RMS",h.cmm_rms_3d_mm,h.laser_depth_rms_mm));}
                if let (Some(a), Some(b)) = (&s.original_holdout, &r.holdout_calibrated_metrics) {
                    for x in &a.per_plane {
                        if let Some(y) = b.per_plane.iter().find(|p| p.plane_index == x.plane_index) {
                            let text = format!("4/9 · Laser-ID {}: {:.5} → {:.5} mm RMS · n={} → {}", x.plane_index, x.rms_depth_error_mm, y.rms_depth_error_mm, x.sample_count, y.sample_count);
                            if y.rms_depth_error_mm > x.rms_depth_error_mm || x.sample_count != y.sample_count {
                                ui.colored_label(STATUS_YELLOW, text);
                            } else {
                                ui.label(text);
                            }
                        }
                    }
                }
                for (x,y) in a.per_plane.iter().zip(&b.per_plane){ui.label(format!("Laser-ID {}: {:.4} → {:.4} mm RMS · {} Messpunkte",y.plane_index,x.rms_depth_error_mm,y.rms_depth_error_mm,y.sample_count));}
            });
        }
        if let Some(dir)=&s.raw_directory {ui.add(egui::Label::new(format!("RAW: {}",dir.display())).wrap());}
        if let Some(path)=&s.saved_override_path {ui.add(egui::Label::new(format!("Kalibrierung: {path}")).wrap());}
    });
    action
}