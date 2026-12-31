use super::*;

#[cfg(test)]
mod tests;

#[derive(Debug, PartialEq)]
pub(super) enum Action {
    Close,
    Activate,
    Solve,
    Retake(usize),
}

pub(super) fn show(
    ui: &mut egui::Ui,
    s: &CalibrationWizardSnapshot,
    refine: &mut bool,
    selected: &mut Option<usize>,
) -> Option<Action> {
    let mut action = None;
    let report = s.solve_report.as_ref();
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
            "CBR1 · Letzter RAW-Satz"
        } else {
            "CBR1 · Aufnahme abgeschlossen"
        });
        ui.colored_label(ACCENT_CYAN, "9/9 Positionen");
        if ui
            .add_enabled(!busy, egui::Button::new("Fertig · Schließen"))
            .clicked()
        {
            action = Some(Action::Close);
        }
    });
    ui.horizontal_wrapped(|ui| {
        if busy {
            ui.spinner();
            ui.label("Berechnung läuft …");
        } else if saved {
            ui.colored_label(STATUS_GREEN, "Gespeichert und aktiviert");
        } else if passed {
            if s.review_only {
                ui.label("Offline neu berechnet · Werkstereo · keine Änderung am Scanner");
            } else {
                ui.colored_label(STATUS_GREEN, "Prüfung bestanden");
                if ui
                    .add_enabled(
                        *refine == s.solved_with_stereo,
                        egui::Button::new("Speichern und aktivieren"),
                    )
                    .on_disabled_hover_text("Geänderte Stereo-Option zuerst neu berechnen")
                    .clicked()
                {
                    action = Some(Action::Activate);
                }
            }
        } else if report.is_some() {
            ui.colored_label(STATUS_RED, "Prüfung nicht bestanden · Aktivierung gesperrt");
        }
        if !busy && !s.review_only && !saved {
            ui.checkbox(refine, "Stereo mitoptimieren");
            if ui.button("Neu berechnen").clicked() {
                action = Some(Action::Solve);
            }
        }
    });
    ui.separator();
    if let Some(slot) = *selected {
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("Position {} ersetzen?", slot + 1));
            ui.label("Die übrigen acht Aufnahmen bleiben erhalten.");
            if ui
                .add_enabled(!busy, egui::Button::new("Kamera und Laser starten"))
                .clicked()
            {
                action = Some(Action::Retake(slot));
            }
            if ui.button("Abbrechen").clicked() {
                *selected = None;
            }
        });
    } else if let Some((i, value)) = worst {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                STATUS_YELLOW,
                format!(
                    "Größte Laserabweichung: Position {} · {value:.3} mm RMS",
                    i + 1
                ),
            );
            if let Some(p) = &s.captured_slots[i] {
                ui.label(format!("Überstrahlt: {:.1} %", p.clipped_pct));
            }
            if ui
                .add_enabled(!busy, egui::Button::new("Position wiederholen"))
                .clicked()
            {
                *selected = Some(i);
            }
        });
    }
    ui.separator();
    egui::ScrollArea::vertical().id_salt("cbr1_finish_body").show(ui,|ui| {
        if let Some(e)=&s.last_error {ui.colored_label(STATUS_RED,e);}
        if let Some(r)=report {
            for reason in &r.gate_failures {ui.colored_label(STATUS_RED,reason);}
            for warning in &r.warnings {ui.colored_label(STATUS_YELLOW,warning);}
            ui.strong(format!("Laser-Tiefe gesamt · Werk {:.4} mm → Neu {:.4} mm RMS",r.factory_metrics.laser_depth_rms_mm,r.calibrated_metrics.laser_depth_rms_mm));
        }
        ui.small("RMS in mm je Position. Überstrahlt = höherer Anteil beider Kameras. Gelb: höchster RMS oder über 10 % überstrahlt.");
        ui.add_space(5.);
        egui::Grid::new("pose_scores").striped(true).min_col_width(26.).spacing([12.,5.]).show(ui,|ui|{
            for title in ["Pos.","Abstand","Neigung","Punkte","Überstrahlt","3D Werk","Laser Werk","Laser neu","Aktion"] {ui.strong(title);}
            ui.end_row();
            for p in s.captured_slots.iter().flatten() {
                let i=p.slot_index;
                let worst=worst.is_some_and(|(slot,_)|slot==i);
                let style=|text:String,alert:bool| if alert {RichText::new(text).color(STATUS_YELLOW).strong()} else {RichText::new(text)};
                ui.label(style((i+1).to_string(),worst));
                ui.label(format!("{:.0} mm",p.distance_mm));
                ui.label(format!("{:.1}°",p.tilt_deg));
                ui.label(p.dot_count.to_string());
                ui.label(style(format!("{:.1} %",p.clipped_pct),p.clipped_pct>10.));
                ui.label(format!("{:.3}",p.factory_cmm_rms_mm));
                ui.label(format!("{:.3}",p.laser_rms_mm));
                ui.label(style(p.solved_rms_mm.map_or_else(||"–".into(),|v|format!("{v:.3}")),worst));
                if ui.add_enabled(!busy,egui::Button::new("Neu aufnehmen").small()).clicked(){*selected=Some(i);}
                ui.end_row();
            }
        });
        if let Some(r)=report {
            ui.add_space(8.);
            ui.collapsing("Prüfwerte und einzelne Laserlinien",|ui|{
                let a=&r.factory_metrics;let b=&r.calibrated_metrics;
                ui.label(format!("3D-RMS: {:.4} → {:.4} mm · Maßfehler auf 180 mm: {:+.4} → {:+.4} mm",a.cmm_rms_3d_mm,b.cmm_rms_3d_mm,a.mean_scale_error_180mm_mm,b.mean_scale_error_180mm_mm));
                ui.label(format!("Stereo: {:.3} → {:.3} px · Basis: {:.3} → {:.3} mm · Drehung: {:.3}° · Tiefe: {:.1} mm",a.stereo_reproj_rms_px,b.stereo_reproj_rms_px,r.baseline_factory_mm,r.baseline_calibrated_mm,r.stereo_rotation_delta_deg,b.depth_span_mm));
                if let Some(h)=&r.holdout_calibrated_metrics {ui.label(format!("Zurückgehaltene Positionen: 3D {:.4} mm · Laser {:.4} mm RMS",h.cmm_rms_3d_mm,h.laser_depth_rms_mm));}
                for (x,y) in a.per_plane.iter().zip(&b.per_plane){ui.label(format!("Linie {}: {:.4} → {:.4} mm RMS · {} Messpunkte",y.plane_index+1,x.rms_depth_error_mm,y.rms_depth_error_mm,y.sample_count));}
            });
        }
        if let Some(dir)=&s.raw_directory {ui.add(egui::Label::new(format!("RAW: {}",dir.display())).wrap());}
        if let Some(path)=&s.saved_override_path {ui.add(egui::Label::new(format!("Kalibrierung: {path}")).wrap());}
    });
    action
}
