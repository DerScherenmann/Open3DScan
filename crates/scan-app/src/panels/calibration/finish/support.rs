use super::*;
use scan_backend::calibration_worker::{SheetSupport, supplemental_target};

fn label(s: &SheetSupport, de: bool) -> String {
    let mut name = format!("Pos. {} · Laser-ID {}", s.position, s.line);
    if s.extra != 0 {
        name.push_str(&format!(" · +{}", s.extra));
    }
    if let Some([a, b]) = s.rows {
        name.push_str(&format!(
            " · IR1 {} {a}–{b}",
            if de { "Zeilen" } else { "rows" }
        ));
    }
    name
}

pub(super) fn show(
    ui: &mut egui::Ui,
    s: &CalibrationWizardSnapshot,
    de: bool,
    enabled: bool,
) -> Option<Action> {
    let tr = |a: &'static str, b: &'static str| if de { a } else { b };
    let mut action = None;
    let extras = s.spatial.iter().map(|v| v.extra).max().unwrap_or_default();
    ui.strong(format!(
        "{} · 9 + {extras}",
        tr("Y/Z-Stützung je Laserblatt", "Y/Z support by laser sheet")
    ));
    ui.small(tr("Y/Z-Hülle aus Werkgeometrie je Laser-ID (0–6). Zusätze zählen auch beim Laserfit. Keine Filterung durch die Hülle.","Factory Y/Z hull per laser ID (0–6). Extras also enter the laser fit. No hull filtering."));
    if let Some(p) = s.spatial.iter().find(|p| p.inside != 0 && p.outside != 0) {
        ui.label(format!(
            "{}: {} · {} {} · {} {} · {} {}",
            tr(
                "Größte Teillücke nach Anteil",
                "Largest partial gap by fraction"
            ),
            label(p, de),
            tr("innen", "inside"),
            p.inside,
            tr("außen", "outside"),
            p.outside,
            tr("unbekannt", "unknown"),
            p.unknown
        ));
    }
    let mut offered = Vec::new();
    for sheet in &s.spatial {
        let Some(direction) = sheet.direction() else {
            continue;
        };
        if offered.contains(&sheet.position) {
            continue;
        }
        offered.push(sheet.position);
        let target = supplemental_target(sheet.position, direction).unwrap();
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                STATUS_YELLOW,
                format!(
                    "{} · {} {}/{}",
                    label(sheet, de),
                    tr("außen", "outside"),
                    sheet.outside,
                    sheet.inside + sheet.outside
                ),
            );
            ui.label(format!(
                "{:.0}–{:.0} mm",
                target.dist_min_mm, target.dist_max_mm
            ));
            let tilt = tr("Neigung", "Tilt");
            let name = |d| {
                format!(
                    "{tilt} {d} {}",
                    match d {
                        6 => "↑ +Y / UP",
                        7 => "↓ −Y",
                        8 => "→ +X",
                        _ => "← −X",
                    }
                )
            };
            let key = ui.make_persistent_id(("tilt", &s.raw_directory, extras, sheet.position));
            let mut selected = ui
                .data(|data| data.get_temp::<usize>(key))
                .unwrap_or(direction);
            egui::ComboBox::from_id_salt(("supplement", sheet.position))
                .selected_text(name(selected))
                .show_ui(ui, |ui| {
                    for d in 6..=9 {
                        if supplemental_target(sheet.position, d).is_ok() {
                            ui.selectable_value(&mut selected, d, name(d));
                        }
                    }
                });
            ui.data_mut(|data| data.insert_temp(key, selected));
            if ui
                .add_enabled(
                    enabled,
                    egui::Button::new(tr(
                        "Zusatzaufnahme · Laser starten",
                        "Supplemental view · Start laser",
                    )),
                )
                .clicked()
            {
                action = Some(Action::Supplement(sheet.position, selected));
            }
        });
    }
    if !offered.is_empty() {
        ui.small(tr("Vorschlag nach IR1-Zeilen: oben 8, unten 9. Automatische Einzelaufnahme in separatem RAW. Keine Verbesserung garantiert.","Suggestion by IR1 rows: upper 8, lower 9. Automatic single capture in separate RAW. No guaranteed improvement."));
    } else if s.spatial.iter().all(|v| v.inside + v.outside == 0) {
        ui.label(tr("Y/Z nicht bestimmbar", "Y/Z unavailable"));
    }
    ui.strong(tr(
        "Alle Positionen · nach Außenanteil der bewertbaren Punkte",
        "All views · by outside fraction of assessed points",
    ));
    ui.small(tr("IR1-Zeilen: kleinste und größte Zeile außerhalb. ? = ungültig oder zu wenig Vergleichsdaten. Zusatzaufnahme für Pos. 1/5 und 6/7.","IR1 rows: minimum and maximum outside rows. ? = invalid or insufficient comparison data. Supplemental capture for positions 1/5 and 6/7."));
    for p in &s.spatial {
        let counts = if p.inside + p.outside + p.unknown == 0 {
            tr("keine Messpunkte", "no samples").to_owned()
        } else {
            format!(
                "{} {} · {} {} · ? {}",
                tr("innen", "inside"),
                p.inside,
                tr("außen", "outside"),
                p.outside,
                p.unknown
            )
        };
        ui.label(format!("{} · {counts}", label(p, de)));
    }
    action
}
