use super::*;
use egui::Ui;

pub fn navigation(ui: &mut Ui, c: &mut Controls, de: bool) {
    let t = |g, e| if de { g } else { e };
    let n = &mut c.navigation;
    ui.label(t("Projektion", "Projection"));
    ui.horizontal_wrapped(|ui| {
        ui.selectable_value(&mut n.orthographic, false, t("Perspektivisch", "Perspective"));
        ui.selectable_value(&mut n.orthographic, true, t("Orthogonal", "Orthographic"));
    });
    ui.weak(t("Orthogonal: Die Größe in der Ansicht ist unabhängig vom Abstand.",
              "Orthographic: The view scale is independent of depth."));
    ui.add_space(10.0);
    ui.label(t("Voreinstellungen", "Presets"));
    ui.horizontal_wrapped(|ui| {
        for (name, orbit, pan) in [
            ("Open3DScan", Button::Middle, Button::Secondary),
            (
                t("Links drehen", "Left orbit"),
                Button::Primary,
                Button::Middle,
            ),
            (
                t("Rechts drehen", "Right orbit"),
                Button::Secondary,
                Button::Middle,
            ),
        ] {
            if ui.button(name).clicked() {
                *n = Navigation {
                    orbit,
                    pan,
                    zoom: 1.0,
                    orthographic: n.orthographic,
                };
            }
        }
    });
    ui.add_space(10.0);
    egui::Grid::new("drag-bindings").show(ui, |ui| {
        for orbit in [true, false] {
            ui.label(if orbit {
                t("Drehen", "Orbit")
            } else {
                t("Schwenken", "Pan")
            });
            let (current, other) = if orbit {
                (&mut n.orbit, &mut n.pan)
            } else {
                (&mut n.pan, &mut n.orbit)
            };
            let name = |button| {
                let (_, en, ger) = BUTTONS.iter().find(|b| b.0 == button).unwrap();
                t(*ger, *en)
            };
            egui::ComboBox::from_id_salt(("drag", orbit))
                .selected_text(name(*current))
                .show_ui(ui, |ui| {
                    for (button, _, _) in BUTTONS {
                        if ui
                            .selectable_label(*current == button, name(button))
                            .clicked()
                        {
                            if *other == button {
                                *other = *current;
                            }
                            *current = button;
                        }
                    }
                });
            ui.end_row();
        }
    });
    ui.weak(t(
        "Doppelte Belegung tauscht die Tasten. Umschalt + Drehen schwenkt ebenfalls.",
        "Choosing an occupied button swaps assignments. Shift + orbit also pans.",
    ));
    if [n.orbit, n.pan].contains(&Button::Primary) {
        let spare = if [n.orbit, n.pan].contains(&Button::Middle) {
            t("rechts", "right")
        } else {
            t("Mitte", "middle")
        };
        ui.label(format!(
            "{} {spare}",
            t(
                "Bei aktiver Auswahl bleibt links frei. Ersatztaste:",
                "Selection keeps the left button. Replacement:"
            )
        ));
    }
    ui.add_space(12.0);
    ui.label(t(
        "Mausrad · Zoomempfindlichkeit",
        "Mouse wheel · zoom sensitivity",
    ));
    let mut speed = n.zoom.abs();
    let mut invert = n.zoom < 0.0;
    ui.add(egui::Slider::new(&mut speed, 0.1..=4.0).suffix("×"));
    ui.checkbox(
        &mut invert,
        t("Zoomrichtung umkehren", "Reverse zoom direction"),
    );
    n.zoom = if invert { -speed } else { speed };
}

pub fn hotkeys(ui: &mut Ui, c: &mut Controls, de: bool) {
    let t = |g, e| if de { g } else { e };
    ui.weak(t(
        "Kürzel anklicken und neue Tastenkombination drücken. Strg+Komma öffnet die Einstellungen.",
        "Click a shortcut and press a new key combination. Ctrl+Comma opens settings.",
    ));
    if ui
        .button(t(
            "Standardbelegung wiederherstellen",
            "Restore default shortcuts",
        ))
        .clicked()
    {
        c.bindings = Controls::default().bindings;
    }
    ui.add_space(8.0);
    egui::Grid::new("shortcut-bindings")
        .striped(true)
        .show(ui, |ui| {
            for (i, &(_, id, ger, en, _)) in ACTIONS.iter().enumerate() {
                ui.label(t(ger, en));
                let label = c.bindings[i].map_or_else(|| "—".to_owned(), Chord::label);
                let response = ui.button(label);
                let warning = ui.make_persistent_id(("conflict", id));
                if response.clicked() {
                    ui.data_mut(|d| d.remove::<String>(warning));
                }
                egui::Popup::menu(&response).show(|ui| {
                    ui.label(t("Tastenkombination drücken …", "Press a shortcut …"));
                    if !response.clicked()
                        && let Some(chord) =
                            ui.input(|input| input.events.iter().find_map(Chord::from_event))
                    {
                        if let Some((ger, en)) = c.conflict(i, chord) {
                            let message = format!(
                                "{} · {}: {}",
                                chord.label(),
                                t("Belegt", "In use"),
                                t(ger, en)
                            );
                            ui.data_mut(|d| d.insert_temp(warning, message));
                        } else {
                            c.bindings[i] = Some(chord);
                            ui.close();
                        }
                    }
                    if let Some(message) = ui.data(|d| d.get_temp::<String>(warning)) {
                        ui.colored_label(ui.visuals().warn_fg_color, message);
                    }
                    if ui.button(t("Abbrechen", "Cancel")).clicked() {
                        ui.close();
                    }
                });
                if ui.small_button(t("Lösen", "Clear")).clicked() {
                    c.bindings[i] = None;
                }
                ui.end_row();
            }
        });
}
