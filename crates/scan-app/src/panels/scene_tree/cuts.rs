//! Ordered, editable cloud history: orientation, cuts, filters and masks.
use super::{AppStateSnapshot, PanelCtx, STATUS_YELLOW, SceneNodeKind, UiCommand};
use crate::ui_kit::{fields, primary_button};
use scan_api::CloudFilterKind as Filter;
use scan_api::{CoordAlignAction as Action, CutHistory, EditCmd, FloorCut};

fn orientation_label(action: Action, de: bool) -> &'static str {
    let tr = |a, b| if de { a } else { b };
    match action {
        Action::AutoPcaXy { .. } => {
            tr("Automatisch ausrichten (PCA, X-Y)", "Auto-align (PCA, X-Y)")
        }
        Action::PlaneToXy { .. } => tr("Ebene auf X-Y ausrichten", "Plane to X-Y"),
        Action::PlaceOnXyPlane => tr("Auf X-Y-Ebene setzen", "Place on X-Y plane"),
        Action::CenterOnZAxis => tr("Auf Z-Achse zentrieren", "Center on Z axis"),
        Action::AutoPca { .. } => tr("Automatisch ausrichten (PCA)", "Auto-align (PCA)"),
        Action::PlaneToXz { .. } => tr("Ebene auf X-Z ausrichten", "Plane to X-Z"),
        Action::PlaceOnXzPlane => tr("Auf X-Z-Ebene setzen", "Place on X-Z plane"),
        Action::CenterOnYAxis => tr("Auf Y-Achse zentrieren", "Center on Y axis"),
        Action::CenterOrigin => tr("Im Ursprung zentrieren", "Center at origin"),
        Action::Transform { .. } => tr("Transformieren", "Transform"),
    }
}

fn orientation_fields(ui: &mut egui::Ui, action: &mut Action, de: bool) {
    let tr = |a, b| if de { a } else { b };
    let center = if matches!(action, Action::AutoPcaXy { .. } | Action::PlaneToXy { .. }) {
        orientation_label(Action::CenterOnZAxis, de)
    } else {
        orientation_label(Action::CenterOnYAxis, de)
    };
    match action {
        Action::AutoPcaXy {
            place_on_xy,
            center_xy,
        } => {
            fields::toggle(
                ui,
                place_on_xy,
                orientation_label(Action::PlaceOnXyPlane, de),
            );
            fields::toggle(ui, center_xy, center);
        }
        Action::AutoPca {
            place_on_xz,
            center_xz,
        } => {
            fields::toggle(
                ui,
                place_on_xz,
                tr("Auf X-Z-Ebene setzen", "Place on X-Z plane"),
            );
            fields::toggle(ui, center_xz, center);
        }
        Action::PlaneToXy {
            points,
            flip_up,
            center_xy: center_horizontal,
        }
        | Action::PlaneToXz {
            points,
            flip_up,
            center_xz: center_horizontal,
        } => {
            ui.label(tr(
                "Gespeicherte Punkte (X, Y, Z)",
                "Saved points (X, Y, Z)",
            ));
            for (i, [x, y, z]) in points.iter().enumerate() {
                ui.label(format!("P{}: ({x}, {y}, {z}) mm", i + 1));
            }
            fields::toggle(
                ui,
                flip_up,
                tr("Ober- und Unterseite tauschen", "Flip up/down"),
            );
            fields::toggle(ui, center_horizontal, center);
        }
        Action::Transform {
            rot_deg,
            translate_mm,
        } => {
            ui.label(tr("Drehung", "Rotation"));
            ui.horizontal_wrapped(|ui| {
                fields::vector(ui, rot_deg, -180.0..=180.0, 0.1, ["° X", "° Y", "° Z"]);
            });
            ui.label(tr("Verschiebung", "Translation"));
            ui.horizontal_wrapped(|ui| {
                fields::vector(
                    ui,
                    translate_mm,
                    -250.0..=250.0,
                    0.1,
                    [" mm X", " mm Y", " mm Z"],
                );
            });
        }
        Action::PlaceOnXyPlane
        | Action::CenterOnZAxis
        | Action::PlaceOnXzPlane
        | Action::CenterOnYAxis
        | Action::CenterOrigin => {}
    }
}

fn filter_label(kind: Filter, de: bool, local: bool) -> &'static str {
    if local {
        return match (kind, de) {
            (Filter::Quality, true) => "Qualität lokal",
            (Filter::Quality, false) => "Local quality",
            (Filter::Outliers, true) => "Ausreißer lokal",
            (Filter::Outliers, false) => "Local outliers",
            (Filter::Islands, true) => "Inseln lokal",
            (Filter::Islands, false) => "Local islands",
        };
    }
    match (kind, de) {
        (Filter::Quality, true) => "Qualität",
        (Filter::Quality, false) => "Quality",
        (Filter::Outliers, true) => "Ausreißer",
        (Filter::Outliers, false) => "Outliers",
        (Filter::Islands, true) => "Inseln",
        (Filter::Islands, false) => "Islands",
    }
}

pub(super) struct Editor {
    epoch: u64,
    history: CutHistory,
    index: usize,
    step: FloorCut,
}

fn blocked(s: &AppStateSnapshot, h: &CutHistory, busy: bool, de: bool) -> Option<&'static str> {
    let tr = |a, b| if de { a } else { b };
    if let Some(reason) = super::history_blocked(s, busy, de) {
        return Some(reason);
    }
    if !s.scene.iter().any(|n| {
        n.id == h.target && n.kind == SceneNodeKind::PointCloud && !n.locked && n.vertex_count > 0
    }) {
        Some(tr(
            "Punktwolke gesperrt, leer oder entfernt.",
            "Cloud locked, empty or removed.",
        ))
    } else if !s.cuts.contains(h)
        || !s
            .cloud_sources
            .iter()
            .any(|c| c.node == h.target && c.revision == h.revision)
    {
        Some(tr(
            "Punktwolke oder Verlauf geändert.",
            "Cloud or history has changed.",
        ))
    } else {
        None
    }
}

pub(super) fn branch(
    ui: &mut egui::Ui,
    s: &AppStateSnapshot,
    h: &CutHistory,
    editor: &mut Option<Editor>,
    busy: bool,
    de: bool,
) {
    let tr = |a, b| if de { a } else { b };
    let heading = if h
        .steps
        .iter()
        .any(|step| step.orientation.is_some() || step.filter.is_some())
    {
        tr("Bearbeitung", "Edits")
    } else {
        tr("Beschneiden", "Trim")
    };
    let icon = if h.steps.iter().all(|v| v.filter.is_some()) {
        super::Icon::Filter
    } else if h.steps.iter().any(|v| v.orientation.is_some()) {
        super::Icon::Edit
    } else {
        super::Icon::Trim
    };
    super::cad::group(
        ui,
        ("floor-cuts", s.project_epoch, h.target.0),
        icon,
        &format!("{heading} ({})", h.steps.len()),
        true,
        |ui| {
            let reason = blocked(s, h, busy, de);
            let mut draw = |ui: &mut egui::Ui, index: usize, step: &FloorCut| {
                let suffix = if step.enabled {
                    ""
                } else {
                    tr(" · Aus", " · Off")
                };
                let review = step.registration.as_ref().is_some_and(|f| f.needs_review);
                let suffix = if review {
                    format!("{suffix} · {}", tr("Prüfen", "Review"))
                } else {
                    suffix.to_owned()
                };
                let label = if let Some(fit) = &step.registration {
                    format!(
                        "{}. {} → #{}{suffix}",
                        index + 1,
                        tr("Registrierung", "Registration"),
                        fit.reference.0
                    )
                } else if let Some(action) = step.orientation {
                    format!("{}. {}{suffix}", index + 1, orientation_label(action, de))
                } else if let Some((kind, v)) = step.filter {
                    let amount = if kind == Filter::Outliers {
                        format!("{v} σ")
                    } else {
                        format!("{}%", (v * 10000.).round() / 100.)
                    };
                    format!(
                        "{}. {} · {amount}{suffix}",
                        index + 1,
                        filter_label(kind, de, step.original_ids.is_some())
                    )
                } else if let Some(ids) = &step.original_ids {
                    format!(
                        "{}. {} · {}{suffix}",
                        index + 1,
                        tr("Maske", "Mask"),
                        ids.len()
                    )
                } else {
                    format!(
                        "{}. {} · {} mm{suffix}",
                        index + 1,
                        tr("Boden", "Floor"),
                        step.distance_mm
                    )
                };
                ui.push_id((h.revision, index), |ui| {
                    use super::{
                        Icon,
                        cad::{Status, row},
                    };
                    let icon = if step.registration.is_some() {
                        Icon::Align
                    } else if step.orientation.is_some() {
                        Icon::Axes
                    } else if step.filter.is_some() {
                        Icon::Filter
                    } else if step.original_ids.is_some() {
                        Icon::LassoSelect
                    } else {
                        Icon::Trim
                    };
                    let status = if !step.enabled {
                        Status::Off
                    } else if review {
                        Status::Review
                    } else {
                        Status::Current
                    };
                    let action = if step.orientation.is_some() {
                        tr("Ausrichtung bearbeiten", "Edit orientation")
                    } else if step.filter.is_some() {
                        tr("Filter bearbeiten", "Edit filter")
                    } else if step.original_ids.is_some() {
                        tr("Ausschlussmaske bearbeiten", "Edit exclusion mask")
                    } else {
                        tr("Bodenschnitt bearbeiten", "Edit floor cut")
                    };
                    let response = row(ui, icon, &label, status, reason.is_none(), de)
                        .on_hover_text(action)
                        .on_disabled_hover_text(reason.unwrap_or_default());
                    let mut open = response.clicked();
                    let mut toggle = false;
                    if reason.is_none() {
                        response.context_menu(|ui| {
                            if ui.button(action).clicked() {
                                open = true;
                                ui.close();
                            }
                            let label = if step.enabled {
                                tr("Unterdrücken…", "Suppress…")
                            } else {
                                tr("Aktivieren…", "Enable…")
                            };
                            if ui.button(label).clicked() {
                                toggle = true;
                                ui.close();
                            }
                        });
                    }
                    if open || toggle {
                        let mut step = step.clone();
                        step.enabled ^= toggle;
                        *editor = Some(Editor {
                            epoch: s.project_epoch,
                            history: h.clone(),
                            index,
                            step,
                        });
                    }
                });
            };
            // Never reorder history: only adjacent cuts form a trim group.
            let is_trim = |step: &FloorCut| {
                step.orientation.is_none() && step.filter.is_none() && step.registration.is_none()
            };
            let mut offset = 0;
            for run in h.steps.chunk_by(|a, b| is_trim(a) == is_trim(b)) {
                let mut render = |ui: &mut egui::Ui| {
                    for (i, step) in run.iter().enumerate() {
                        draw(ui, offset + i, step);
                    }
                };
                if is_trim(&run[0]) && run.len() != h.steps.len() {
                    super::cad::group(
                        ui,
                        ("trim", offset),
                        super::Icon::Trim,
                        &format!("{} ({})", tr("Beschneiden", "Trim"), run.len()),
                        true,
                        render,
                    );
                } else {
                    render(ui);
                }
                offset += run.len();
            }
            if let Some(reason) = reason {
                ui.colored_label(STATUS_YELLOW, reason);
            }
        },
    );
}

pub(super) fn dialog(
    eg: &egui::Context,
    ctx: &mut PanelCtx<'_>,
    state: &mut Option<Editor>,
    busy: bool,
    de: bool,
) {
    let Some(e) = state.as_mut() else { return };
    let s = ctx.snap;
    if s.project_epoch != e.epoch {
        *state = None;
        return;
    }
    let tr = |a, b| if de { a } else { b };
    let reason = blocked(s, &e.history, busy, de);
    let id = egui::Id::unique((
        "floor-cut",
        e.epoch,
        e.history.target.0,
        e.history.revision,
        e.index,
    ));
    let mut apply = false;
    let mut cancel = false;
    let modal = egui::Modal::new(id).show(eg, |ui| {
        ui.set_width((eg.content_rect().width() - 60.).clamp(240., 390.));
        ui.heading(format!(
            "{} · {}",
            if e.step.registration.is_some() {
                tr("Registrierung korrigieren", "Adjust registration")
            } else if let Some(action) = e.step.orientation {
                orientation_label(action, de)
            } else if let Some((kind, _)) = e.step.filter {
                filter_label(kind, de,e.step.original_ids.is_some())
            } else if e.step.original_ids.is_some() {
                tr("Ausschlussmaske bearbeiten", "Edit exclusion mask")
            } else {
                tr("Bodenschnitt bearbeiten", "Edit floor cut")
            },
            e.index + 1
        ));
        if let Some(n) = s.scene.iter().find(|n| n.id == e.history.target) {
            ui.add(egui::Label::new(format!("{} · v{}", n.name, e.history.revision)).truncate());
        }
        let step = &mut e.step;
        if let Some((kind, _)) = step.filter {
            if let Some(ids)=&step.original_ids {
                ui.label(format!("{}: {}",tr("Ursprüngliche Auswahl","Original selection"),ids.len()));
                ui.small(tr("Nur noch vorhandene Punkte dieser Auswahl werden gefiltert. Die aktuelle Auswahl ändert den Bereich nicht.","Only remaining points from this selection are filtered. The current selection does not change the area."));
            }
            ui.label(match kind {
                Filter::Quality => tr(
                    "Punkte unter der Mindestqualität ausschließen.",
                    "Exclude points below the minimum quality.",
                ),
                Filter::Outliers => tr(
                    "Kleinere Werte filtern strenger. Gut gestützte Punkte bleiben erhalten.",
                    "Lower values filter more strictly. Well-supported points are retained.",
                ),
                Filter::Islands => tr(
                    "Mindestgröße relativ zur größten zusammenhängenden Gruppe.",
                    "Minimum size relative to the largest connected group.",
                ),
            });
        } else if let Some(ids) = &step.original_ids {
            ui.label(format!(
                "{}: {}",
                tr("Markierte Originalpunkte", "Marked original points"),
                ids.len()
            ));
            ui.small(tr(
                "Aktiv schließt diese Punkte aus. Andere Schnitte bleiben wirksam.",
                "Enabled excludes these points. Other cuts still apply.",
            ));
        } else if let Some(fit) = &step.registration {
            use scan_api::AlignMethod::*;
            let method = match fit.method {
                AutoFeature => "Auto ICP",
                GlobalBundleRefine => "Global",
                MarkerBased => tr("Marker", "Markers"),
                ManualThreePoint => tr("Punktpaare", "Point pairs"),
            };
            ui.label(format!("{method} → #{}", fit.reference.0));
            if e.history.steps[e.index].registration.as_ref().is_some_and(|f| f.needs_review) {
                ui.colored_label(STATUS_YELLOW,tr("Eingabe geändert oder entfernt. Lage vor dem Vereinen prüfen.","Input changed or removed. Check placement before merging."));
            }
            ui.small(tr(
                "Korrektur relativ zur gespeicherten Lage. Die Referenz wird nicht neu eingepasst. Ausschalten entfernt auch die Korrektur.",
                "Adjust the saved pose without refitting to the reference. Disabling also removes the adjustment.",
            ));
        } else if step.orientation.is_none() {
            let [x, y, z] = step.plane_normal;
            ui.label(format!(
                "{}: n = ({x}, {y}, {z}) · d = {} mm",
                tr("Ebene", "Plane"),
                step.plane_d
            ));
        }
        ui.separator();
        ui.add_enabled_ui(reason.is_none(), |ui| {
            if let Some(action) = &mut step.orientation {
                orientation_fields(ui, action, de);
            } else if let Some((kind, value)) = &mut step.filter {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Grenzwert", "Threshold"));
                    if *kind == Filter::Outliers {
                        fields::number(ui, value, kind.range(), 0.05, " σ");
                    } else {
                        let range = kind.range();
                        let mut percent = *value * 100.;
                        if fields::number(
                            ui,
                            &mut percent,
                            *range.start() * 100.0..=*range.end() * 100.0,
                            0.1,
                            " %",
                        ) {
                            *value = (percent / 100.).clamp(*range.start(), *range.end());
                        }
                    }
                });
            } else if step.original_ids.is_none() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Abstand zur Ebene", "Distance to plane"));
                    fields::number(ui, &mut step.distance_mm, 0.1..=f32::MAX, 0.1, " mm");
                });
                fields::toggle(
                    ui,
                    &mut step.remove_below,
                    tr(
                        "Punkte unter der Ebene entfernen",
                        "Remove points below the plane",
                    ),
                );
            }
            if e.history.steps[e.index].registration.as_ref().is_some_and(|f| f.needs_review)
                && let Some(fit) = &mut step.registration {
                let mut reviewed = !fit.needs_review;
                fields::toggle(ui,&mut reviewed,tr("Lage geprüft","Placement reviewed"));
                if reviewed == fit.needs_review {
                    std::sync::Arc::make_mut(fit).needs_review = !reviewed;
                }
            }
            fields::toggle(ui, &mut step.enabled, tr("Aktiv", "Enabled"));
        });
        if let Some(reason) = reason {
            ui.colored_label(STATUS_YELLOW, reason);
        } else if e.history.steps.iter().any(|s| s.orientation.is_some()) {
            ui.small(tr(
                "Anwenden führt die Schritte der Reihe nach am Original aus und berechnet den Drehpunkt jeweils neu. Spätere Ebenen behalten ihre gespeicherten Eingabekoordinaten.",
                "Apply replays the steps in order from the original cloud and recalculates each rotation pivot. Later planes keep their saved input coordinates.",
            ));
        } else {
            ui.small(tr(
                "Anwenden berechnet Schnitte und Filter der gesamten Wolke neu.",
                "Apply recalculates cuts and filters on the entire cloud.",
            ));
        }
        ui.horizontal_wrapped(|ui| {
            apply = primary_button(
                ui,
                tr("Anwenden", "Apply"),
                reason.is_none() && step.distance_mm.is_finite() && step.distance_mm >= 0.1,
            )
            .clicked();
            cancel = ui.button(tr("Abbrechen", "Cancel")).clicked();
        });
    });
    if cancel || modal.should_close() {
        *state = None;
    } else if apply && let Some(e) = state.take() {
        ctx.commands.push(UiCommand::Edit(EditCmd::ReviseCut {
            epoch: e.epoch,
            history: e.history,
            index: e.index,
            step: e.step,
        }));
    }
}
