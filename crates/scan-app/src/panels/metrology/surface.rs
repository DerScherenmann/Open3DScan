use super::*;
use crate::interaction::axis_name;
use scan_api::AxisConstraint::*;

pub(super) fn controls(ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, plane: bool, de: bool) {
    let tr = |d, e| if de { d } else { e };
    let s = ctx.snap;
    let view = &mut *ctx.interaction;
    let pick = &mut view.surface;
    pick.plane = plane;
    let ready = geometry_target(s).is_some()
        && s.scene
            .iter()
            .any(|n| Some(n.id) == s.active_node && n.visible);
    fields::step(ui, tr("Suchpunkte", "Search points"), |ui| {
        if fields::segment(
            ui,
            &mut pick.multi,
            &[
                (false, tr("Einzelklick", "Single")),
                (true, tr("Mehrere", "Multiple")),
            ],
        ) {
            pick.seeds.clear();
            view.single_pick_mode = SinglePickMode::MetrologyCyl;
        }
        ui.horizontal_wrapped(|ui|{
            ui.label(tr("Automatisch ergänzen","Add automatically")).on_hover_text(tr("Zusätzliche Startpunkte mit passendem Abstand und passender Normale. 0 = nur eigene Auswahl.","Extra seeds with matching distance and normal. 0 = manual selection only."));
            fields::number(ui,&mut pick.automatic,0..=16,1.,"");
        });
        if pick.multi {
            ui.horizontal_wrapped(|ui| {
                ui.label(format!("{} / 32", pick.seeds.len()));
                if ui
                    .add_enabled(
                        !pick.seeds.is_empty(),
                        egui::Button::new(tr("Letzten entfernen", "Undo pick")),
                    )
                    .clicked()
                {
                    pick.seeds.pop();
                }
                if ui.small_button(tr("Leeren", "Clear")).clicked() {
                    pick.seeds.clear();
                }
            });
        }
    });
    if !plane {
        let mut options = vec![
            None,
            Some(WorldAxis(0)),
            Some(WorldAxis(1)),
            Some(WorldAxis(2)),
        ];
        options.extend(
            s.datums
                .iter()
                .filter(|d| !d.needs_recompute)
                .map(|d| Some(PerpendicularToDatum(d.id))),
        );
        options.extend(
            s.cylinder_measurements
                .iter()
                .enumerate()
                .filter(|(_, r)| !r.needs_recompute && r.refine_converged)
                .map(|(report_index, _)| Some(ParallelToMeasurement { report_index })),
        );
        ui.label(tr("Zylinderachse", "Cylinder axis"));
        egui::ComboBox::from_id_salt("surface_axis")
            .width(ui.available_width())
            .selected_text(axis_name(s, pick.axis, de))
            .show_ui(ui, |ui| {
                for axis in &options {
                    ui.selectable_value(&mut pick.axis, *axis, axis_name(s, *axis, de));
                }
            });
        if !options.contains(&pick.axis) {
            view.single_pick_mode = SinglePickMode::None;
            fields::validation(
                ui,
                tr(
                    "Bezug veraltet. Neu wählen.",
                    "Stale reference. Choose again.",
                ),
            );
            return;
        }
        if s.datums.is_empty() {
            ui.small(tr(
                "Für einen senkrechten Bezug zuerst eine Ebene messen.",
                "Measure a plane first to use its normal.",
            ));
        }
    }
    if !ready {
        ui.weak(tr(
            "Sichtbare Messquelle auswählen.",
            "Select a visible source.",
        ));
        return;
    }
    let active = view.single_pick_mode == SinglePickMode::MetrologyCyl;
    if !active {
        let button = if pick.multi && !pick.seeds.is_empty() {
            crate::ui_kit::secondary_button(ui, tr("Punkte ergänzen", "Add points"), true)
        } else {
            primary_button(ui, tr("Punkte wählen", "Pick points"), true)
        };
        if button.clicked() {
            view.single_pick_mode = SinglePickMode::MetrologyCyl;
        }
    } else {
        ui.weak(if plane {
            tr(
                "Ebene im Modell anklicken.",
                "Click the plane on the model.",
            )
        } else {
            tr("Zylinderwand anklicken.", "Click the cylinder wall.")
        });
    }
    if pick.multi
        && primary_button(
            ui,
            tr("Auswahl auswerten", "Evaluate selection"),
            !pick.seeds.is_empty() && s.active_job.is_none(),
        )
        .clicked()
        && let Some(cmd) = pick.command(s, view.metrology_pick_params)
    {
        ctx.commands.push(UiCommand::Metrology(cmd));
        view.single_pick_mode = SinglePickMode::None;
    }
}
