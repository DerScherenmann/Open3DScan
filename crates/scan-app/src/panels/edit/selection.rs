//! Selection itself is non-destructive; deletion uses the inspector footer.
use super::{EditCmd, PanelCtx, SceneNodeId, SinglePickMode, Tool, UiCommand, tr};
use crate::ui_kit::{format_count, secondary_button};

pub(super) fn ui_selection_card(
    ui: &mut egui::Ui,
    ctx: &mut PanelCtx<'_>,
    target: SceneNodeId,
    de: bool,
) {
    ui.strong(format!(
        "{}: {}",
        tr(de, "Ausgewählte Punkte", "Selected points"),
        format_count(ctx.selected_points)
    ));
    ui.small(tr(
        de,
        "Mit Rechteck, Lasso, Pinsel oder Körper auswählen. Zum Abwählen Umschalt gedrückt halten.",
        "Use rectangle, lasso, brush or connected body to select. Hold Shift to deselect.",
    ));
    ui.columns(2, |cols| {
        if secondary_button(&mut cols[0], tr(de, "Umkehren", "Invert"), true).clicked() {
            ctx.commands
                .push(UiCommand::Edit(EditCmd::InvertSelection { target }));
        }
        if secondary_button(
            &mut cols[1],
            tr(de, "Aufheben", "Clear"),
            ctx.selected_points > 0,
        )
        .clicked()
        {
            ctx.commands
                .push(UiCommand::Edit(EditCmd::ClearSelection { target }));
        }
    });
    ui.separator();
    if secondary_button(ui, tr(de, "Auswahl als Teilwolke", "Extract selection as subcloud"),
        ctx.selected_points >= 3 && ctx.snap.active_cloud_revision.is_some()).clicked()
        && let Some(revision) = ctx.snap.active_cloud_revision
    {
        ctx.commands.push(UiCommand::Project(scan_api::ProjectCmd::ExtractSelection {
            node: target, epoch: ctx.snap.project_epoch, revision,
        }));
    }
    ui.small(tr(de,
        "Ab drei Punkten: erstellt eine eigenständige aktive Wolke für alle Werkzeuge, auch Netz und Prüfen. Die Quelle wird ausgeblendet.",
        "Requires three points. Creates an independent active cloud for all tools, including meshing and inspection. Hides the source."));
    if ctx.snap.active_cloud_revision.is_none() {
        ui.small(tr(de, "Wolkenrevision fehlt – Teilwolke gesperrt.", "Cloud revision unavailable – extraction blocked."));
    }
    ui.separator();
    let state = &mut ctx.interaction;
    let count = state.selected_markers.len();
    ui.strong(format!(
        "{}: {count}",
        tr(de, "Ausgewählte Marker", "Selected markers")
    ));
    let picking = state.single_pick_mode == SinglePickMode::SelectMarkers;
    let label = if picking {
        tr(de, "Markerauswahl stoppen", "Stop marker selection")
    } else {
        tr(
            de,
            "Marker im Modell auswählen",
            "Select markers in viewport",
        )
    };
    if ui.add(egui::Button::new(label).selected(picking)).clicked() {
        state.single_pick_mode = if picking {
            SinglePickMode::None
        } else {
            SinglePickMode::SelectMarkers
        };
    }
    if secondary_button(
        ui,
        tr(de, "Markerauswahl aufheben", "Clear marker selection"),
        count > 0,
    )
    .clicked()
    {
        state.selected_markers.clear();
    }
}

pub(super) fn deletion_summary(ui: &mut egui::Ui, ctx: &PanelCtx<'_>, tool: Tool, de: bool) {
    let (label, count) = if tool == Tool::DeleteMarkers {
        (
            tr(de, "Zu löschende Marker", "Markers to delete"),
            ctx.interaction.selected_markers.len(),
        )
    } else {
        (
            tr(de, "Zu löschende Punkte", "Points to delete"),
            ctx.selected_points,
        )
    };
    ui.strong(format!("{label}: {count}"));
    if count == 0 {
        ui.small(tr(
            de,
            "Zuerst im Modell auswählen.",
            "Make a selection in the viewport first.",
        ));
    }
}
