//! Studio → Scene → merged cloud → Zusammenführung / Merge.
//! A rebuild uses the ordered input revisions reviewed at opening, not the current selection.
//! A stale result can be rebuilt, but stale upstream merges must be refreshed first.
//! An edited result is preserved: only an explicit variant can use its recipe.
//! Registration warnings are advisory; rebuilding never acknowledges or refits a pose.
use super::{
    AppStateSnapshot, PanelCtx, STATUS_YELLOW, SceneNodeId, SceneNodeKind, UiCommand,
    history_blocked, rebuild::name,
};
use crate::ui_kit::fields;
use scan_api::{EditCmd, MergeRecipe, resolution::MAX_VOXEL_MM};

pub(super) struct Editor {
    epoch: u64,
    recipe: MergeRecipe,
    sources: Vec<(SceneNodeId, u64)>,
    voxel_mm: f32,
}

fn inputs(
    s: &AppStateSnapshot,
    r: &MergeRecipe,
    busy: bool,
    de: bool,
) -> Result<Vec<(SceneNodeId, u64)>, &'static str> {
    let tr = |a, b| if de { a } else { b };
    if let Some(reason) = history_blocked(s, busy, de) {
        return Err(reason);
    }
    let usable = |id| {
        s.scene.iter().any(|n| {
            n.id == id && n.kind == SceneNodeKind::PointCloud && !n.locked && n.vertex_count > 0
        })
    };
    if !usable(r.target)
        || !s.merges.contains(r)
        || !s
            .cloud_sources
            .iter()
            .any(|c| c.node == r.target && c.revision == r.revision)
    {
        return Err(tr(
            "Ziel gesperrt, entfernt oder geändert.",
            "Target locked, removed or changed.",
        ));
    }
    if r.sources.len() < 2 {
        return Err(tr(
            "Mindestens zwei Quellen erforderlich.",
            "At least two inputs required.",
        ));
    }
    let mut sources = Vec::with_capacity(r.sources.len());
    for (i, &id) in r.sources.iter().enumerate() {
        if id == r.target
            || r.sources[..i].contains(&id)
            || !usable(id)
            || s.merges.iter().any(|m| m.target == id && m.stale)
        {
            return Err(tr(
                "Quelle fehlt, ist gesperrt, ungültig oder veraltet.",
                "Input missing, locked, invalid or outdated.",
            ));
        }
        let source = s
            .cloud_sources
            .iter()
            .find(|c| c.node == id)
            .ok_or(tr("Quellstand fehlt.", "Input revision missing."))?;
        sources.push((id, source.revision));
    }
    Ok(sources)
}

pub(super) fn branch(
    ui: &mut egui::Ui,
    s: &AppStateSnapshot,
    r: &MergeRecipe,
    state: &mut Option<Editor>,
    busy: bool,
    de: bool,
) {
    let tr = |a, b| if de { a } else { b };
    let sources = inputs(s, r, busy, de);
    ui.push_id(
        (
            "merge",
            s.project_epoch,
            r.target,
            r.revision,
            sources.as_ref().ok(),
        ),
        |ui| {
            let edit = super::cad::row(
                ui,
                super::Icon::MergeClouds,
                tr("Zusammenführung", "Merge"),
                if r.stale {
                    super::cad::Status::Review
                } else {
                    super::cad::Status::Current
                },
                sources.is_ok(),
                de,
            )
            .on_hover_text(tr(
                "Quellen prüfen und Raster bearbeiten",
                "Review inputs and edit the grid",
            ));
            if let Ok(ref sources) = sources {
                if super::cad::edit_action(&edit, tr("Zusammenführung bearbeiten", "Edit merge")) {
                    *state = Some(Editor {
                        epoch: s.project_epoch,
                        recipe: r.clone(),
                        sources: sources.clone(),
                        voxel_mm: r.voxel_mm,
                    });
                }
            } else if let Err(reason) = sources {
                edit.on_disabled_hover_text(reason);
            }
            if r.stale {
                ui.colored_label(
                    STATUS_YELLOW,
                    tr("Veraltet · Quellen geändert", "Outdated · inputs changed"),
                );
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
    if e.epoch != s.project_epoch {
        *state = None;
        return;
    }
    let tr = |a, b| if de { a } else { b };
    let r = &e.recipe;
    let mut action = None;
    let modal = egui::Modal::new(egui::Id::unique((
        "merge-rebuild",
        e.epoch,
        r.target,
        r.revision,
    )))
    .show(eg, |ui| {
        ui.set_width((eg.content_rect().width() - 60.).clamp(240., 500.));
        ui.heading(tr("Zusammenführung bearbeiten", "Edit merge"));
        ui.add(
            egui::Label::new(format!(
                "{}: {} · v{}",
                tr("Ziel", "Target"),
                name(s, r.target),
                r.revision
            ))
            .truncate(),
        );
        if r.stale {
            ui.colored_label(
                STATUS_YELLOW,
                tr("Veraltet · Quellen geändert", "Outdated · inputs changed"),
            );
        }
        ui.strong(tr("Quellen", "Inputs"));
        egui::ScrollArea::vertical()
            .max_height((eg.content_rect().height() - 340.).clamp(75., 240.))
            .show(ui, |ui| {
                for (i, &(id, rev)) in e.sources.iter().enumerate() {
                    ui.label(format!("{}. {} · v{}", i + 1, name(s, id), rev));
                    if s.cuts.iter().any(|h| {
                        h.target == id
                            && h.steps.iter().any(|step| {
                                step.enabled
                                    && step
                                        .registration
                                        .as_ref()
                                        .is_some_and(|fit| fit.needs_review)
                            })
                    }) {
                        ui.colored_label(
                            STATUS_YELLOW,
                            tr("Registrierung prüfen", "Review registration"),
                        );
                    }
                }
            });
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Voxelgröße", "Voxel size"));
            fields::number(ui, &mut e.voxel_mm, 0.05..=MAX_VOXEL_MM, 0.01, " mm");
        });
        let reason = match inputs(s, r, busy, de) {
            Err(reason) => Some(reason),
            Ok(sources) if sources != e.sources => Some(tr(
                "Quellen geändert. Dialog erneut öffnen.",
                "Inputs changed. Reopen this dialog.",
            )),
            _ if !(0.05..=MAX_VOXEL_MM).contains(&e.voxel_mm) => {
                Some(tr("Ungültige Voxelgröße.", "Invalid voxel size."))
            }
            _ => None,
        };
        if let Some(reason) = reason {
            ui.colored_label(STATUS_YELLOW, reason);
        }
        if r.edited {
            ui.colored_label(
                STATUS_YELLOW,
                tr(
                    "Ziel nachträglich bearbeitet. Nur eine Variante ist möglich.",
                    "Target edited since merging. Only a variant can be created.",
                ),
            );
        }
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    reason.is_none() && !r.edited,
                    egui::Button::new(tr("Wolke aktualisieren", "Update cloud")),
                )
                .clicked()
            {
                action = Some(false);
            }
            if ui
                .add_enabled(
                    reason.is_none(),
                    egui::Button::new(tr("Als Variante", "Save variant")),
                )
                .clicked()
            {
                action = Some(true);
            }
            if ui.button(tr("Abbrechen", "Cancel")).clicked() {
                ui.close();
            }
        });
    });
    if modal.should_close() {
        *state = None;
    } else if let Some(variant) = action {
        ctx.commands.push(UiCommand::Edit(EditCmd::RebuildMerge {
            project_epoch: e.epoch,
            recipe: r.clone(),
            sources: e.sources.clone(),
            voxel_mm: e.voxel_mm,
            variant,
        }));
        *state = None;
    }
}
