//! Editing is bound to the displayed revision, never the active selection.
use super::{AppStateSnapshot, PanelCtx, STATUS_YELLOW, SceneNodeId, UiCommand};
use crate::ui_kit::fields;
use egui::Ui;
use scan_api::{
    FusionRequest, MeshCmd, MeshOutputTopology, ParametricMesh, RebuildAction, ReconstructionMethod,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Page {
    Mesh,
    Fusion,
    Filters,
}

pub(super) struct Editor {
    epoch: u64,
    expected: ParametricMesh,
    draft: ParametricMesh,
    page: Page,
    requested: Option<ParametricMesh>,
}
impl Editor {
    pub(super) fn mesh(s: &AppStateSnapshot, r: &ParametricMesh) -> Self {
        let mut draft = r.clone();
        if r.pending_merge.is_some() {
            draft.paint = Default::default();
        }
        Self {
            epoch: s.project_epoch,
            expected: r.clone(),
            draft,
            page: Page::Mesh,
            requested: None,
        }
    }
}

pub(super) fn name(s: &AppStateSnapshot, id: SceneNodeId) -> String {
    s.scene
        .iter()
        .find(|n| n.id == id)
        .map_or_else(|| format!("#{}", id.0), |n| n.name.clone())
}

pub(crate) fn blocked(s: &AppStateSnapshot, r: &ParametricMesh, de: bool) -> Option<&'static str> {
    let tr = |a, b| if de { a } else { b };
    if crate::app::capture_active(s) || s.active_job.is_some() {
        Some(tr(
            "Aufnahme oder Berechnung läuft.",
            "Capture or job in progress.",
        ))
    } else if s.fusion_preview.is_some()
        || s.smoothing_preview.is_some()
        || s.precision_preview.is_some()
    {
        Some(tr(
            "Andere Vorschau zuerst beenden.",
            "Finish the other preview first.",
        ))
    } else if !s
        .scene
        .iter()
        .any(|n| n.id == r.source && n.kind == scan_api::SceneNodeKind::PointCloud && !n.locked)
    {
        Some(tr(
            "Quellwolke gesperrt oder entfernt.",
            "Source cloud locked or removed.",
        ))
    } else if !r.enabled || !s.parametric.contains(r) {
        Some(tr(
            "Quelle oder Stand nicht mehr gültig.",
            "Source or revision no longer valid.",
        ))
    } else if s.merges.iter().any(|m| m.target == r.source && m.stale) {
        Some(tr(
            "Zuerst Zusammenführung aktualisieren.",
            "Update the merge first.",
        ))
    } else if s
        .scene
        .iter()
        .find(|n| n.id == r.target)
        .is_none_or(|n| n.locked)
    {
        Some(tr(
            "Netz gesperrt oder entfernt.",
            "Mesh locked or removed.",
        ))
    } else {
        None
    }
}

pub(super) fn menu(
    ui: &mut Ui,
    s: &AppStateSnapshot,
    r: &ParametricMesh,
    editor: &mut Option<Editor>,
    de: bool,
) {
    let tr = |a, b| if de { a } else { b };
    let reason = blocked(s, r, de).or_else(|| {
        crate::paint::open(ui.ctx())
            .then_some(tr("Zuerst Region malen beenden.", "Finish painting first."))
    });
    for (page, label) in [
        (Page::Mesh, tr("Netz bearbeiten", "Edit mesh")),
        (Page::Fusion, tr("Fusion bearbeiten", "Edit fusion")),
        (Page::Filters, tr("Filter bearbeiten", "Edit filters")),
    ] {
        if page == Page::Fusion && r.fusion.is_none() {
            continue;
        }
        if ui
            .add_enabled(reason.is_none(), egui::Button::new(label))
            .on_disabled_hover_text(reason.unwrap_or_default())
            .clicked()
        {
            *editor = Some(Editor {
                page,
                ..Editor::mesh(s, r)
            });
            ui.close();
        }
    }
}

pub(super) fn branch(
    ui: &mut Ui,
    s: &AppStateSnapshot,
    r: &ParametricMesh,
    editor: &mut Option<Editor>,
    de: bool,
) {
    use super::{
        Icon,
        cad::{Status, row},
    };
    let tr = |a, b| if de { a } else { b };
    let reason = blocked(s, r, de).or_else(|| {
        crate::paint::open(ui.ctx())
            .then_some(tr("Zuerst Region malen beenden.", "Finish painting first."))
    });
    if r.pending_merge.is_some() {
        ui.colored_label(
            STATUS_YELLOW,
            tr(
                "Zusammenführung geändert · Vorschau nötig",
                "Merge changed · preview required",
            ),
        );
    }
    if let Some(f) = r.fusion {
        super::cad::group(
            ui,
            "integration",
            Icon::SmoothFusion,
            &format!("Fusion · {} mm", f.voxel),
            true,
            |ui| {
                ui.small(format!(
                    "{}: {} · v{}",
                    tr("Eingabe", "Input"),
                    name(s, f.source),
                    f.revision
                ));
                ui.small(format!("{}: {}", tr("Wolke", "Cloud"), name(s, r.source)));
            },
        )
        .context_menu(|ui| menu(ui, s, r, editor, de));
    } else {
        ui.small(format!(
            "{}: {}",
            tr("Punktwolke", "Point cloud"),
            name(s, r.source)
        ));
    }
    let status = if !r.enabled {
        Status::Invalid
    } else if r.pending_merge.is_some() || s.merges.iter().any(|m| m.target == r.source && m.stale)
    {
        Status::Review
    } else {
        Status::Current
    };
    let mesh = row(
        ui,
        Icon::Mesh,
        &format!("{} · v{}", tr("Vernetzung", "Meshing"), r.version),
        status,
        reason.is_none(),
        de,
    );
    mesh.context_menu(|ui| menu(ui, s, r, editor, de));
    if mesh.clicked() {
        *editor = Some(Editor::mesh(s, r));
    }
    super::cad::group(
        ui,
        "goals",
        Icon::Filter,
        tr("Netzfilter", "Mesh filters"),
        false,
        |ui| {
            if r.direct {
                ui.small(tr(
                    "Aus · direktes Fusionsmodell",
                    "Off · direct fusion model",
                ));
                return;
            }
            let mut goals = r.goals;
            for (label, v) in goals_list(&mut goals, de) {
                ui.small(format!("{label} · {:.0} %", *v * 100.));
            }
        },
    )
    .context_menu(|ui| menu(ui, s, r, editor, de));
    if let Some(reason) = reason {
        ui.colored_label(STATUS_YELLOW, reason);
    }
}

pub(super) fn dialog(
    eg: &egui::Context,
    ctx: &mut PanelCtx<'_>,
    state: &mut Option<Editor>,
    de: bool,
) {
    let Some(e) = state.as_mut() else { return };
    let s = ctx.snap;
    if s.project_epoch != e.epoch {
        *state = None;
        return;
    }
    let tr = |a, b| if de { a } else { b };
    let mut action = None;
    let reason = blocked(s, &e.expected, de);
    let id = egui::Id::unique((
        "mesh-rebuild",
        e.epoch,
        e.expected.target.0,
        e.expected.version,
    ));
    let modal = egui::Modal::new(id).show(eg, |ui| {
        ui.set_width((eg.content_rect().width() - 60.).clamp(240., 500.));
        ui.heading(tr("Netz neu berechnen", "Rebuild mesh"));
        ui.add(
            egui::Label::new(format!(
                "{} · v{}  ←  {}",
                name(s, e.expected.target),
                e.expected.version,
                name(s, e.expected.source)
            ))
            .truncate(),
        );
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut e.page, Page::Mesh, tr("Netz", "Mesh"));
            if e.draft.fusion.is_some() {
                ui.selectable_value(&mut e.page, Page::Fusion, "Fusion");
            }
            ui.selectable_value(&mut e.page, Page::Filters, tr("Netzfilter", "Mesh filters"));
        });
        ui.separator();
        if e.expected.direct {
            ui.small(tr(
                "Direktmodell ohne Netzfilter. Erst Änderungen an Netz oder Filtern aktivieren die Studio-Nachbearbeitung.",
                "Direct model without mesh filters. Changing mesh or filter settings enables Studio processing.",
            ));
        }
        egui::ScrollArea::vertical()
            .id_salt(e.page)
            .max_height((eg.content_rect().height() - 270.).clamp(95., 390.))
            .auto_shrink([false, false])
            .show(ui, |ui| match e.page {
                Page::Mesh => mesh(ui, &mut e.draft, de),
                Page::Fusion => {
                    if let Some(f) = &mut e.draft.fusion {
                        fusion(ui, s, f, de)
                    }
                }
                Page::Filters => {
                    for (label, v) in goals_list(&mut e.draft.goals, de) {
                        fields::slider(ui, label, v, 0.0..=1., |v| format!("{:.0} %", v * 100.));
                    }
                }
            });
        ui.separator();
        let reason = reason.or_else(|| crate::paint::detail_error(&e.draft, de)).or_else(|| {
            let f = e.draft.fusion?;
            let v2 = f.v2?;
            (!multi_frame(s, &f) || !v2.valid_for(f.voxel)).then_some(tr(
                "Fusion V2: Messschritte und Radius prüfen.",
                "Fusion V2: check frame count and radius.",
            ))
        });
        let preview = s.rebuild_preview.as_ref().filter(|p| e.requested.as_ref() == Some(&p.draft) && p.draft == e.draft);
        let pending = e.expected.pending_merge.is_some();
        let variant_only = pending && e.expected.paint != Default::default();
        if variant_only {
            ui.colored_label(STATUS_YELLOW, tr("Regionen und lokale Glättung bleiben am Original. Die Variante startet ohne sie.", "Regions and local smoothing stay on the original. The variant starts without them."));
        }
        if pending && preview.is_none() {
            ui.colored_label(STATUS_YELLOW, tr("Zusammenführung geändert. Bitte Vorschau prüfen.","Merge changed. Review the preview first."));
        }
        if let Some(reason) = reason {
            ui.colored_label(STATUS_YELLOW, reason);
        } else {
            ui.small(if e.draft.fusion != e.expected.fusion {
                tr(
                    "Neu: Fusion und Netz · nur dieser Zweig",
                    "Rebuild fusion and mesh · this branch only",
                )
            } else {
                tr(
                    "Nur Netz neu berechnen · Punktwolke bleibt erhalten",
                    "Rebuild mesh only · source cloud unchanged",
                )
            });
            if let Some(p) = preview {
                ui.strong(format!(
                    "{} {} · {} {}",
                    p.vertices,
                    tr("Punkte", "vertices"),
                    p.triangles,
                    tr("Dreiecke", "triangles")
                ));
                ui.label(format!(
                    "{}: {} → {} · {}: {} → {}",
                    tr("Offene Kanten", "Open edges"),
                    p.old_open_edges,
                    p.open_edges,
                    tr("Überbelegt", "Overfull"),
                    p.old_overfull_edges,
                    p.overfull_edges
                ));
            }
        }
        ui.horizontal_wrapped(|ui| {
            for (a, label) in [
                (RebuildAction::Preview, tr("Vorschau", "Preview")),
                (RebuildAction::Variant, tr("Als Variante", "Save variant")),
                (RebuildAction::Apply, tr("Netz ersetzen", "Replace mesh")),
                (RebuildAction::Discard, tr("Abbrechen", "Cancel")),
            ] {
                if ui
                    .add_enabled(
                        a == RebuildAction::Discard || (reason.is_none()
                            && (!variant_only || a != RebuildAction::Apply)
                            && (!pending || preview.is_some() || a == RebuildAction::Preview)),
                        egui::Button::new(label),
                    )
                    .clicked()
                {
                    action = Some(a);
                }
            }
        });
    });
    if modal.should_close() {
        action = Some(RebuildAction::Discard);
    }
    let Some(action) = action else { return };
    let draft = match action {
        RebuildAction::Discard => {
            let Some(request) = e.requested.take() else {
                *state = None;
                return;
            };
            request
        }
        RebuildAction::Preview => {
            e.requested = Some(e.draft.clone());
            e.draft.clone()
        }
        _ => e.draft.clone(),
    };
    ctx.commands.push(UiCommand::Mesh(MeshCmd::Rebuild {
        project_epoch: e.epoch,
        expected: Box::new(e.expected.clone()),
        draft: Box::new(draft),
        action,
    }));
    if action != RebuildAction::Preview {
        *state = None;
    }
}

// PartMesh uses the explicit perimeter on the Mesh tab instead of contour_closing.
fn goals_list(g: &mut scan_api::MeshGoals, de: bool) -> [(&'static str, &mut f32); 7] {
    let tr = |a, b| if de { a } else { b };
    [
        (tr("Kantenschärfe", "Edge sharpness"), &mut g.edge_sharpness),
        (
            tr("Flächenglättung", "Surface smoothing"),
            &mut g.surface_smoothness,
        ),
        (
            tr("Grate unterdrücken", "Burr suppression"),
            &mut g.burr_suppression,
        ),
        (
            tr("Detailerhalt", "Detail preservation"),
            &mut g.detail_preservation,
        ),
        (
            tr("Maßtreue", "Dimensional accuracy"),
            &mut g.dimensional_accuracy,
        ),
        (tr("Rundungen", "Roundness"), &mut g.roundness),
        (tr("Vereinfachung", "Simplification"), &mut g.simplification),
    ]
}

fn mesh(ui: &mut Ui, d: &mut ParametricMesh, de: bool) {
    let tr = |a, b| if de { a } else { b };
    ui.strong(tr("Extraktion", "Extraction"));
    if d.fusion.is_some() {
        ui.label(tr(
            "Surface Nets · für diese Fusion erforderlich",
            "Surface Nets · required for this fusion",
        ));
    } else {
        fields::choice(
            ui,
            &mut d.method,
            &[
                (ReconstructionMethod::SurfaceNets, "Surface Nets"),
                (ReconstructionMethod::DualContouring, "Dual Contouring"),
            ],
        );
    }
    ui.separator();
    if fields::toggle(
        ui,
        &mut d.solid,
        tr("Wasserdichter Körper", "Watertight solid"),
    ) && d.solid
    {
        d.main_only = false;
        d.topology = MeshOutputTopology::Triangles;
    }
    ui.add_enabled_ui(!d.solid, |ui| {
        fields::toggle(
            ui,
            &mut d.main_only,
            tr("Nur Hauptfläche", "Main surface only"),
        );
        ui.horizontal_wrapped(|ui| {
            fields::choice(
                ui,
                &mut d.topology,
                &[
                    (MeshOutputTopology::Triangles, tr("Dreiecke", "Triangles")),
                    (MeshOutputTopology::Quads, tr("Vierecke", "Quads")),
                ],
            );
        });
    });
    let mut fill = d.max_perimeter_mm > 0.;
    if fields::toggle(
        ui,
        &mut fill,
        tr("Kleine Löcher schließen", "Close small holes"),
    ) {
        d.max_perimeter_mm = if fill { 6. } else { 0. };
    }
    if fill {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Max. Lochumfang", "Max. hole perimeter"));
            fields::number(ui, &mut d.max_perimeter_mm, 0.5..=50., 0.1, " mm");
        });
    }
}

// A timeline cursor is an index, not the number of frames in this branch.
// Older snapshots can expose only the recipe, without a step list.
fn multi_frame(s: &AppStateSnapshot, f: &FusionRequest) -> bool {
    f.cursor >= 2 && s.timelines.iter().find(|t| t.node == f.source).is_none_or(|t| {
        f.cursor <= t.frames && t.steps.get(f.cursor - 1)
            .is_some_and(|step| (1..f.cursor).contains(&step.parent))
    })
}

fn fusion(ui: &mut Ui, s: &AppStateSnapshot, f: &mut FusionRequest, de: bool) {
    let tr = |a, b| if de { a } else { b };
    ui.strong(format!(
        "{} · v{} · {}",
        name(s, f.source),
        f.revision,
        if f.cursor == 0 {
            tr("Import", "Import").to_owned()
        } else {
            format!("{} {}", tr("Messschritt", "Frame"), f.cursor)
        }
    ));
    if let Some((voxel, cells)) = crate::panels::edit::EditPanel::fusion_method(
        ui, de, multi_frame(s, f), f.voxel, &mut f.v2, &mut f.local_normals,
    ) {
        *f = FusionRequest {
            local_normals: true,
            voxel,
            band: cells * voxel,
            support: 1,
            raster: 0.,
            filter: false,
            robust: false,
            balance: false,
            optimize: false,
            ..*f
        };
    }
    let mut cells = f.band / f.voxel;
    let scan = s
        .timelines
        .iter()
        .find(|t| t.node == f.source && f.cursor > 0)
        .map(|t| t.voxel_mm);
    let grid = crate::panels::edit::EditPanel::fusion_grid(ui, de, &mut f.voxel, scan);
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Bandbreite", "Band width"));
        if fields::number(ui, &mut cells, 0.5..=8., 0.1, " voxel") || grid {
            f.band = cells * f.voxel;
        }
        ui.small(format!("{:.3} mm", f.band));
    });
    if f.voxel < 0.1 {
        ui.small(tr(
            "Experimentell – hoher Speicherbedarf",
            "Experimental – high memory use",
        ));
    }
    if f.cursor > 0 {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Min. Beobachtungen", "Min. observations"));
            fields::number(ui, &mut f.support, 1..=16, 1., "");
        });
        fields::toggle(
            ui,
            &mut f.robust,
            tr("Robuste Gewichtung", "Robust weighting"),
        );
        fields::toggle(
            ui,
            &mut f.balance,
            tr("Messdichte begrenzen", "Balance density"),
        );
        fields::toggle(
            ui,
            &mut f.optimize,
            tr("Positionen optimieren", "Optimize poses"),
        );
        ui.small(tr(
            "Optimierung erfordert 2–64 Messschritte mit Laser+ Posen.",
            "Optimization requires 2–64 frames with Laser+ poses.",
        ));
    }
    fields::toggle(
        ui,
        &mut f.filter,
        tr("Kleine Inseln entfernen", "Remove small islands"),
    );
    let mut thin = f.raster > 0.;
    if fields::toggle(
        ui,
        &mut thin,
        tr("Ausgabewolke ausdünnen", "Thin output cloud"),
    ) {
        f.raster = if thin { f.voxel } else { 0. };
    }
    if thin {
        fields::number(ui, &mut f.raster, f.voxel..=50., 0.01, " mm");
    }
}
