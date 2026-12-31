//! One mesh-local draft shared by the inspector and viewport, never a tool preset.
use crate::ui_kit::{self, fields};
use egui::{Context, Id, Ui};
use scan_api::detail_status as code;
use scan_api::{AppStateSnapshot, MeshCmd, PaintRegion, ParametricMesh, RebuildAction, UiCommand};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    #[default]
    Brush,
    Fill,
    Cylinder,
    Lasso,
}

#[derive(Clone, Copy, PartialEq)]
enum Profile {
    Protect,
    Smooth,
    Detail,
}

fn detail_source(draft: &ParametricMesh, de: bool) -> Result<f32, &'static str> {
    let tr = |a, b| if de { a } else { b };
    let f = draft
        .fusion
        .filter(|f| f.cursor >= 2 && draft.import_mm.is_none())
        .ok_or(tr(
            "Messdetails brauchen eine Scan-Fusion mit mindestens zwei Messschritten.",
            "Measured detail needs a scan fusion with at least two frames.",
        ))?;
    if f.optimize {
        return Err(tr(
            "Für Messdetails die Positionsoptimierung ausschalten.",
            "Turn off pose optimization for measured detail.",
        ));
    }
    if !(f.voxel > 0.02 && f.voxel <= 2.) {
        return Err(tr(
            "Messdetails brauchen ein Fusionsraster über 0,02 mm.",
            "Measured detail requires a fusion grid above 0.02 mm.",
        ));
    }
    Ok(f.voxel)
}

pub(crate) fn detail_error(draft: &ParametricMesh, de: bool) -> Option<&'static str> {
    for feature in draft.paint.regions.iter().filter_map(|r| r.detail_mm) {
        let voxel = match detail_source(draft, de) {
            Ok(v) => v,
            Err(reason) => return Some(reason),
        };
        let pitch = feature / 3.;
        if !(0.02..voxel).contains(&pitch) {
            return Some(if de {
                "Detailgröße prüfen: Das lokale Raster muss mindestens 0,02 mm und feiner als das Fusionsraster sein."
            } else {
                "Check feature sizes: the local grid must be at least 0.02 mm and finer than the fusion grid."
            });
        }
    }
    None
}

fn profile_ui(
    ui: &mut Ui,
    region: &mut PaintRegion,
    source: Result<f32, &'static str>,
    de: bool,
) -> bool {
    let tr = |a, b| if de { a } else { b };
    let mut profile = match (region.detail_mm, region.protect) {
        (Some(_), _) => Profile::Detail,
        (_, true) => Profile::Protect,
        (_, false) => Profile::Smooth,
    };
    let previous = profile;
    ui.horizontal_wrapped(|ui| {
        fields::choice(ui, &mut profile, &[
            (Profile::Protect, tr("Schrift schützen", "Protect lettering")),
            (Profile::Smooth, tr("Glätten", "Smooth")),
        ]);
        ui.add_enabled_ui(source.is_ok(), |ui| {
            ui.radio_value(&mut profile, Profile::Detail, tr("Messdetails (Test)", "Measured detail (test)"))
                .on_disabled_hover_text(source.err().unwrap_or_default())
                .on_hover_text(tr("Messungen lokal neu fusionieren. Erste Detailregion setzt die Zusatzglättung auf 0.", "Replay measurements locally. The first detail region sets extra smoothing to 0."));
        });
    });
    if profile != previous {
        region.protect = profile != Profile::Smooth;
        region.detail_mm = match profile {
            Profile::Detail => source.ok().map(|pitch| (1.5 * pitch).max(0.06)),
            _ => None,
        };
    }
    if let Some(feature) = &mut region.detail_mm {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr(
                "Kleinstes gewünschtes Detail",
                "Smallest desired feature",
            ));
            fields::number(ui, feature, 0.06..=6., 0.001, " mm");
        });
        ui.small(format!(
            "{}: {:.4} mm",
            tr(
                "Lokales TSDF-Raster (Detail / 3)",
                "Local TSDF grid (feature / 3)"
            ),
            *feature / 3.
        ));
        ui.small(tr(
            "Anwenden verschiebt nur bestehende Netzpunkte. Rasterweite ist keine Genauigkeitsgarantie.",
            "Apply only moves existing vertices. Grid spacing does not guarantee accuracy.",
        ));
    }
    previous != profile && profile == Profile::Detail
}

#[derive(Clone)]
struct Support {
    status: std::sync::Weak<[u8]>,
    supported: usize,
    rescan: usize,
    reasons: [usize; code::COUNT],
}

fn detail_comparison(ui: &mut Ui, scores: &[(f32, usize, usize)], de: bool) -> Option<f32> {
    let tr = |a, b| if de { a } else { b };
    // Same mask for every trial. Prefer the finer pitch when support ties.
    let &(best, n, total) = scores
        .iter()
        .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.total_cmp(&a.0)))?;
    ui.small(tr(
        "Aktive Region · gestützte Netzpunkte, keine Maßgenauigkeit",
        "Active region · supported vertices, not accuracy",
    ));
    for &(mm, hits, count) in scores {
        let ratio = hits as f32 / count.max(1) as f32;
        ui.add(egui::ProgressBar::new(ratio).text(format!(
            "{mm:.3} mm · {hits}/{count} ({:.1} %)",
            ratio * 100.
        )));
    }
    if n == 0 || scores.len() < 2 {
        ui.small(tr(
            "Kein belastbarer Vergleich. Auswahl und Messungen prüfen.",
            "No usable comparison. Check selection and measurements.",
        ));
        return None;
    }
    if n < total - n {
        ui.small(tr(
            "Auch im besten Versuch bleibt die Mehrheit unverändert. Nachscan prüfen.",
            "Even the best trial leaves most vertices unchanged. Consider rescanning.",
        ));
    }
    if ui
        .button(format!("{best:.3} mm {}", tr("wählen", "select")))
        .on_hover_text(tr(
            "Meiste gestützte Punkte; bei Gleichstand feiner. Danach Vorschau neu berechnen.",
            "Most supported vertices; finer on ties. Preview again before applying.",
        ))
        .clicked()
    {
        Some(best)
    } else {
        None
    }
}

fn support_counts<'a>(cache: &'a mut Option<Support>, flags: &Arc<[u8]>) -> &'a Support {
    let status = Arc::downgrade(flags);
    if cache.as_ref().is_none_or(|old| !old.status.ptr_eq(&status)) {
        let mut counts = Support {
            status,
            supported: 0,
            rescan: 0,
            reasons: [0; code::COUNT],
        };
        for &flag in flags.iter() {
            match flag {
                code::SUPPORTED => counts.supported += 1,
                code::OUTSIDE => (),
                _ => {
                    counts.rescan += 1;
                    if let Some(n) = counts.reasons.get_mut(flag as usize) {
                        *n += 1;
                    }
                }
            }
        }
        *cache = Some(counts);
    }
    cache.as_ref().unwrap()
}

fn diagnostics(ui: &mut Ui, counts: &Support, de: bool) {
    if counts.rescan == 0 {
        return;
    }
    let tr = |a, b| if de { a } else { b };
    ui.separator();
    ui.strong(tr(
        "Warum unverändert? · Alle Messregionen",
        "Why unchanged? · All detail regions",
    ));
    for (flag, label) in [
        (code::NO_HIT, tr("Kein lokaler Treffer", "No local hit")),
        (code::FRAMES, tr("Zu wenige Messframes", "Too few frames")),
        (
            code::UNRELIABLE,
            tr("TSDF-Abweichung zu hoch", "TSDF residual too high"),
        ),
        (
            code::NORMAL,
            tr("Normalen widersprechen sich", "Conflicting normals"),
        ),
        (
            code::MULTIPLE,
            tr("Mehrere Oberflächen", "Multiple surfaces"),
        ),
        (
            code::UNSTABLE,
            tr("Kein stabiler Nulldurchgang", "Unstable zero crossing"),
        ),
        (code::FOLD, tr("Flächenschutz", "Face protection")),
        (
            code::INVALID,
            tr(
                "Ungültiger Netzpunkt oder Normale",
                "Invalid vertex or normal",
            ),
        ),
    ] {
        let n = counts.reasons[flag as usize];
        if n > 0 {
            ui.small(format!("{label}: {n}"));
        }
    }
    ui.small(tr("Erster Ablehnungsgrund pro Punkt. Kein Treffer im Suchbereich bedeutet nicht zwingend fehlende Messdaten.","First rejection per vertex. No hit in range does not necessarily mean missing measurements."));
}

fn show_support(ui: &mut Ui, cache: &mut Option<Support>, flags: &Arc<[u8]>, de: bool) {
    let counts = support_counts(cache, flags);
    let tr = |a, b| if de { a } else { b };
    ui.horizontal_wrapped(|ui| {
        ui.small(format!(
            "{}: {} ({:.1} %)",
            tr("Gestützt", "Supported"),
            counts.supported,
            100.0 * counts.supported as f64 / (counts.supported + counts.rescan).max(1) as f64
        ));
        ui.label(
            egui::RichText::new(format!(
                "{}: {}",
                tr("Unverändert", "Unchanged"),
                counts.rescan
            ))
            .small()
            .color(crate::theme::STATUS_RED),
        )
        .on_hover_text(tr(
            "Rot: Messdaten fehlen, sind mehrdeutig oder die Fläche würde kippen. Größere Strukturgröße testen oder nachscannen.",
            "Red: missing or ambiguous measurements, or unsafe face deformation. Try a larger feature size or rescan.",
        ));
    });
}

#[derive(Clone)]
pub struct PaintEditor {
    pub mode: Mode,
    pub angle: f32,
    pub tolerance_mm: f32,
    pub selection_failed: bool,
    pub old: ParametricMesh,
    pub draft: ParametricMesh,
    pub epoch: u64,
    pub active: usize,
    pub diameter_mm: f32,
    pub heatmap: bool,
    requested: Option<Arc<ParametricMesh>>,
    scale: Option<(std::sync::Weak<[f32]>, f32)>,
    support: Option<Support>,
}

fn key() -> Id {
    Id::unique("studio.paint")
}
pub fn get(ctx: &Context) -> Option<PaintEditor> {
    ctx.data(|d| d.get_temp::<Option<PaintEditor>>(key()).flatten())
}
pub fn put(ctx: &Context, editor: PaintEditor) {
    ctx.data_mut(|d| {
        d.insert_temp(key(), Some(editor));
    });
}
fn take(ctx: &Context) -> Option<PaintEditor> {
    ctx.data_mut(|d| d.remove_temp::<Option<PaintEditor>>(key()).flatten())
}

pub fn target(s: &AppStateSnapshot, de: bool) -> Result<&ParametricMesh, &'static str> {
    let tr = |a, b| if de { a } else { b };
    let r = s
        .parametric
        .iter()
        .find(|r| Some(r.target) == s.active_node)
        .ok_or(tr(
            "Parametrisches Netz auswählen.",
            "Select a parametric mesh.",
        ))?;
    if s.timeline_preview.is_some() {
        return Err(tr(
            "Zeitleistenvorschau beenden.",
            "Close the timeline preview.",
        ));
    }
    if let Some(reason) = crate::panels::scene_tree::rebuild_blocked(s, r, de) {
        return Err(reason);
    }
    if r.pending_merge.is_some() {
        return Err(tr(
            "Zuerst Netz nach Zusammenführung aktualisieren.",
            "Update the mesh after merging first.",
        ));
    }
    let n = s
        .scene
        .iter()
        .find(|n| {
            n.id == r.target
                && n.kind == scan_api::SceneNodeKind::Mesh
                && n.visible
                && n.triangle_count > 0
        })
        .ok_or(tr("Netz zuerst einblenden.", "Show the mesh first."))?;
    if n.transform != scan_compute::camera::identity_mat4() {
        return Err(tr(
            "Transformiertes Netz nicht unterstützt.",
            "Transformed meshes are not supported.",
        ));
    }
    if s.cloud_sources
        .iter()
        .any(|c| c.node == r.source && c.has_selection)
    {
        return Err(tr(
            "Punktauswahl der Quelle aufheben.",
            "Clear the source point selection.",
        ));
    }
    Ok(r)
}

pub fn begin(ctx: &Context, s: &AppStateSnapshot) {
    let Ok(r) = target(s, false) else { return };
    let mut editor = PaintEditor {
        mode: Mode::Brush,
        angle: 35.,
        tolerance_mm: 0.15,
        selection_failed: false,
        old: r.clone(),
        draft: r.clone(),
        epoch: s.project_epoch,
        active: 0,
        diameter_mm: 5.,
        heatmap: true,
        requested: None,
        scale: None,
        support: None,
    };
    if r.paint.regions.is_empty() {
        if r.paint.iterations == 0 {
            editor.draft.paint.iterations = 2;
        }
        editor.add_region();
    }
    put(ctx, editor);
}

pub fn stale(ctx: &Context, s: &AppStateSnapshot) -> bool {
    ctx.data_mut(|d| {
        d.get_temp_mut_or_default::<Option<PaintEditor>>(key())
            .as_ref()
            .is_none_or(|e| {
                e.epoch != s.project_epoch
                    || Some(e.old.target) != s.active_node
                    || !s.parametric.contains(&e.old)
                    || crate::app::capture_active(s)
                    || s.active_job.is_none() && target(s, false).is_err()
            })
    })
}

pub fn applied(ctx: &Context) {
    // The rebuild consumes its own preview. Do not send a second Discard job.
    take(ctx);
}

pub fn close(ctx: &Context, s: &AppStateSnapshot) -> Option<UiCommand> {
    let e = take(ctx)?;
    if e.epoch != s.project_epoch {
        return None;
    }
    let requested = e.requested.as_deref()?;
    Some(e.command(RebuildAction::Discard, requested))
}

impl PaintEditor {
    fn add_region(&mut self) {
        let regions = &mut self.draft.paint.regions;
        let mut i = regions.len() + 1;
        while regions.iter().any(|r| r.name == format!("Region {i}")) {
            i += 1;
        }
        self.active = regions.len();
        regions.push(PaintRegion {
            name: format!("Region {i}"),
            protect: true,
            ..Default::default()
        });
    }
    fn command(&self, action: RebuildAction, draft: &ParametricMesh) -> UiCommand {
        UiCommand::Mesh(MeshCmd::Rebuild {
            project_epoch: self.epoch,
            expected: Box::new(self.old.clone()),
            draft: Box::new(draft.clone()),
            action,
        })
    }
}

/// Keep the request local to this operation. A previous tool's preview is not consent.
pub fn inspector(
    ui: &mut Ui,
    s: &AppStateSnapshot,
    commands: &mut Vec<UiCommand>,
    de: bool,
) -> bool {
    let Some(mut e) = take(ui.ctx()) else {
        return true;
    };
    let tr = |a, b| if de { a } else { b };
    let mut close = false;
    ui.push_id(e.old.version, |ui| {
        let reason = target(s, de).err();
        let mut valid = false;
        let painted = e
            .draft
            .paint
            .regions
            .iter()
            .any(|r| r.strokes.iter().any(|s| !s.erase))
            || (e.draft.paint.regions.is_empty() && !e.old.paint.regions.is_empty());
        let reserve = match e.preview(s) {
            Some(p) if !p.detail_status.is_empty() => 182.,
            Some(_) => 144.,
            None => 84.,
        };
        let height = (ui.available_height() - reserve).max(25.);
        egui::ScrollArea::vertical()
            .id_salt("paint-body")
            .auto_shrink([false, false])
            .max_height(height)
            .show(ui, |ui| {
                if let Some(node) = s.scene.iter().find(|n| n.id == e.old.target) {
                    ui.add(
                        egui::Label::new(format!("{} · v{}", node.name, e.old.version)).truncate(),
                    );
                }
                ui.add_enabled_ui(reason.is_none(), |ui| {
                    e.controls(ui, de);
                    if e.draft.paint.regions.get(e.active).is_some_and(|r| r.detail_mm.is_some()) {
                        let ready = painted && e.named() && e.draft.paint.valid()
                            && detail_error(&e.draft, de).is_none() && e.epoch == s.project_epoch
                            && s.parametric.contains(&e.old) && Some(e.old.target) == s.active_node
                            && commands.is_empty();
                        let check = egui::Button::new(tr("Detailgrößen prüfen", "Check feature sizes"));
                        if ui.add_enabled(ready, check).on_hover_text(tr(
                            "Bis zu vier Versuche für die aktive Region. Andere Einstellungen bleiben gleich.",
                            "Up to four trials for the active region. Other settings stay fixed.",
                        )).clicked() {
                            e.requested = Some(Arc::new(e.draft.clone()));
                            e.heatmap = true;
                            commands.push(e.command(RebuildAction::ProbeDetail(e.active), &e.draft));
                        }
                        if let Some(p) = e.preview(s).filter(|p| p.detail_probe == Some(e.active))
                            && let Some(size) = detail_comparison(ui, &p.detail_scores, de)
                        {
                            e.draft.paint.regions[e.active].detail_mm = Some(size);
                            e.requested = None;
                        }
                    }
                });
                if let Some(p) = e.preview(s).filter(|p| !p.detail_status.is_empty()) {
                    if e.old.direct {
                        let allowed = reason.is_none() && commands.is_empty()
                            && e.epoch == s.project_epoch && s.parametric.contains(&e.old)
                            && Some(e.old.target) == s.active_node;
                        if ui.add_enabled(allowed, egui::Button::new(tr(
                            "Adaptive Kopie (Test)", "Adaptive copy (test)"
                        ))).clicked() {
                            commands.push(e.command(RebuildAction::AdaptiveCopy, &e.draft));
                        }
                        ui.small(tr(
                            "Statische Kopie mit neuen Dreiecken in Messregionen. Vorschau zeigt nur die Verschiebung. Zum Speichern der Einstellungen zuerst Anwenden.",
                            "Static copy with new triangles in detail regions. Preview shows displacement only. Apply first to save your settings.",
                        ));
                    }
                    diagnostics(ui, support_counts(&mut e.support, &p.detail_status), de);
                }
                if let Some(reason) = reason {
                    fields::validation(ui, reason);
                }
                if !painted {
                    ui.small(tr("Zuerst auf dem Netz malen.", "Paint on the mesh first."));
                }
                let named = e.named();
                let plan_valid = e.draft.paint.valid();
                let detail_error = detail_error(&e.draft, de);
                valid = named && plan_valid && detail_error.is_none();
                if let Some(reason) = detail_error {
                    fields::validation(ui, reason);
                }
                if !named {
                    fields::validation(
                        ui,
                        tr(
                            "Eindeutige Regionsnamen eingeben.",
                            "Enter unique region names.",
                        ),
                    );
                }
                if !plan_valid {
                    fields::validation(
                        ui,
                        tr(
                            "Name kürzen oder Pinselstriche entfernen.",
                            "Shorten the name or remove brush strokes.",
                        ),
                    );
                }
            });
        let reviewed = e.preview(s);
        if let Some(p) = reviewed {
            if p.displacement.is_empty() {
                ui.small(tr("Vorschau ohne Regionen", "Preview without regions"));
            } else {
                let values = &p.displacement;
                if e.scale
                    .as_ref()
                    .is_none_or(|(prev, _)| !prev.ptr_eq(&Arc::downgrade(values)))
                {
                    e.scale = Some((
                        Arc::downgrade(values),
                        values.iter().copied().fold(0., f32::max),
                    ));
                }
                let peak = e.scale.as_ref().unwrap().1;
                fields::toggle(
                    ui,
                    &mut e.heatmap,
                    &format!("{} · 0 – {peak:.4} mm", tr("Verschiebung", "Displacement")),
                );
                if e.heatmap {
                    legend(ui, peak, !p.detail_status.is_empty());
                    if !p.detail_status.is_empty() {
                        show_support(ui, &mut e.support, &p.detail_status, de);
                    }
                }
            }
        }
        ui.separator();
        let ready = painted
            && reason.is_none()
            && valid
            && e.epoch == s.project_epoch
            && Some(e.old.target) == s.active_node
            && s.parametric.contains(&e.old)
            && !commands
                .iter()
                .any(|c| matches!(c, UiCommand::Scene(scan_api::SceneCmd::SelectNode(_))));
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(ready, egui::Button::new(tr("Vorschau", "Preview")))
                .clicked()
            {
                e.requested = Some(Arc::new(e.draft.clone()));
                e.heatmap = true;
                commands.push(e.command(RebuildAction::Preview, &e.draft));
            }
            if ui.button(tr("Abbrechen", "Cancel")).clicked() {
                close = true;
            }
        });
        if ui_kit::primary_button(ui, tr("Anwenden", "Apply"), ready && reviewed.is_some())
            .on_disabled_hover_text(tr(
                "Zuerst aktuelle Vorschau berechnen.",
                "Preview the current settings first.",
            ))
            .on_hover_text(tr(
                "Dieses Netz ersetzen. Die Quellwolke bleibt erhalten.",
                "Replace this mesh, keeping the source cloud.",
            ))
            .clicked()
        {
            commands.push(e.command(RebuildAction::Apply, &e.draft));
            // Keep the draft and its preview until the queue accepts Apply.
        }
    });
    put(ui.ctx(), e);
    close
}

impl PaintEditor {
    fn named(&self) -> bool {
        let mut names = std::collections::HashSet::new();
        self.draft
            .paint
            .regions
            .iter()
            .all(|r| !r.name.trim().is_empty() && names.insert(r.name.trim().to_lowercase()))
    }
    fn preview<'a>(&self, s: &'a AppStateSnapshot) -> Option<&'a scan_api::RebuildPreview> {
        s.rebuild_preview
            .as_ref()
            .filter(|p| self.requested.as_deref() == Some(&self.draft) && p.draft == self.draft)
    }
    fn controls(&mut self, ui: &mut Ui, de: bool) {
        let tr = |a, b| if de { a } else { b };
        fields::step(ui, tr("Pinsel", "Brush"), |ui| {
            ui.horizontal_wrapped(|ui| {
                if fields::choice(
                    ui,
                    &mut self.mode,
                    &[
                        (Mode::Brush, tr("Freihand", "Freehand")),
                        (Mode::Fill, tr("Fläche", "Fill")),
                        (Mode::Cylinder, tr("Zylinder", "Cylinder")),
                        (Mode::Lasso, "Lasso"),
                    ],
                ) {
                    self.selection_failed = false;
                }
            });
            if self.selection_failed {
                fields::validation(
                    ui,
                    tr(
                        "Keine eindeutige Auswahl oder zu viele Punkte. Bereich prüfen.",
                        "No clear selection or too many points. Check region.",
                    ),
                );
            }
            match self.mode {
                Mode::Fill => {
                    ui.label(tr("Stopp an Kanten ab", "Stop at edges from"));
                    fields::number(ui, &mut self.angle, 1.0..=89., 1., "°");
                }
                Mode::Cylinder => {
                    ui.label(tr("Radiale Toleranz", "Radial tolerance"));
                    fields::number(ui, &mut self.tolerance_mm, 0.01..=5., 0.01, " mm");
                }
                Mode::Lasso => {
                    ui.small(tr(
                        "Sichtbare Fläche umfahren.",
                        "Outline the visible surface.",
                    ));
                }
                Mode::Brush => {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Durchmesser", "Diameter"));
                        fields::number(ui, &mut self.diameter_mm, 0.1..=200., 0.1, " mm");
                    });
                    ui.spacing_mut().slider_width = ui.available_width();
                    ui.add(
                        egui::Slider::new(&mut self.diameter_mm, 0.1..=200.)
                            .logarithmic(true)
                            .show_value(false),
                    );
                    ui.small(tr(
                        "Ziehen: malen · Umschalt: radieren · Strg + Mausrad: Größe",
                        "Drag to paint · Shift to erase · Ctrl + wheel to resize",
                    ));
                }
            }
            if self.mode != Mode::Brush {
                ui.small(tr(
                    "Umschalt: abziehen · Auswahl an dieses Netz gebunden",
                    "Shift: subtract · Selection bound to this mesh",
                ));
            }
            let source = detail_source(&self.draft, de);
            let first_detail = !self
                .draft
                .paint
                .regions
                .iter()
                .any(|r| r.detail_mm.is_some());
            if let Some(region) = self.draft.paint.regions.get_mut(self.active) {
                ui.push_id(self.active, |ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut region.name)
                            .hint_text(tr("Regionsname", "Region name"))
                            .char_limit(64)
                            .desired_width(ui.available_width()),
                    );
                    if profile_ui(ui, region, source, de) && first_detail {
                        self.draft.paint.iterations = 0;
                    }
                    if ui
                        .add_enabled(
                            !region.strokes.is_empty(),
                            egui::Button::new(tr("Letzten Strich zurück", "Undo last stroke"))
                                .small(),
                        )
                        .clicked()
                    {
                        region.strokes.pop();
                    }
                });
            }
        });
        fields::step(ui, tr("Zusatzglättung", "Extra smoothing"), |ui| {
            fields::slider(
                ui,
                tr("Global · Durchläufe", "Global · iterations"),
                &mut self.draft.paint.iterations,
                0..=10,
                |v| v.to_string(),
            );
            ui.small(tr(
                "0 = aus. Ab 1 nach der Verfeinerung auch ungemalte Bereiche leicht glätten, „Glätten“ stärker. Schutz und Messdetails bleiben ausgenommen.",
                "After refinement: 0 = off. At 1 or more, smooth unpainted areas lightly and Smooth regions more strongly. Protect and measured detail are excluded.",
            ));
        });
        fields::step(ui, tr("Regionen", "Regions"), |ui| {
            ui.small(tr(
                "Zum Sortieren ziehen. Unten liegende Regionen haben Vorrang.",
                "Drag to reorder. Lower regions override earlier ones.",
            ));
            let mut moved = None;
            for (i, r) in self.draft.paint.regions.iter().enumerate() {
                let text = format!("{} · {}", i + 1, r.name);
                let row = ui.add_sized(
                    [ui.available_width(), 24.],
                    egui::Button::new(text)
                        .selected(self.active == i)
                        .truncate()
                        .sense(egui::Sense::click_and_drag()),
                );
                if row.clicked() {
                    self.active = i;
                }
                row.dnd_set_drag_payload(RegionDrag(ui.scope_id(), i));
                if let Some(drag) = row.dnd_hover_payload::<RegionDrag>() {
                    ui.painter().hline(
                        row.rect.x_range(),
                        if drag.1 > i {
                            row.rect.top()
                        } else {
                            row.rect.bottom()
                        },
                        (2., crate::theme::ACCENT_CYAN),
                    );
                }
                if let Some(drag) = row.dnd_release_payload::<RegionDrag>()
                    && drag.0 == ui.scope_id()
                    && drag.1 != i
                {
                    moved = Some((drag.1, i));
                }
            }
            if let Some((from, to)) = moved
                && from < self.draft.paint.regions.len()
            {
                let region = self.draft.paint.regions.remove(from);
                self.draft.paint.regions.insert(to, region);
                self.active = to;
            }
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(
                        self.draft.paint.regions.len() < 256,
                        egui::Button::new("+ Region"),
                    )
                    .clicked()
                {
                    self.add_region();
                }
                if ui
                    .add_enabled(
                        !self.draft.paint.regions.is_empty(),
                        egui::Button::new(tr("Entfernen", "Remove")),
                    )
                    .clicked()
                {
                    self.draft.paint.regions.remove(self.active);
                    self.active = self
                        .active
                        .min(self.draft.paint.regions.len().saturating_sub(1));
                }
            });
        });
    }
}
#[derive(Clone, Copy)]
struct RegionDrag(Id, usize);

/// Reserve red exclusively for unsupported vertices when showing measurement support.
pub fn displacement_color(t: f32, detail: bool) -> egui::Color32 {
    let v = t.clamp(0., 1.) * if detail { 2.5 } else { 4. };
    let channel = |center: f32| ((1.5 - (v - center).abs()).clamp(0., 1.) * 255.) as u8;
    egui::Color32::from_rgb(
        channel(if detail { 3. } else { 3.5 }),
        channel(2.),
        channel(0.5),
    )
}

fn legend(ui: &mut Ui, peak: f32, detail: bool) {
    let (bar, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 9.), egui::Sense::hover());
    let mut mesh = egui::Mesh::default();
    for i in 0..=8u32 {
        let t = i as f32 / 8.;
        let x = bar.left() + bar.width() * t;
        let color = displacement_color(if peak > 0. { t } else { 0. }, detail);
        mesh.colored_vertex(egui::pos2(x, bar.top()), color);
        mesh.colored_vertex(egui::pos2(x, bar.bottom()), color);
        if i > 0 {
            let k = i * 2;
            mesh.add_triangle(k - 2, k - 1, k);
            mesh.add_triangle(k, k - 1, k + 1);
        }
    }
    ui.painter().add(egui::Shape::mesh(mesh));
}

pub fn open(ctx: &Context) -> bool {
    ctx.data_mut(|d| {
        d.get_temp_mut_or_default::<Option<PaintEditor>>(key())
            .is_some()
    })
}

/// Bind a saved layer to this frame's selected recipe, never to a future selection.
pub fn tree(ui: &mut Ui, s: &AppStateSnapshot, r: &ParametricMesh, de: bool) -> Option<usize> {
    if r.paint.regions.is_empty() {
        return None;
    }
    let tr = |a, b| if de { a } else { b };
    let reason = if s.active_node != Some(r.target) {
        Some(tr(
            "Zuerst dieses Netz auswählen.",
            "Select this mesh first.",
        ))
    } else if open(ui.ctx()) {
        Some(tr(
            "Region im Werkzeug wählen.",
            "Choose a region in the inspector.",
        ))
    } else {
        target(s, de).err()
    };
    let mut picked = None;
    crate::panels::scene_tree::cad::group(
        ui,
        ("paint", s.project_epoch, r.target.0, r.version),
        crate::icons::Icon::PaintRegion,
        &format!(
            "{} ({})",
            tr("Bearbeitungsregionen", "Regions"),
            r.paint.regions.len()
        ),
        true,
        |ui| {
            for (index, region) in r.paint.regions.iter().enumerate() {
                use crate::panels::scene_tree::cad::{Status, row};
                let status = if !r.enabled {
                    Status::Invalid
                } else if r.pending_merge.is_some() {
                    Status::Review
                } else {
                    Status::Current
                };
                let action = tr("Region bearbeiten", "Edit region");
                let response = row(
                    ui,
                    crate::icons::Icon::PaintRegion,
                    &region.name,
                    status,
                    reason.is_none(),
                    de,
                )
                .on_disabled_hover_text(reason.unwrap_or_default())
                .on_hover_text(action);
                if crate::panels::scene_tree::cad::edit_action(&response, action) {
                    picked = Some(index);
                }
            }
        },
    );
    picked
}
