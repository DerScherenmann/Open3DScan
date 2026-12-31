//! Scene Outliner (anchored at top of left sidebar):
//! Scene order, visibility, feature glyphs and per-object context actions.

use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};
use scan_api::{AppStateSnapshot, SceneCmd, SceneNodeId, SceneNodeKind, UiCommand};

use super::PanelCtx;
mod cuts;
pub(crate) mod cad;
mod details;
mod merge;
mod overlap;
mod rebuild;
pub(crate) use rebuild::blocked as rebuild_blocked;
#[cfg(test)]
pub(crate) mod rebuild_tests;
pub(crate) use details::feature_tree;
use details::node_details;
use super::export::can_request_export;
use crate::icons::Icon;
use crate::theme::{
    ACCENT_ACTIVE_BG, ACCENT_CYAN, BORDER_SUBTLE, STATUS_BLUE, STATUS_GREEN, STATUS_RED,
    STATUS_YELLOW, TEXT_DISABLED, TEXT_MUTED, TEXT_PRIMARY, WELL_BG,
};
use crate::ui_kit::{card, format_count, icon_button, section_title};

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::*;

    #[test]
    fn ui114_scene_headers_follow_language_not_object_names() {
        let mut snap = scan_backend::MockScannerBackend::new().snapshot();
        snap.scene[0].name = "Messung".into();
        let mut tree = SceneTreePanel::default();
        let ctx = egui::Context::default();
        for (de, title) in [(true, "Punktwolken"), (false, "Point clouds")] {
            let mut out = ctx.run_ui(Default::default(), |ui| {
                tree.ui(ui, &mut PanelCtx {
                    snap: &snap,
                    commands: &mut vec![],
                    fit_node: &mut None,
                    selected_points: 0,
                    interaction: &mut Default::default(),
                }, de);
            });
            out.textures_delta.clear();
            let labels = out.shapes.iter().filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.text()),
                _ => None,
            }).collect::<Vec<_>>();
            assert!(!labels.iter().any(|t| t.starts_with(title) || *t == "PTS"), "{labels:?}");
            assert!(labels.contains(&"Messung"));
        }
    }

    #[test]
    fn outliner_export_rejects_replaced_project() {
        let mut snap = scan_backend::MockScannerBackend::new().snapshot();
        let target = snap.scene[0].id;
        snap.active_node = Some(target);
        let mut tree = SceneTreePanel::default();
        tree.export_request = Some((snap.project_epoch, target));
        snap.project_epoch += 1;
        assert!(!tree.take_export_request(&snap));
        tree.export_request = Some((snap.project_epoch, target));
        assert!(tree.take_export_request(&snap));
        assert!(!tree.take_export_request(&snap));
    }

    #[test]
    fn narrow_feature_card_keeps_long_names_inside_and_opens_details() {
        let ctx = egui::Context::default();
        let title = "Bezugsebene mit einem sehr langen Namen für die Werkstückaufnahme";
        let render = |events| {
            let mut out = ctx.run_ui(egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(228., 550.))),
                events,
                ..Default::default()
            }, |ui| {
                card(ui, |ui| {
                    tree_header(ui, "Projektbaum", 1);
                    egui::CollapsingHeader::new("Ebenen (1)").default_open(true).show(ui, |ui| {
                        crate::viewport::measurements::Element::Plane(1).row(ui, 0, false, true, title, |ui| {
                            ui.label("Messdetails");
                        });
                    });
                });
                assert!(ui.min_rect().width() <= 228.5, "{:?}", ui.min_rect());
            });
            out.textures_delta.clear();
            out.shapes.iter().filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some((t.galley.text().to_owned(), t.visual_bounding_rect().center())),
                _ => None,
            }).collect::<Vec<_>>()
        };
        let pos = render(vec![]).into_iter().find(|(t, _)| t == title).unwrap().1;
        for pressed in [true, false] {
            render(vec![egui::Event::PointerMoved(pos), egui::Event::PointerButton {
                pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default(),
            }]);
        }
        assert!(render(vec![]).iter().any(|(t, _)| t == "Messdetails"));
    }

    #[test]
    fn features_and_mesh_filters_do_not_cross_trees() {
        let mut snap = AppStateSnapshot::default();
        for id in [1, 2] {
            snap.scene.push(SceneNode {
                id: SceneNodeId(id), name: format!("Testnetz {id}"), kind: SceneNodeKind::Mesh,
                visible: true, locked: false, vertex_count: 8, triangle_count: 12,
                bounds_mm: [[0.; 3]; 2], transform: [[0.; 4]; 4],
            });
        }
        snap.datums.push(DatumPlane {
            id: DatumId(1), name: "Auflage".into(), node: SceneNodeId(1), source_revision: 0,
            geometry_sha256: [0; 32], needs_recompute: false, used: Default::default(), rms_mm: 0.,
            point: [0.; 3], normal: [0., 0., 1.], geometry_revision: 0, provenance: DatumProvenance::Manual,
        });
        snap.precision_history.push(PrecisionRevision { recipe: Default::default(), result: Some(SceneNodeId(2)) });
        let render = |right: bool, de: bool| {
            let ctx = egui::Context::default();
            let mut out = ctx.run_ui(Default::default(), |ui| {
                if right {
                    feature_tree(ui, &snap, &mut vec![], de);
                } else {
                    for n in &snap.scene { ui.push_id(n.id.0, |ui| node_details(ui, &snap, n, &mut vec![], de)); }
                }
            });
            out.textures_delta.clear();
            out.shapes.iter().filter_map(|s| match &s.shape {
                egui::epaint::Shape::Text(t) => Some(t.galley.text().to_owned()), _ => None,
            }).collect::<Vec<_>>().join(" ")
        };
        let features = render(true,true);
        let english = render(true,false);
        assert!(features.contains("PROJEKTBAUM 1"), "{features}");
        assert!(english.contains("PROJECT TREE 1"), "{english}");
        assert!(!features.contains("PLN") && !english.contains("PLN"));
        assert!(english.contains("Deviation") && english.contains("Bores") && !english.contains("Abweichung"));
        assert!(features.contains("Abweichung") && features.contains("mm"),"{features}");
        assert!(features.contains("Auflage") && features.contains("Bohrungen"));
        assert!(!features.contains("Testnetz") && !features.contains("Filter"));
        let left = render(false,true);
        assert_eq!(left.matches("Präzisionsfilter").count(), 1);
        assert!(!left.contains("Auflage"));
    }
}

#[derive(Default)]
pub struct SceneTreePanel {
    editor: Option<rebuild::Editor>,
    cut: Option<cuts::Editor>,
    merge: Option<merge::Editor>,
    hide_cuts: bool,
    other_editor: bool,
    pub(crate) paint_request: Option<usize>,
    renaming: Option<(SceneNodeId, String)>,
    export_request: Option<(u64, SceneNodeId)>,
}

fn tree_header(ui: &mut egui::Ui, title: &str, count: usize) {
    ui.horizontal(|ui| {
        section_title(ui, title);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            Frame::new()
                .fill(WELL_BG)
                .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                .corner_radius(CornerRadius::same(10))
                .inner_margin(Margin::symmetric(7, 1))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(count.to_string())
                            .monospace()
                            .size(10.5)
                            .color(TEXT_MUTED),
                    );
                });
        });
    });
}

fn object_icon(ui: &mut egui::Ui, kind: SceneNodeKind, merged: bool, status: Option<cad::Status>, de: bool) {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(18.), egui::Sense::hover());
    let (icon, color, label) = match kind {
        SceneNodeKind::PointCloud if merged => (Icon::MergeClouds, ACCENT_CYAN, ["Zusammenführung", "Merged cloud"]),
        SceneNodeKind::PointCloud => (Icon::CloudPoints, ACCENT_CYAN, ["Punktwolke", "Point cloud"]),
        SceneNodeKind::Mesh => (Icon::Mesh, STATUS_GREEN, ["Netz", "Mesh"]),
        SceneNodeKind::CadReference => (Icon::SolidCopy, STATUS_BLUE, ["CAD-Referenz", "CAD reference"]),
        SceneNodeKind::FittedPrimitive => (Icon::Metrology, STATUS_YELLOW, ["Formelement", "Fitted primitive"]),
        SceneNodeKind::CrossSection => (Icon::LaserLines, STATUS_YELLOW, ["Schnitt", "Cross section"]),
    };
    crate::icons::paint_icon(ui.painter(), rect, icon, color);
    let name = label[usize::from(!de)];
    if let Some(status) = status {
        status.draw(ui, rect);
        response.on_hover_text(format!("{name} · {}", status.label(de)));
    } else { response.on_hover_text(name); }
}

fn type_badge(ui: &mut egui::Ui, icon: Icon, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(18.), egui::Sense::hover());
    crate::icons::paint_icon(ui.painter(), rect, icon, color);
}

pub(crate) fn feature_row(
    ui: &mut egui::Ui,
    id: egui::Id,
    title: &str,
    badge: (Icon, Color32),
    eye: impl FnOnce(&mut egui::Ui),
    body: impl FnOnce(&mut egui::Ui),
) {
    let state = egui::collapsing_header::CollapsingState::load_with_default_open(
        ui.ctx(), id, false,
    );
    let open = state.is_open();
    let mut clicked = false;
    let mut header = state.show_header(ui, |ui| {
        Frame::new()
            .fill(if open { ACCENT_ACTIVE_BG } else { Color32::TRANSPARENT })
            .stroke(Stroke::new(1.0, if open { ACCENT_CYAN.gamma_multiply(0.5) } else { Color32::TRANSPARENT }))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(5, 3))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 5.0;
                    eye(ui);
                    type_badge(ui, badge.0, badge.1);
                    clicked = ui.add(egui::Label::new(RichText::new(title).color(TEXT_PRIMARY))
                        .truncate().sense(egui::Sense::click()))
                        .on_hover_text(title).clicked();
                });
            });
    });
    if clicked { header.toggle(); }
    header.body(body);
}

fn history_blocked(s: &AppStateSnapshot, busy: bool, de: bool) -> Option<&'static str> {
    let tr = |a, b| if de { a } else { b };
    if crate::app::capture_active(s) || s.active_job.is_some() {
        Some(tr(
            "Aufnahme oder Berechnung läuft.",
            "Capture or job in progress.",
        ))
    } else if busy
        || s.rebuild_preview.is_some()
        || s.fusion_preview.is_some()
        || s.smoothing_preview.is_some()
        || s.precision_preview.is_some()
        || s.timeline_preview.is_some()
    {
        Some(tr(
            "Andere Bearbeitung zuerst beenden.",
            "Finish the other edit first.",
        ))
    } else {
        None
    }
}

impl SceneTreePanel {
    pub(crate) fn cut_open(&self) -> bool {
        self.cut.is_some() || self.merge.is_some()
    }

    pub(crate) fn set_cut_context(&mut self, studio: bool, other_editor: bool) {
        self.hide_cuts = !studio;
        self.other_editor = other_editor;
        if !studio { self.cut = None; self.merge = None; }
    }

    pub(crate) fn take_export_request(&mut self, snap: &AppStateSnapshot) -> bool {
        self.export_request.take().is_some_and(|(epoch, id)| {
            epoch == snap.project_epoch && can_request_export(snap, id)
        })
    }

    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        self.ui_with_scan(ui, ctx, de, None);
    }

    pub(crate) fn ui_with_scan(
        &mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool,
        scan: Option<&super::scan::ScanPanel>,
    ) {
        let tr = |de_text, en_text| if de { de_text } else { en_text };
        let show_cuts = scan.is_none() && !self.hide_cuts;
        let busy = self.other_editor || self.editor.is_some() || crate::paint::open(ui.ctx());
        card(ui, |ui| {
            tree_header(ui, tr("Szene", "Scene"), ctx.snap.scene.len());

            if ctx.snap.scene.is_empty() {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(tr("Noch keine Scans. In Scan aufnehmen oder Projekt öffnen.", "No scans yet. Arm the scanner or open a project."))
                        .size(11.5)
                        .color(TEXT_MUTED),
                );
                return;
            }

            ui.add_space(4.0);
            let height = ui.available_height() * 0.4;
            let limit = if scan.is_some() {
                height.clamp(48.0, 280.0)
            } else {
                height.clamp(172.0, 360.0)
            };
            egui::ScrollArea::vertical()
                .id_salt("scene_tree_scroll")
                .min_scrolled_height(48.0)
                .max_height(limit)
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 3.0;
                    for node in &ctx.snap.scene {
                        let recipe = (scan.is_none() && node.kind == SceneNodeKind::Mesh)
                            .then(|| ctx.snap.parametric.iter().find(|r| r.target == node.id)).flatten();
                        let is_active = ctx.snap.active_node == Some(node.id);
                        let row_fill = if is_active {
                            ACCENT_ACTIVE_BG
                        } else {
                            Color32::TRANSPARENT
                        };
                        let row_stroke = if is_active {
                            Stroke::new(1.0, Color32::from_rgba_unmultiplied(56, 189, 248, 120))
                        } else {
                            Stroke::NONE
                        };

                        let history = (show_cuts && node.kind == SceneNodeKind::PointCloud)
                            .then(|| ctx.snap.cuts.iter().find(|h| h.target == node.id && !h.steps.is_empty())).flatten();
                        let merge = (show_cuts && node.kind == SceneNodeKind::PointCloud)
                            .then(|| ctx.snap.merges.iter().find(|r| r.target == node.id)).flatten();
                        let id = ui.make_persistent_id(("scene-node", ctx.snap.project_epoch, node.id.0, history.is_some() || merge.is_some()));
                        let quality = (scan.is_none() && node.kind == SceneNodeKind::Mesh)
                            .then(|| ctx.snap.overlap_maps.iter().find(|m| m.node == node.id)).flatten();
                        let original = ctx.snap.cloud_originals.iter().find(|o| o.node == node.id && node.kind == SceneNodeKind::PointCloud);
                        egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, recipe.is_some() || quality.is_some() || history.is_some() || merge.is_some() || original.is_some())
                            .show_header(ui, |ui| {
                        Frame::new()
                            .fill(row_fill)
                            .stroke(row_stroke)
                            .corner_radius(CornerRadius::same(5))
                            .inner_margin(Margin::symmetric(5, 3))
                            .show(ui, |ui| {
                                ui.set_width(ui.available_width());
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 5.0;

                                    // Visibility toggle (vector Eye icon)
                                    let eye_icon = if node.visible {
                                        Icon::Eye
                                    } else {
                                        Icon::EyeOff
                                    };
                                    let eye_col = if node.visible {
                                        ACCENT_CYAN
                                    } else {
                                        TEXT_DISABLED
                                    };
                                    if icon_button(
                                        ui,
                                        eye_icon,
                                        eye_col,
                                        if node.visible {
                                            tr("Im Ansichtsfenster ausblenden", "Hide in viewport")
                                        } else {
                                            tr("Im Ansichtsfenster anzeigen", "Show in viewport")
                                        },
                                    )
                                    .clicked()
                                    {
                                        ctx.commands.push(UiCommand::Scene(
                                            SceneCmd::SetNodeVisible(node.id, !node.visible),
                                        ));
                                    }

                                    let status = if recipe.is_some_and(|r| !r.enabled) {
                                        Some(cad::Status::Invalid)
                                    } else if merge.is_some_and(|r| r.stale)
                                        || recipe.is_some_and(|r| r.pending_merge.is_some() || ctx.snap.merges.iter().any(|m| m.target == r.source && m.stale))
                                        || history.is_some_and(|h| h.steps.iter().any(|v| v.enabled && v.registration.as_ref().is_some_and(|f| f.needs_review))) {
                                        Some(cad::Status::Review)
                                    } else { None };
                                    object_icon(ui, node.kind, merge.is_some(), status, de);
                                    let compact = ui.available_width() < 125.;
                                    let name_width = (ui.available_width() - if compact { 5. } else { 51. }).max(38.0);
                                    if let Some((rid, buf)) = &mut self.renaming
                                        && *rid == node.id
                                    {
                                        let resp = ui.add(
                                            egui::TextEdit::singleline(buf).desired_width(name_width),
                                        );
                                        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                                            self.renaming = None;
                                        } else if resp.lost_focus()
                                            && ui.input(|i| i.key_pressed(egui::Key::Enter))
                                        {
                                            let new_name = buf.trim().to_string();
                                            if !new_name.is_empty() {
                                                ctx.commands.push(UiCommand::Scene(
                                                    SceneCmd::RenameNode(node.id, new_name),
                                                ));
                                            }
                                            self.renaming = None;
                                        }
                                    } else {
                                        let name_col = if is_active {
                                            Color32::WHITE
                                        } else if node.visible {
                                            TEXT_PRIMARY
                                        } else {
                                            TEXT_MUTED
                                        };
                                        let (rect, response) = ui.allocate_exact_size(Vec2::new(name_width, 20.), egui::Sense::click());
                                        let text = egui::WidgetText::from(RichText::new(&node.name).size(12.).color(name_col))
                                            .into_galley(ui, Some(egui::TextWrapMode::Truncate), name_width, egui::TextStyle::Body);
                                        let origin = rect.left_center() - Vec2::new(0., text.size().y * 0.5);
                                        ui.painter().galley(origin, text, name_col);
                                        let name_resp = response.on_hover_text(format!("{}\n{}", node.name, if recipe.is_some() {
                                            tr("Doppelklick: bearbeiten · Rechtsklick: Aktionen", "Double-click to edit · Right-click for actions")
                                        } else { tr("Klick: isolieren · Rechtsklick: Aktionen", "Click to isolate · Right-click for actions") }));
                                        if let Some(r) = recipe {
                                            if name_resp.double_clicked() && !crate::paint::open(ui.ctx()) && rebuild::blocked(ctx.snap, r, de).is_none() {
                                                self.editor = Some(rebuild::Editor::mesh(ctx.snap, r));
                                            } else if name_resp.clicked() {
                                                ctx.commands.push(UiCommand::Scene(SceneCmd::SelectNode(Some(node.id))));
                                            }
                                        } else if name_resp.clicked() {
                                            ctx.commands.push(UiCommand::Scene(
                                                SceneCmd::SelectNode(Some(node.id)),
                                            ));
                                            for other in &ctx.snap.scene {
                                                if other.kind == node.kind {
                                                    ctx.commands.push(UiCommand::Scene(
                                                        SceneCmd::SetNodeVisible(
                                                            other.id,
                                                            other.id == node.id,
                                                        ),
                                                    ));
                                                }
                                            }
                                            *ctx.fit_node = Some(node.id);
                                        }
                                        let node_id = node.id;
                                        let node_name = node.name.clone();
                                        let node_visible = node.visible;
                                        let node_kind = node.kind;
                                        name_resp.context_menu(|ui| {
                                            if let Some(r) = recipe {
                                                rebuild::menu(ui, ctx.snap, r, &mut self.editor, de);
                                                ui.separator();
                                            }
                                            if node_kind == SceneNodeKind::PointCloud && ctx.snap.cloud_originals.iter().any(|o| o.node == node_id) {
                                                let enabled = ctx.snap.active_job.is_none() && !crate::app::capture_active(ctx.snap);
                                                if ui.add_enabled(enabled, egui::Button::new(tr("Klonen", "Clone")))
                                                    .on_hover_text(tr("Unveränderten Ausgangsstand als Arbeitskopie anlegen und bearbeitete Wolke ausblenden.", "Clone the original and hide the edited cloud."))
                                                    .on_disabled_hover_text(tr("Aufnahme oder Berechnung läuft.", "Capture or job in progress.")).clicked() {
                                                    ctx.commands.push(UiCommand::Project(scan_api::ProjectCmd::CloneOriginal { node: node_id, epoch: ctx.snap.project_epoch }));
                                                    ui.close();
                                                }
                                                ui.separator();
                                            }
                                            ui.label(
                                                RichText::new(&node_name)
                                                    .strong()
                                                    .size(11.5)
                                                    .color(TEXT_PRIMARY),
                                            );
                                            ui.separator();

                                            if let Some(scan) = scan
                                                && let Some(t) = ctx.snap.timelines.iter().find(|t| t.node == node_id)
                                            {
                                                if ui.add_enabled(
                                                    scan.resume_enabled(ctx.snap, t),
                                                    egui::Button::new(tr("Weiter scannen · Laser", "Continue scanning · Laser")),
                                                ).clicked() {
                                                    ctx.commands.push(UiCommand::Capture(scan_api::CaptureCmd::ContinueScan {
                                                        node: node_id, epoch: ctx.snap.project_epoch,
                                                    }));
                                                    ui.close();
                                                }
                                                ui.separator();
                                            }
                                            if ui.add_enabled(
                                                can_request_export(ctx.snap, node_id),
                                                egui::Button::new(if de { "Objekt exportieren…" } else { "Export object…" }),
                                            ).on_disabled_hover_text(if de {
                                                "Exportierbares Objekt auswählen und laufende Vorgänge beenden."
                                            } else {
                                                "Select an exportable object and finish any scan or job first."
                                            }).clicked() {
                                                self.export_request = Some((ctx.snap.project_epoch, node_id));
                                                ui.close();
                                            }

                                            ui.separator();
                                            if ui.button(tr("Auswählen und isolieren", "Select & Isolate")).clicked() {
                                                ctx.commands.push(UiCommand::Scene(
                                                    SceneCmd::SelectNode(Some(node_id)),
                                                ));
                                                for other in &ctx.snap.scene {
                                                    if other.kind == node_kind {
                                                        ctx.commands.push(UiCommand::Scene(
                                                            SceneCmd::SetNodeVisible(
                                                                other.id,
                                                                other.id == node_id,
                                                            ),
                                                        ));
                                                    }
                                                }
                                                *ctx.fit_node = Some(node_id);
                                                ui.close();
                                            }
                                            if ui
                                                .button(if node_visible { tr("Ausblenden", "Hide") } else { tr("Anzeigen", "Show") })
                                                .clicked()
                                            {
                                                ctx.commands.push(UiCommand::Scene(
                                                    SceneCmd::SetNodeVisible(
                                                        node_id,
                                                        !node_visible,
                                                    ),
                                                ));
                                                ui.close();
                                            }
                                            if ui.button(tr("Alle anzeigen", "Show All")).clicked() {
                                                for other in &ctx.snap.scene {
                                                    ctx.commands.push(UiCommand::Scene(
                                                        SceneCmd::SetNodeVisible(other.id, true),
                                                    ));
                                                }
                                                ui.close();
                                            }
                                            if ui.button(tr("Kamera ausrichten", "Frame Camera")).clicked() {
                                                *ctx.fit_node = Some(node_id);
                                                ui.close();
                                            }

                                            ui.separator();
                                            if ui.button(tr("Umbenennen", "Rename")).clicked() {
                                                self.renaming = Some((node_id, node_name.clone()));
                                                ui.close();
                                            }
                                            if ui
                                                .button(RichText::new(tr("Löschen", "Delete")).color(STATUS_RED))
                                                .clicked()
                                            {
                                                ctx.commands.push(UiCommand::Scene(
                                                    SceneCmd::DeleteNode(node_id),
                                                ));
                                                ui.close();
                                            }
                                        });
                                    }

                                    // Keep the count separate from the context menu.
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if compact { return; }
                                            let count = if node.triangle_count > 0 {
                                                format_count(node.triangle_count)
                                            } else {
                                                format_count(node.vertex_count)
                                            };
                                            ui.add_space(2.0);
                                            ui.label(
                                                RichText::new(count)
                                                    .monospace()
                                                    .size(10.2)
                                                    .color(TEXT_MUTED),
                                            );
                                        },
                                    );
                                });
                            });
                            }).body(|ui| {
                                if let Some(o) = original {
                                    let name = if o.from_scan { "Original" } else { tr("Ausgangsstand", "Baseline") };
                                    cad::row(ui, Icon::ReadOnly, &format!("{name} · {} · {}", format_count(o.points), tr("schreibgeschützt", "read-only")), cad::Status::Locked, true, de);
                                }
                                if let Some(r) = merge {
                                    merge::branch(ui, ctx.snap, r, &mut self.merge, busy || self.cut.is_some(), de);
                                }
                                if let Some(h) = history {
                                    cuts::branch(ui, ctx.snap, h, &mut self.cut, busy || self.merge.is_some(), de);
                                }
                                if let Some(r) = recipe {
                                    rebuild::branch(ui, ctx.snap, r, &mut self.editor, de);
                                    if let Some(index) = crate::paint::tree(ui, ctx.snap, r, de) {
                                        self.paint_request = Some(index);
                                    }
                                }
                                if let Some(map) = quality {
                                    overlap::branch(ui, ctx.snap, map, ctx.commands, de);
                                }
                                node_details(ui, ctx.snap, node, ctx.commands, de);
                            });
                    }
                });

            if let Some(active) = ctx
                .snap
                .active_node
                .and_then(|id| ctx.snap.scene.iter().find(|n| n.id == id))
            {
                ui.add_space(4.0);
                let dx = (active.bounds_mm[1][0] - active.bounds_mm[0][0]).max(0.0);
                let dy = (active.bounds_mm[1][1] - active.bounds_mm[0][1]).max(0.0);
                let dz = (active.bounds_mm[1][2] - active.bounds_mm[0][2]).max(0.0);
                Frame::new()
                    .fill(WELL_BG)
                    .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(7, 4))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.horizontal_wrapped(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "{} {} · {} {}",
                                    format_count(active.vertex_count), tr("Pkt.", "pts"),
                                    format_count(active.triangle_count), tr("Dreiecke", "tris"),
                                ))
                                .monospace()
                                .size(10.5)
                                .color(TEXT_MUTED),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(format!("{dx:.0}×{dy:.0}×{dz:.0} mm"))
                                            .monospace()
                                            .size(10.5)
                                            .color(ACCENT_CYAN),
                                    );
                                },
                            );
                        });
                    });
            }
            let _ = Vec2::ZERO;
        });
        if show_cuts {
            merge::dialog(ui.ctx(), ctx, &mut self.merge, busy || self.cut.is_some(), de);
            cuts::dialog(ui.ctx(), ctx, &mut self.cut, busy || self.merge.is_some(), de);
        } else {
            self.cut = None;
            self.merge = None;
        }
        if scan.is_none() {
            rebuild::dialog(ui.ctx(), ctx, &mut self.editor, de);
        } else {
            self.editor = None;
        }
    }
}