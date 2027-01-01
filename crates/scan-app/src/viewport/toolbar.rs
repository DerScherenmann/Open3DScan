//! Floating glass bottom-center viewport toolbar (Selection tools, Shading modes, View toggles).

use egui::{Pos2, Rect, RichText};
use scan_api::{
    AppStateSnapshot, EditCmd, ScannerBackend, SceneCmd, SceneNodeId, SceneNodeKind, SelectionTool,
    ShadingMode, UiCommand,
};

use super::ViewportWidget;
pub(super) mod overlap;
use crate::controls::{Action, hint};
use crate::icons::Icon;
use crate::interaction::SplitAlignState;
use crate::preferences::Preferences;
use crate::theme::{ACCENT_CYAN, STATUS_RED, TEXT_MUTED};
use crate::ui_kit::{format_count, glass_frame, icon_toggle_button};

pub(super) fn visible_overlap<'s, 'm>(
    snap: &'s AppStateSnapshot,
    lookup: impl FnOnce(SceneNodeId) -> Option<&'m scan_api::MeshBuffer>,
) -> Option<&'s scan_api::OverlapMap> {
    let map = snap.overlap_maps.iter().find(|m| Some(m.node) == snap.active_node)?;
    (map.epoch == snap.project_epoch
        && snap.active_node == Some(map.node)
        && snap.timeline_preview.is_none()
        && snap.scene.iter().any(|n| n.id == map.node && n.visible && n.kind == SceneNodeKind::Mesh)
        && map.matches(map.node, lookup(map.node)?))
        .then_some(map)
}

pub(super) struct ShadingControls<'a> {
    overlap: bool,
    pub mode: ShadingMode,
    pub(super) prefs: &'a Preferences,
    has_quality: bool,
    preview: bool,
}

impl<'a> ShadingControls<'a> {
    pub fn new(
        snap: &AppStateSnapshot,
        prefs: &'a Preferences,
        backend: &dyn ScannerBackend,
        split: &SplitAlignState,
    ) -> Self {
        let preview = snap.timeline_preview.is_some();
        // Split alignment displays a specific pair, not the scene's visibility mask.
        let overlap = !split.active && visible_overlap(snap, |id| backend.mesh_buffer(id)).is_some();
        let has_quality = overlap || !preview
            && snap.scene.iter().any(|node| {
                let shown = if split.active {
                    split.left_node == Some(node.id) || split.right_node == Some(node.id)
                } else {
                    node.visible
                };
                shown
                    && node.kind == SceneNodeKind::PointCloud
                    && snap.fusion_preview.as_ref().filter(|p| p.request.source == node.id)
                        .map(|p| p.cloud.as_ref())
                        .or_else(|| backend.point_cloud_buffer(node.id))
                        .and_then(|cloud| cloud.aligned_quality())
                        .is_some_and(|q| q.iter().any(|v| (0.0..=1.0).contains(v)))
            });
        // A temporary fallback must not overwrite the user's choice in the scene.
        let mode = if preview {
            ShadingMode::VertexColor
        } else if snap.shading_mode == ShadingMode::ScanQuality && !has_quality {
            ShadingMode::Solid
        } else {
            snap.shading_mode
        };
        Self {
            mode,
            prefs,
            has_quality,
            overlap,
            preview,
        }
    }

    fn buttons(&self, ui: &mut egui::Ui, commands: &mut Vec<UiCommand>) {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (mode, label) in [
            (
                ShadingMode::ScanQuality,
                self.prefs.text("Qualität", "Quality"),
            ),
            (ShadingMode::Solid, "Solid"),
            (ShadingMode::Wireframe, "Wire"),
            (ShadingMode::VertexColor, "Color"),
            (ShadingMode::Textured, "UV"),
            (ShadingMode::Matcap, "Matcap"),
        ] {
            let quality = mode == ShadingMode::ScanQuality;
            let response = ui.add_enabled(
                !self.preview && (!quality || self.has_quality),
                egui::Button::selectable(self.mode == mode, RichText::new(label).size(11.5)),
            );
            if response.clicked() {
                commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(mode)));
            }
            if self.preview {
                response.on_disabled_hover_text(self.prefs.text(
                    "Die Zeitachsen-Vorschau verwendet eigene Farben.",
                    "The timeline preview uses its own colors.",
                ));
            } else if quality && self.overlap {
                response.on_hover_text(self.prefs.text(
                    "Mehrfachfusion: höchste Konfliktstufe in der direkten Rasterumgebung. Keine Maßabweichung.",
                    "Multi-scan fusion: highest conflict level in the neighbouring cells. Not dimensional deviation.",
                ));
            } else if quality {
                response.on_hover_text(self.prefs.text(
                    "Relative Messqualität: Hellblau = niedrig, Orange = hoch. Ohne Wert: Solid. Keine Genauigkeit in mm.",
                    "Relative scan quality: light blue = low, orange = high. No value: Solid. Not accuracy in mm.",
                )).on_disabled_hover_text(self.prefs.text(
                    "Keine sichtbare Punktwolke mit Qualitätswerten.",
                    "No visible point cloud has quality data.",
                ));
            }
        }
    }

    pub fn split_toolbar(&self, ui: &egui::Ui, rect: Rect, commands: &mut Vec<UiCommand>) {
        egui::Area::new(egui::Id::unique("split_viewport_shading"))
            .order(egui::Order::Middle)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .fixed_pos(Pos2::new(rect.center().x, rect.bottom() - 14.0))
            .show(ui.ctx(), |ui| {
                glass_frame()
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| self.buttons(ui, commands));
                    });
            });
    }
}

impl ViewportWidget {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn ui_floating_toolbar(
        &mut self,
        ui: &mut egui::Ui,
        rect: Rect,
        snap: &AppStateSnapshot,
        commands: &mut Vec<UiCommand>,
        show_selection_tools: bool,
        active_cloud_id: Option<SceneNodeId>,
        selected_count: usize,
        shading: ShadingControls<'_>,
    ) {
        let quality_map = show_selection_tools && !self.export_preview && self.offline_preview.is_none()
            && shading.overlap && shading.mode == ShadingMode::ScanQuality;
        // A newly created quality copy can still have Generate open on a narrow screen.
        if self.whole_cloud_tool && rect.width() < 550. && !quality_map {
            return;
        }
        let toolbar_anchor = Pos2::new(rect.center().x, rect.bottom() - 14.0);
        egui::Area::new(egui::Id::unique("floating_viewport_controls").with((snap.project_epoch, active_cloud_id)))
            .order(egui::Order::Middle)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .fixed_pos(toolbar_anchor)
            .show(ui.ctx(), |ui| {
                glass_frame()
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        if quality_map
                            && let Some(map) = snap.overlap_maps.iter().find(|m| Some(m.node) == snap.active_node)
                        {
                            ui.set_width((rect.width() - 36.).clamp(170., 660.));
                            ui.horizontal_wrapped(|ui| {
                                ui.small(format!("#{} · Δ {:.3} mm", map.source.0, map.tolerance_mm));
                                for (i, label) in [
                                    shading.prefs.text("Einzeln", "Single"),
                                    shading.prefs.text("Einig", "Agree"),
                                    shading.prefs.text("Bevorzugt", "Preferred"),
                                    shading.prefs.text("Konfliktrand", "Conflict rim"),
                                ].into_iter().enumerate() {
                                    let [r, g, b] = scan_api::OverlapMap::color(i as u8);
                                    ui.colored_label(egui::Color32::from_rgb(r,g,b), format!("● {label}"));
                                }
                            }).response.on_hover_text(format!("{}: {} / {} / {}",
                                shading.prefs.text("Rasterpunkte: einig / bevorzugt / ungeklärt", "Voxels: agree / preferred / unresolved"),
                                map.counts[0], map.counts[1], map.counts[2]));
                            self.seam = overlap::controls(ui, snap, map, shading.prefs, commands);
                        }
                        // Row 1 (non-Scan views only): Selection Tools
                        if show_selection_tools && !self.whole_cloud_tool && (!quality_map || rect.width() >= 700.) {
                            if snap.selection_tool == SelectionTool::ConnectedBody {
                                ui.set_width((rect.width() - 36.).clamp(170., 660.));
                            }
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                let cur = snap.selection_tool;
                                if icon_toggle_button(
                                    ui,
                                    Icon::BoxSelect,
                                    "Box",
                                    cur == SelectionTool::Box,
                                    STATUS_RED,
                                )
                                .on_hover_text("Box selection (hold Shift to deselect)")
                                .clicked()
                                {
                                    let next = if cur == SelectionTool::Box {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Box
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                if icon_toggle_button(
                                    ui,
                                    Icon::LassoSelect,
                                    "Lasso",
                                    cur == SelectionTool::Lasso,
                                    STATUS_RED,
                                )
                                .on_hover_text("Freehand lasso selection (hold Shift to deselect)")
                                .clicked()
                                {
                                    let next = if cur == SelectionTool::Lasso {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Lasso
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                let body = cur == SelectionTool::ConnectedBody;
                                let tr = |de, en| shading.prefs.text(de, en);
                                if icon_toggle_button(ui, Icon::BodySelect, tr("Körper", "Body"), body, STATUS_RED)
                                    .on_hover_text(tr("Körper anklicken · Umschalt zum Abwählen", "Click a body · Shift to deselect"))
                                    .clicked()
                                {
                                    let next = if body { SelectionTool::None } else { SelectionTool::ConnectedBody };
                                    commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                let is_brush = matches!(cur, SelectionTool::Brush { .. });
                                if icon_toggle_button(
                                    ui,
                                    Icon::BrushSelect,
                                    "Brush",
                                    is_brush,
                                    STATUS_RED,
                                )
                                .on_hover_text("Paint selection brush")
                                .clicked()
                                {
                                    let next = if is_brush {
                                        SelectionTool::None
                                    } else {
                                        SelectionTool::Brush {
                                            radius_px: self.brush_radius_px,
                                        }
                                    };
                                    commands
                                        .push(UiCommand::Scene(SceneCmd::SetSelectionTool(next)));
                                }
                                if is_brush
                                    && ui
                                        .add(
                                            egui::DragValue::new(&mut self.brush_radius_px)
                                                .range(6.0..=90.0)
                                                .speed(0.5)
                                                .suffix(" px"),
                                        )
                                        .changed()
                                {
                                    commands.push(UiCommand::Scene(SceneCmd::SetSelectionTool(
                                        SelectionTool::Brush {
                                            radius_px: self.brush_radius_px,
                                        },
                                    )));
                                }

                                ui.separator();
                                if body {
                                    ui.small(tr("Max. Abstand", "Max. gap"));
                                    ui.add(egui::DragValue::new(&mut self.body_gap_mm)
                                        .range(0.001..=1000.0).speed(0.01).suffix(" mm"))
                                        .on_hover_text(tr("3D-Abstand zwischen Nachbarn. Größere Werte können getrennte Teile verbinden.",
                                            "3D distance between neighbors. Larger values may connect separate parts."));
                                }
                                let mode_lbl = if self.selection_additive {
                                    tr("+ Dazu", "+ Add")
                                } else {
                                    tr("Neu", "New")
                                };
                                let mode_tip = if self.selection_additive {
                                    "Additive selection: each stroke adds to existing selection (hold Shift to deselect)"
                                } else {
                                    "Replace selection: each stroke starts a new selection (hold Shift to deselect)"
                                };
                                if ui
                                    .selectable_label(
                                        self.selection_additive,
                                        RichText::new(mode_lbl).size(11.5),
                                    )
                                    .on_hover_text(mode_tip)
                                    .clicked()
                                {
                                    self.selection_additive = !self.selection_additive;
                                }

                                ui.separator();
                                if ui
                                    .add_enabled(
                                        active_cloud_id.is_some(),
                                        egui::Button::new(RichText::new(tr("Umkehren", "Invert")).size(11.5)),
                                    )
                                    .clicked()
                                    && let Some(target) = active_cloud_id
                                {
                                    commands.push(UiCommand::Edit(EditCmd::InvertSelection {
                                        target,
                                    }));
                                }
                                if ui
                                    .add_enabled(
                                        selected_count > 0,
                                        egui::Button::new(RichText::new(tr("Aufheben", "Clear")).size(11.5)),
                                    )
                                    .clicked()
                                    && let Some(target) = active_cloud_id
                                {
                                    commands.push(UiCommand::Edit(EditCmd::ClearSelection {
                                        target,
                                    }));
                                }
                                if ui
                                    .add_enabled(
                                        selected_count > 0,
                                        egui::Button::new(
                                            RichText::new(format!(
                                                "{} ({})…",
                                                if self.german { "Löschen" } else { "Delete" },
                                                format_count(selected_count)
                                            ))
                                            .size(11.5)
                                            .strong()
                                            .color(if selected_count > 0 {
                                                STATUS_RED
                                            } else {
                                                TEXT_MUTED
                                            }),
                                        ),
                                    )
                                    .on_hover_text(if self.german { "Ausgewählte Punkte löschen – im Werkzeug bestätigen" } else { "Delete selected points – confirm in the inspector" })
                                    .clicked()
                                {
                                    self.request_delete = true;
                                }
                                ui.separator();
                                ui.add_enabled_ui(snap.can_undo, |ui| {
                                    if icon_toggle_button(
                                        ui,
                                        Icon::Undo,
                                        "Undo",
                                        false,
                                        ACCENT_CYAN,
                                    )
                                    .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), "Undo last edit", &[Action::Undo])); })
                                    .clicked()
                                    {
                                        commands.push(UiCommand::Scene(SceneCmd::Undo));
                                    }
                                });
                                ui.add_enabled_ui(snap.can_redo, |ui| {
                                    if icon_toggle_button(
                                        ui,
                                        Icon::Redo,
                                        "Redo",
                                        false,
                                        ACCENT_CYAN,
                                    )
                                    .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), "Redo last edit", &[Action::Redo, Action::RedoAlt])); })
                                    .clicked()
                                    {
                                        commands.push(UiCommand::Scene(SceneCmd::Redo));
                                    }
                                });
                            });
                            ui.add_space(4.0);
                        }

                        // Row 2: Shading & View Controls
                        let view_controls = |ui: &mut egui::Ui| {
                            shading.buttons(ui, commands);
                            ui.separator();
                            if icon_toggle_button(ui, Icon::Grid, "", self.show_grid, ACCENT_CYAN)
                                .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), "Toggle Grid", &[Action::Grid])); })
                                .clicked()
                            {
                                self.show_grid = !self.show_grid;
                            }
                            ui.add_enabled_ui(!self.export_preview, |ui| {
                                if icon_toggle_button(ui, Icon::Markers, "", self.show_markers && !self.export_preview, ACCENT_CYAN)
                                    .on_hover_text(if self.german { "3D-Marker ein-/ausblenden" } else { "Toggle 3D markers" })
                                    .on_disabled_hover_text(if self.german { "Keine Marker in der Exportvorschau" } else { "Markers are hidden in the export preview" })
                                    .clicked()
                                {
                                    self.show_markers = !self.show_markers;
                                }
                            });
                            if !show_selection_tools {
                                if icon_toggle_button(
                                    ui,
                                    Icon::LaserLines,
                                    "",
                                    self.show_laser_lines,
                                    ACCENT_CYAN,
                                )
                                .on_hover_text("Toggle Live Laser Lines")
                                .clicked()
                                {
                                    self.show_laser_lines = !self.show_laser_lines;
                                }
                                let follow_label = if self.follow_scan {
                                    "Scanner Cam"
                                } else {
                                    "Free Cam"
                                };
                                let follow_tip = if self.follow_scan {
                                    "Attached to scanner camera — click to detach (or orbit/pan/zoom)"
                                } else {
                                    "Detached free camera — click to attach to scanner camera"
                                };
                                if icon_toggle_button(
                                    ui,
                                    Icon::Follow,
                                    follow_label,
                                    self.follow_scan,
                                    ACCENT_CYAN,
                                )
                                .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), follow_tip, &[Action::Follow])); })
                                .clicked()
                                {
                                    self.follow_scan = !self.follow_scan;
                                }
                                if self.follow_scan {
                                    let roll_lbl = if self.scanner_cam_roll_quarters == 0 {
                                        "↻".to_string()
                                    } else {
                                        format!("↻{}°", u16::from(self.scanner_cam_roll_quarters) * 90)
                                    };
                                    if ui
                                        .selectable_label(
                                            self.scanner_cam_roll_quarters != 0,
                                            RichText::new(roll_lbl).size(11.0),
                                        )
                                        .on_hover_text("Roll Scanner Cam view 90° clockwise (0°/90°/180°/270°)")
                                        .clicked()
                                    {
                                        self.scanner_cam_roll_quarters =
                                            (self.scanner_cam_roll_quarters + 1) % 4;
                                    }
                                }
                                ui.separator();
                            }
                            if icon_toggle_button(ui, Icon::Focus, "Fit", false, ACCENT_CYAN)
                                .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), "Frame Active Node", &[Action::Fit])); })
                                .clicked()
                                && let Some(id) = snap.active_node
                            {
                                self.fit_node(snap, id);
                            }
                            if ui
                                .small_button(RichText::new("Reset").size(11.0))
                                .on_hover_ui(|ui| { ui.label(hint(ui.ctx(), "Reset Camera", &[Action::Reset])); })
                                .clicked()
                            {
                                self.reset_camera(snap);
                            }
                            if let Some(r) = &mut self.main_pane.renderer {
                                ui.add(
                                    egui::DragValue::new(&mut r.point_size_px)
                                        .range(1.5..=8.0)
                                        .speed(0.1)
                                        .prefix("Pt "),
                                );
                            }
                        };
                        if quality_map {
                            ui.horizontal_wrapped(view_controls);
                        } else {
                            ui.horizontal(view_controls);
                        }
                    });
            });
    }
}
