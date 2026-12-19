//! Floating glass bottom-center viewport toolbar (Selection tools, Shading modes, View toggles).

use egui::{Pos2, Rect, RichText};
use scan_api::{
    AppStateSnapshot, EditCmd, SceneCmd, SceneNodeId, SelectionTool, ShadingMode, UiCommand,
};

use super::ViewportWidget;
use crate::icons::Icon;
use crate::theme::{ACCENT_CYAN, STATUS_RED, TEXT_MUTED};
use crate::ui_kit::{format_count, glass_frame, icon_toggle_button};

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
    ) {
        let toolbar_anchor = Pos2::new(rect.center().x, rect.bottom() - 14.0);
        egui::Area::new(egui::Id::unique("floating_viewport_controls"))
            .order(egui::Order::Middle)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .fixed_pos(toolbar_anchor)
            .show(ui.ctx(), |ui| {
                glass_frame()
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        // Row 1 (non-Scan views only): Selection Tools
                        if show_selection_tools {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 5.0;
                                let cur = snap.selection_tool;
                                if icon_toggle_button(
                                    ui,
                                    Icon::BoxSelect,
                                    "Box",
                                    cur == SelectionTool::Box,
                                    STATUS_RED,
                                )
                                .on_hover_text("Box selection (hold Shift to add)")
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
                                .on_hover_text("Freehand lasso selection (hold Shift to add)")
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
                                let mode_lbl = if self.selection_additive {
                                    "+ Add"
                                } else {
                                    "New"
                                };
                                let mode_tip = if self.selection_additive {
                                    "Additive selection: each stroke adds to existing selection (hold Ctrl to deselect)"
                                } else {
                                    "Replace selection: each stroke starts a new selection (hold Shift to add, Ctrl to deselect)"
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
                                        egui::Button::new(RichText::new("Invert").size(11.5)),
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
                                        egui::Button::new(RichText::new("Clear").size(11.5)),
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
                                                "Delete ({})",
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
                                    .clicked()
                                {
                                    commands.push(UiCommand::Edit(EditCmd::DeleteSelectedPoints));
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
                                    .on_hover_text("Undo last edit (Ctrl+Z)")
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
                                    .on_hover_text("Redo last edit (Ctrl+Shift+Z / Ctrl+Y)")
                                    .clicked()
                                    {
                                        commands.push(UiCommand::Scene(SceneCmd::Redo));
                                    }
                                });
                            });
                            ui.add_space(4.0);
                        }

                        // Row 2: Shading & View Controls
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 4.0;
                            let effective_shading = if show_selection_tools
                                && snap.shading_mode == ShadingMode::ScanQuality
                            {
                                ShadingMode::Solid
                            } else {
                                snap.shading_mode
                            };
                            let modes: &[(ShadingMode, &str)] = if show_selection_tools {
                                &[
                                    (ShadingMode::Solid, "Solid"),
                                    (ShadingMode::Wireframe, "Wire"),
                                    (ShadingMode::VertexColor, "Color"),
                                    (ShadingMode::Textured, "UV"),
                                    (ShadingMode::Matcap, "Matcap"),
                                ]
                            } else {
                                &[
                                    (ShadingMode::ScanQuality, "Quality"),
                                    (ShadingMode::Solid, "Solid"),
                                    (ShadingMode::Wireframe, "Wire"),
                                    (ShadingMode::VertexColor, "Color"),
                                    (ShadingMode::Textured, "UV"),
                                    (ShadingMode::Matcap, "Matcap"),
                                ]
                            };
                            for &(mode, label) in modes {
                                if ui
                                    .selectable_label(
                                        effective_shading == mode,
                                        RichText::new(label).size(11.5),
                                    )
                                    .clicked()
                                {
                                    commands.push(UiCommand::Scene(SceneCmd::SetShadingMode(mode)));
                                }
                            }
                            ui.separator();
                            if icon_toggle_button(ui, Icon::Grid, "", self.show_grid, ACCENT_CYAN)
                                .on_hover_text("Toggle Grid (G)")
                                .clicked()
                            {
                                self.show_grid = !self.show_grid;
                            }
                            if icon_toggle_button(
                                ui,
                                Icon::Markers,
                                "",
                                self.show_markers,
                                ACCENT_CYAN,
                            )
                            .on_hover_text("Toggle 3D Markers")
                            .clicked()
                            {
                                self.show_markers = !self.show_markers;
                            }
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
                                "Attached to scanner camera — click or press C to detach (or orbit/pan/zoom)"
                            } else {
                                "Detached free camera — click or press C to attach to scanner camera"
                            };
                            if icon_toggle_button(
                                ui,
                                Icon::Follow,
                                follow_label,
                                self.follow_scan,
                                ACCENT_CYAN,
                            )
                            .on_hover_text(follow_tip)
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
                            if icon_toggle_button(ui, Icon::Focus, "Fit", false, ACCENT_CYAN)
                                .on_hover_text("Frame Active Node (F)")
                                .clicked()
                                && let Some(id) = snap.active_node
                            {
                                self.fit_node(snap, id);
                            }
                            if ui
                                .small_button(RichText::new("Reset").size(11.0))
                                .on_hover_text("Reset Camera (R)")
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
                        });
                    });
            });
    }
}
