//! Scene Outliner (anchored at top of left sidebar):
//! Clean rows with Eye visibility toggle, colored type badge, formatted point/tri count,
//! and vector Focus / Rename / Delete actions.

use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke, Vec2};
use scan_api::{SceneCmd, SceneNodeId, SceneNodeKind, UiCommand};

use super::PanelCtx;
use crate::icons::Icon;
use crate::theme::{
    ACCENT_ACTIVE_BG, ACCENT_CYAN, BORDER_SUBTLE, STATUS_BLUE, STATUS_GREEN, STATUS_RED,
    STATUS_YELLOW, TEXT_DISABLED, TEXT_MUTED, TEXT_PRIMARY, WELL_BG,
};
use crate::ui_kit::{card, format_count, icon_button, section_title};

#[derive(Default)]
pub struct SceneTreePanel {
    renaming: Option<(SceneNodeId, String)>,
}

impl SceneTreePanel {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        card(ui, |ui| {
            ui.horizontal(|ui| {
                section_title(ui, "Scene Outliner");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    Frame::new()
                        .fill(WELL_BG)
                        .stroke(Stroke::new(1.0, BORDER_SUBTLE))
                        .corner_radius(CornerRadius::same(10))
                        .inner_margin(Margin::symmetric(7, 1))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(format!("{}", ctx.snap.scene.len()))
                                    .monospace()
                                    .size(10.5)
                                    .color(TEXT_MUTED),
                            );
                        });
                });
            });

            if ctx.snap.scene.is_empty() {
                ui.add_space(4.0);
                ui.label(
                    RichText::new("No scans yet. Arm the scanner or open a project.")
                        .size(11.5)
                        .color(TEXT_MUTED),
                );
                return;
            }

            ui.add_space(4.0);
            egui::ScrollArea::vertical()
                .id_salt("scene_tree_scroll")
                .max_height(172.0)
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 3.0;
                    for node in &ctx.snap.scene {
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
                                            "Hide in viewport"
                                        } else {
                                            "Show in viewport"
                                        },
                                    )
                                    .clicked()
                                    {
                                        ctx.commands.push(UiCommand::Scene(
                                            SceneCmd::SetNodeVisible(node.id, !node.visible),
                                        ));
                                    }

                                    // Compact colored kind pill
                                    let (badge, badge_col) = match node.kind {
                                        SceneNodeKind::PointCloud => ("PTS", ACCENT_CYAN),
                                        SceneNodeKind::Mesh => ("MSH", STATUS_GREEN),
                                        SceneNodeKind::CadReference => ("CAD", STATUS_BLUE),
                                        SceneNodeKind::FittedPrimitive => ("PRM", STATUS_YELLOW),
                                        SceneNodeKind::CrossSection => ("2D", STATUS_YELLOW),
                                    };
                                    Frame::new()
                                        .fill(Color32::from_rgba_unmultiplied(
                                            badge_col.r(),
                                            badge_col.g(),
                                            badge_col.b(),
                                            28,
                                        ))
                                        .corner_radius(CornerRadius::same(3))
                                        .inner_margin(Margin::symmetric(4, 1))
                                        .show(ui, |ui| {
                                            ui.label(
                                                RichText::new(badge)
                                                    .monospace()
                                                    .size(9.5)
                                                    .strong()
                                                    .color(badge_col),
                                            );
                                        });

                                    // Name or inline rename input
                                    if let Some((rid, buf)) = &mut self.renaming
                                        && *rid == node.id
                                    {
                                        let resp = ui.add(
                                            egui::TextEdit::singleline(buf)
                                                .desired_width(110.0),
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
                                        let name_resp = ui
                                            .add(
                                                egui::Label::new(
                                                    RichText::new(&node.name)
                                                        .size(12.0)
                                                        .color(name_col),
                                                )
                                                .truncate()
                                                .sense(egui::Sense::click()),
                                            )
                                            .on_hover_text("Click to select & isolate this scan");
                                        if name_resp.clicked() {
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
                                    }

                                    // Right-aligned action icons + compact count
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            ui.spacing_mut().item_spacing.x = 2.0;
                                            if icon_button(
                                                ui,
                                                Icon::Trash,
                                                STATUS_RED,
                                                "Delete node",
                                            )
                                            .clicked()
                                            {
                                                ctx.commands.push(UiCommand::Scene(
                                                    SceneCmd::DeleteNode(node.id),
                                                ));
                                            }
                                            if icon_button(
                                                ui,
                                                Icon::Rename,
                                                TEXT_MUTED,
                                                "Rename node",
                                            )
                                            .clicked()
                                            {
                                                self.renaming = Some((node.id, node.name.clone()));
                                            }
                                            if icon_button(
                                                ui,
                                                Icon::Focus,
                                                TEXT_MUTED,
                                                "Frame camera on node",
                                            )
                                            .clicked()
                                            {
                                                *ctx.fit_node = Some(node.id);
                                            }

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
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "{} pts · {} tris",
                                    format_count(active.vertex_count),
                                    format_count(active.triangle_count),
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
    }
}
