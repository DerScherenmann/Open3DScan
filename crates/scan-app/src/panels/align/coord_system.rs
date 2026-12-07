//! Coordinate System Alignment tool:
//! - Auto PCA alignment (X-Z floor plane, Y axis centered)
//! - 3-Point Base Plane -> X-Z alignment via clickable points or 3D markers
//! - Quick 90° / 180° turns and fine Rotate/Translate sliders with live 3D viewport preview

use egui::RichText;
use scan_api::{CoordAlignAction, EditCmd, SceneNodeKind, UiCommand};

use crate::interaction::SinglePickMode;
use crate::panels::PanelCtx;
use crate::theme::TEXT_MUTED;
use crate::ui_kit::{
    card, labeled_slider, primary_button, secondary_button, section_title, target_badge,
};

pub struct CoordSystemTool {
    place_on_xz: bool,
    center_xz: bool,
    rot_deg: [f32; 3],
    translate_mm: [f32; 3],
}

impl Default for CoordSystemTool {
    fn default() -> Self {
        Self {
            place_on_xz: true,
            center_xz: true,
            rot_deg: [0.0; 3],
            translate_mm: [0.0; 3],
        }
    }
}

impl CoordSystemTool {
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>) {
        ctx.interaction.force_grid = true;
        ctx.interaction.split_align.active = false;

        let active_node = ctx.snap.active_node.and_then(|id| {
            ctx.snap.scene.iter().find(|n| {
                n.id == id
                    && matches!(
                        n.kind,
                        SceneNodeKind::PointCloud
                            | SceneNodeKind::Mesh
                            | SceneNodeKind::CadReference
                    )
            })
        });
        let target_id = active_node.map(|n| n.id);

        target_badge(
            ui,
            "Target Scan / Mesh",
            active_node.map(|n| n.name.as_str()),
        );
        ui.add_space(8.0);

        // Card 1: Auto Align & Quick CAD Positioning
        card(ui, |ui| {
            section_title(ui, "Auto CAD Coordinate Alignment");
            ui.label(
                RichText::new("Align object to world X-Z floor plane with Y axis centered so it imports ready for CAD.")
                    .size(10.8)
                    .color(TEXT_MUTED),
            );
            ui.add_space(4.0);
            ui.checkbox(&mut self.place_on_xz, "Place bottom on X-Z plane (Y = 0)");
            ui.checkbox(
                &mut self.center_xz,
                "Center Y axis in middle (X = 0, Z = 0)",
            );
            ui.add_space(4.0);

            if primary_button(ui, "Auto Align to Coordinate System", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                        target,
                        action: CoordAlignAction::AutoPca {
                            place_on_xz: self.place_on_xz,
                            center_xz: self.center_xz,
                        },
                    }));
                self.reset_preview(ctx);
                *ctx.fit_node = Some(target);
            }

            ui.add_space(6.0);
            ui.columns(2, |cols| {
                if secondary_button(&mut cols[0], "Sit on X-Z (Y=0)", target_id.is_some()).clicked()
                    && let Some(target) = target_id
                {
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                            target,
                            action: CoordAlignAction::PlaceOnXzPlane,
                        }));
                    self.reset_preview(ctx);
                }
                if secondary_button(&mut cols[1], "Center Y-Axis", target_id.is_some()).clicked()
                    && let Some(target) = target_id
                {
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                            target,
                            action: CoordAlignAction::CenterOnYAxis,
                        }));
                    self.reset_preview(ctx);
                }
            });
            ui.add_space(4.0);
            ui.columns(2, |cols| {
                if secondary_button(&mut cols[0], "Center Origin", target_id.is_some()).clicked()
                    && let Some(target) = target_id
                {
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                            target,
                            action: CoordAlignAction::CenterOrigin,
                        }));
                    self.reset_preview(ctx);
                }
                if secondary_button(&mut cols[1], "Flip 180° (X)", target_id.is_some()).clicked()
                    && let Some(target) = target_id
                {
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                            target,
                            action: CoordAlignAction::Transform {
                                rot_deg: [180.0, 0.0, 0.0],
                                translate_mm: [0.0; 3],
                            },
                        }));
                    self.reset_preview(ctx);
                }
            });

            ui.add_space(6.0);
            ui.label(RichText::new("Quick 90° Turn").size(10.8).color(TEXT_MUTED));
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                for (label, rot) in [
                    ("X-90", [-90.0, 0.0, 0.0]),
                    ("X+90", [90.0, 0.0, 0.0]),
                    ("Y-90", [0.0, -90.0, 0.0]),
                    ("Y+90", [0.0, 90.0, 0.0]),
                    ("Z-90", [0.0, 0.0, -90.0]),
                    ("Z+90", [0.0, 0.0, 90.0]),
                ] {
                    if ui
                        .add_enabled(
                            target_id.is_some(),
                            egui::Button::new(RichText::new(label).monospace().size(10.2)),
                        )
                        .clicked()
                        && let Some(target) = target_id
                    {
                        ctx.commands
                            .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                                target,
                                action: CoordAlignAction::Transform {
                                    rot_deg: rot,
                                    translate_mm: [0.0; 3],
                                },
                            }));
                        self.reset_preview(ctx);
                    }
                }
            });
        });

        ui.add_space(8.0);

        // Card 2: 3-Point Base Plane -> X-Z Plane
        card(ui, |ui| {
            section_title(ui, "3-Point Base Plane -> X-Z");
            ui.label(
                RichText::new("Click 3 points or markers on the object's bottom face to set it flat on the X-Z plane.")
                    .size(10.8)
                    .color(TEXT_MUTED),
            );
            ui.add_space(4.0);
            let picking = ctx.interaction.single_pick_mode == SinglePickMode::CoordThreePoint;
            let pick_label = if picking {
                format!(
                    "Picking Base ({}/3) — Click to Stop",
                    ctx.interaction.coord_pick_points.len()
                )
            } else {
                format!(
                    "Pick 3 Base Points / Markers ({}/3)",
                    ctx.interaction.coord_pick_points.len()
                )
            };
            if ui
                .add_enabled(
                    target_id.is_some(),
                    egui::Button::new(RichText::new(pick_label).size(11.5))
                        .selected(picking)
                        .min_size(egui::vec2(ui.available_width(), 26.0)),
                )
                .clicked()
            {
                ctx.interaction.single_pick_mode = if picking {
                    SinglePickMode::None
                } else {
                    SinglePickMode::CoordThreePoint
                };
            }

            let has_three = ctx.interaction.coord_pick_points.len() == 3;
            ui.add_space(4.0);
            ui.columns(2, |cols| {
                if secondary_button(&mut cols[0], "Flip Up/Down", has_three).clicked() {
                    ctx.interaction.coord_flip_up = !ctx.interaction.coord_flip_up;
                }
                if secondary_button(
                    &mut cols[1],
                    "Clear Points",
                    !ctx.interaction.coord_pick_points.is_empty(),
                )
                .clicked()
                {
                    ctx.interaction.coord_pick_points.clear();
                }
            });
            ui.add_space(4.0);
            if primary_button(
                ui,
                "Align Plane to X-Z & Center Y",
                target_id.is_some() && has_three,
            )
            .clicked()
                && let Some(target) = target_id
                && has_three
            {
                let pts = [
                    ctx.interaction.coord_pick_points[0].pos_mm,
                    ctx.interaction.coord_pick_points[1].pos_mm,
                    ctx.interaction.coord_pick_points[2].pos_mm,
                ];
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                        target,
                        action: CoordAlignAction::PlaneToXz {
                            points: pts,
                            flip_up: ctx.interaction.coord_flip_up,
                            center_xz: self.center_xz,
                        },
                    }));
                ctx.interaction.coord_pick_points.clear();
                ctx.interaction.single_pick_mode = SinglePickMode::None;
                self.reset_preview(ctx);
                *ctx.fit_node = Some(target);
            }
        });

        ui.add_space(8.0);

        // Card 3: Fine Rotation & Translation with Live 3D Preview
        card(ui, |ui| {
            section_title(ui, "Fine Rotate & Move (Live Preview)");
            ui.add_space(4.0);
            for (axis, idx) in [("Rot X", 0), ("Rot Y", 1), ("Rot Z", 2)] {
                labeled_slider(ui, axis, &mut self.rot_deg[idx], -180.0..=180.0, |v| {
                    format!("{v:+.1}°")
                });
            }
            ui.add_space(4.0);
            for (axis, idx) in [("Move X", 0), ("Move Y", 1), ("Move Z", 2)] {
                labeled_slider(ui, axis, &mut self.translate_mm[idx], -250.0..=250.0, |v| {
                    format!("{v:+.1} mm")
                });
            }

            let has_delta = self.rot_deg.iter().any(|v| v.abs() > 1e-3)
                || self.translate_mm.iter().any(|v| v.abs() > 1e-3);

            if has_delta && let Some(node) = active_node {
                let b = node.bounds_mm;
                let pivot = [
                    0.5 * (b[0][0] + b[1][0]),
                    0.5 * (b[0][1] + b[1][1]),
                    0.5 * (b[0][2] + b[1][2]),
                ];
                ctx.interaction.preview_transform = Some((
                    node.id,
                    euler_deg_and_translation_mat4(self.rot_deg, self.translate_mm, pivot),
                ));
            } else {
                ctx.interaction.preview_transform = None;
            }

            ui.add_space(6.0);
            ui.columns(2, |cols| {
                if primary_button(&mut cols[0], "Apply", target_id.is_some() && has_delta).clicked()
                    && let Some(target) = target_id
                {
                    ctx.commands
                        .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                            target,
                            action: CoordAlignAction::Transform {
                                rot_deg: self.rot_deg,
                                translate_mm: self.translate_mm,
                            },
                        }));
                    self.reset_preview(ctx);
                }
                if secondary_button(&mut cols[1], "Reset", has_delta).clicked() {
                    self.reset_preview(ctx);
                }
            });
        });
    }

    fn reset_preview(&mut self, ctx: &mut PanelCtx<'_>) {
        self.rot_deg = [0.0; 3];
        self.translate_mm = [0.0; 3];
        ctx.interaction.preview_transform = None;
    }
}

/// Column-major 4x4 matrix rotating by Euler angles `rot_deg` around `pivot` then translating.
fn euler_deg_and_translation_mat4(
    rot_deg: [f32; 3],
    translate_mm: [f32; 3],
    pivot: [f32; 3],
) -> [[f32; 4]; 4] {
    let (sx, cx) = rot_deg[0].to_radians().sin_cos();
    let (sy, cy) = rot_deg[1].to_radians().sin_cos();
    let (sz, cz) = rot_deg[2].to_radians().sin_cos();

    let r00 = cz * cy;
    let r01 = cz * sy * sx - sz * cx;
    let r02 = cz * sy * cx + sz * sx;

    let r10 = sz * cy;
    let r11 = sz * sy * sx + cz * cx;
    let r12 = sz * sy * cx - cz * sx;

    let r20 = -sy;
    let r21 = cy * sx;
    let r22 = cy * cx;

    let rx_p = r00 * pivot[0] + r01 * pivot[1] + r02 * pivot[2];
    let ry_p = r10 * pivot[0] + r11 * pivot[1] + r12 * pivot[2];
    let rz_p = r20 * pivot[0] + r21 * pivot[1] + r22 * pivot[2];

    let tx = pivot[0] - rx_p + translate_mm[0];
    let ty = pivot[1] - ry_p + translate_mm[1];
    let tz = pivot[2] - rz_p + translate_mm[2];

    [
        [r00, r10, r20, 0.0],
        [r01, r11, r21, 0.0],
        [r02, r12, r22, 0.0],
        [tx, ty, tz, 1.0],
    ]
}
