//! Floor Removal tool: Auto RANSAC plane removal + 3-Point Plane via cursor or clickable 3D markers.

use egui::RichText;
use scan_api::{EditCmd, SceneNodeId, UiCommand};

use crate::interaction::{PickedPoint, SinglePickMode};
use crate::panels::PanelCtx;
use crate::theme::{ACCENT_CYAN, STATUS_GREEN, TEXT_MUTED};
use crate::ui_kit::{card, labeled_slider, primary_button, secondary_button, section_title};

pub struct FloorRemovalTool {
    floor_distance_mm: f32,
    floor_remove_below: bool,
}

impl Default for FloorRemovalTool {
    fn default() -> Self {
        Self {
            floor_distance_mm: 2.5,
            floor_remove_below: true,
        }
    }
}

impl FloorRemovalTool {
    pub fn ui(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut PanelCtx<'_>,
        target_id: Option<SceneNodeId>,
    ) {
        card(ui, |ui| {
            section_title(ui, "Floor Removal");
            ui.add_space(4.0);

            labeled_slider(
                ui,
                "Floor Plane Tolerance",
                &mut self.floor_distance_mm,
                0.2..=20.0,
                |v| format!("{v:.1} mm"),
            );
            if primary_button(ui, "Auto Remove Floor (RANSAC)", target_id.is_some()).clicked()
                && let Some(target) = target_id
            {
                ctx.commands.push(UiCommand::Edit(EditCmd::AutoRemoveFloor {
                    target,
                    distance_mm: self.floor_distance_mm,
                }));
            }

            ui.add_space(8.0);
            ui.separator();
            ui.add_space(4.0);

            ui.label(
                RichText::new("3-Point Plane (Click Surface or Markers)")
                    .strong()
                    .size(11.5),
            );
            ui.label(
                RichText::new(
                    "Click 3 points or 3D markers on the floor to define an exact cut plane.",
                )
                .size(10.8)
                .color(TEXT_MUTED),
            );
            ui.add_space(4.0);

            let picking_floor = ctx.interaction.single_pick_mode == SinglePickMode::FloorThreePoint;
            let pick_btn_label = if picking_floor {
                format!(
                    "Picking Floor ({}/3) — Click to Stop",
                    ctx.interaction.floor_pick_points.len()
                )
            } else {
                format!(
                    "Pick 3 Floor Points ({}/3)",
                    ctx.interaction.floor_pick_points.len()
                )
            };
            if ui
                .add_enabled(
                    target_id.is_some(),
                    egui::Button::new(RichText::new(pick_btn_label).size(11.5))
                        .selected(picking_floor)
                        .min_size(egui::vec2(ui.available_width(), 26.0)),
                )
                .clicked()
            {
                ctx.interaction.single_pick_mode = if picking_floor {
                    SinglePickMode::None
                } else {
                    SinglePickMode::FloorThreePoint
                };
            }

            if !ctx.interaction.floor_pick_points.is_empty() {
                ui.add_space(4.0);
                for (i, pt) in ctx.interaction.floor_pick_points.iter().enumerate() {
                    let src = match pt.marker_index {
                        Some(mi) => format!("Marker #{}", mi + 1),
                        None => "Surface".into(),
                    };
                    ui.label(
                        RichText::new(format!(
                            "F{} ({src}): ({:.1}, {:.1}, {:.1}) mm",
                            i + 1,
                            pt.pos_mm[0],
                            pt.pos_mm[1],
                            pt.pos_mm[2]
                        ))
                        .monospace()
                        .size(10.2)
                        .color(ACCENT_CYAN),
                    );
                }
            }

            ui.add_space(4.0);
            ui.checkbox(
                &mut self.floor_remove_below,
                "Remove plane & everything below (+Up arrow kept)",
            );

            let plane_opt = compute_floor_plane(
                &ctx.interaction.floor_pick_points,
                ctx.interaction.floor_flip_normal,
            );
            ui.columns(2, |cols| {
                if secondary_button(&mut cols[0], "Flip Side", plane_opt.is_some()).clicked() {
                    ctx.interaction.floor_flip_normal = !ctx.interaction.floor_flip_normal;
                }
                if secondary_button(
                    &mut cols[1],
                    "Clear Points",
                    !ctx.interaction.floor_pick_points.is_empty(),
                )
                .clicked()
                {
                    ctx.interaction.floor_pick_points.clear();
                }
            });
            ui.add_space(4.0);
            let can_cut = target_id.is_some() && plane_opt.is_some();
            if primary_button(ui, "Cut 3-Point Floor Plane", can_cut).clicked()
                && let (Some(target), Some((normal, d))) = (target_id, plane_opt)
            {
                ctx.commands
                    .push(UiCommand::Edit(EditCmd::RemoveFloorPlane {
                        target,
                        plane_normal: normal,
                        plane_d: d,
                        distance_mm: self.floor_distance_mm,
                        remove_below: self.floor_remove_below,
                    }));
                ctx.interaction.floor_pick_points.clear();
                ctx.interaction.single_pick_mode = SinglePickMode::None;
            }
            if ctx.interaction.floor_pick_points.len() == 3 && plane_opt.is_some() {
                ui.label(
                    RichText::new("Green +Up arrow shows the kept object side.")
                        .size(10.2)
                        .color(STATUS_GREEN),
                );
            }
        });
    }
}

fn compute_floor_plane(points: &[PickedPoint], flip: bool) -> Option<([f32; 3], f32)> {
    if points.len() != 3 {
        return None;
    }
    let p0 = points[0].pos_mm;
    let p1 = points[1].pos_mm;
    let p2 = points[2].pos_mm;
    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let cr = [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ];
    let len = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
    if len < 1e-4 {
        return None;
    }
    let mut n = [cr[0] / len, cr[1] / len, cr[2] / len];
    if flip {
        n = [-n[0], -n[1], -n[2]];
    }
    let d = -(n[0] * p0[0] + n[1] * p0[1] + n[2] * p0[2]);
    Some((n, d))
}
