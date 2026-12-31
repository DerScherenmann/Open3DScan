//! Automatic floor detection or a plane explicitly defined by three viewport picks.
use super::{EditCmd, PanelCtx, SceneNodeId, SinglePickMode, Value, json, number, tr};
use crate::interaction::PickedPoint;
use crate::ui_kit::{fields, secondary_button};

const DISTANCE: std::ops::RangeInclusive<f64> = 0.2..=20.0;

pub(super) struct FloorRemovalTool {
    distance_mm: f64,
    remove_below: bool,
    manual: bool,
}
impl Default for FloorRemovalTool {
    fn default() -> Self {
        Self {
            distance_mm: 2.5,
            remove_below: true,
            manual: false,
        }
    }
}

pub(super) fn clear(ctx: &mut PanelCtx<'_>) {
    let state = &mut ctx.interaction;
    state.floor_pick_points.clear();
    state.floor_flip_normal = false;
    if state.single_pick_mode == SinglePickMode::FloorThreePoint {
        state.single_pick_mode = SinglePickMode::None;
    }
}

impl FloorRemovalTool {
    pub(super) fn parameters(&self) -> Value {
        json!({"distance_mm":self.distance_mm,"remove_below":self.remove_below,"manual":self.manual})
    }

    pub(super) fn restore(&mut self, v: &Value) -> bool {
        let (Some(distance_mm), Some(remove_below), Some(manual)) = (
            number(&v["distance_mm"], DISTANCE),
            v["remove_below"].as_bool(),
            v["manual"].as_bool(),
        ) else {
            return false;
        };
        if !v.as_object().is_some_and(|o| o.len() == 3) {
            return false;
        }
        *self = Self {
            distance_mm,
            remove_below,
            manual,
        };
        true
    }

    pub(super) fn command(&self, ctx: &PanelCtx<'_>, target: SceneNodeId) -> Option<EditCmd> {
        let distance_mm = self.distance_mm as f32;
        if !self.manual {
            return Some(EditCmd::AutoRemoveFloor {
                target,
                distance_mm,
            });
        }
        let (plane_normal, plane_d) = compute_floor_plane(
            &ctx.interaction.floor_pick_points,
            ctx.snap
                .scene
                .iter()
                .find(|node| node.id == target)?
                .floor_up_local(),
            ctx.interaction.floor_flip_normal,
        )?;
        Some(EditCmd::RemoveFloorPlane {
            target,
            plane_normal,
            plane_d,
            distance_mm,
            remove_below: self.remove_below,
        })
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        fields::slider(
            ui,
            tr(de, "Ebenentoleranz", "Plane tolerance"),
            &mut self.distance_mm,
            DISTANCE,
            |v| format!("{v:.1} mm"),
        );
        fields::choice(
            ui,
            &mut self.manual,
            &[
                (false, tr(de, "Automatisch (RANSAC)", "Automatic (RANSAC)")),
                (true, tr(de, "Drei-Punkt-Ebene", "Three-point plane")),
            ],
        );
        if !self.manual {
            clear(ctx);
            ui.small(tr(
                de,
                "Boden: bis 15° zur XY-Ebene, höchstens 5 % der Punkte darunter. Nur das Toleranzband entfernen. Oben: +Z.",
                "Floor: within 15° of XY, at most 5% of points below. Remove only the tolerance band. Up: +Z.",
            ));
            return;
        }
        ui.small(tr(
            de,
            "Drei Bodenpunkte oder Marker wählen. Oben: +Z. Punktkoordinaten sind lokal.",
            "Pick three floor points or markers. Up: +Z. Point coordinates are local.",
        ));
        let state = &mut ctx.interaction;
        let picking = state.single_pick_mode == SinglePickMode::FloorThreePoint;
        let label = if picking {
            tr(de, "Auswahl stoppen", "Stop picking")
        } else {
            tr(de, "Punkte wählen", "Pick points")
        };
        if ui
            .add(
                egui::Button::new(format!("{label} ({}/3)", state.floor_pick_points.len()))
                    .selected(picking),
            )
            .clicked()
        {
            state.single_pick_mode = if picking {
                SinglePickMode::None
            } else {
                SinglePickMode::FloorThreePoint
            };
        }
        for (i, pt) in state.floor_pick_points.iter().enumerate() {
            let src = match pt.marker_index {
                Some(m) => format!("Marker #{}", m + 1),
                None => tr(de, "Oberfläche", "Surface").to_owned(),
            };
            let [x, y, z] = pt.pos_mm;
            ui.small(format!("{} · {src}: {x:.1}, {y:.1}, {z:.1} mm", i + 1));
        }
        fields::toggle(
            ui,
            &mut self.remove_below,
            tr(
                de,
                "Im Bereich auch unter der Ebene entfernen",
                "Also remove points below the plane within the scope",
            ),
        );
        let valid = ctx
            .snap
            .scene
            .iter()
            .find(|node| Some(node.id) == ctx.snap.active_node)
            .and_then(|node| {
                compute_floor_plane(
                    &state.floor_pick_points,
                    node.floor_up_local(),
                    state.floor_flip_normal,
                )
            })
            .is_some();
        if state.floor_pick_points.len() == 3 && !valid {
            fields::validation(
                ui,
                tr(
                    de,
                    "Drei Punkte wählen, die nicht auf einer Geraden liegen.",
                    "Choose three points that are not on a line.",
                ),
            );
        } else if valid && self.remove_below {
            ui.small(tr(
                de,
                "Die Seite mit dem grünen Pfeil bleibt erhalten.",
                "The green arrow points to the side to keep.",
            ));
        }
        if self.remove_below
            && secondary_button(ui, tr(de, "Seite wechseln", "Flip side"), valid).clicked()
        {
            state.floor_flip_normal = !state.floor_flip_normal;
        }
        if secondary_button(
            ui,
            tr(de, "Punkte zurücksetzen", "Clear points"),
            !state.floor_pick_points.is_empty(),
        )
        .clicked()
        {
            clear(ctx);
        }
    }
}

fn compute_floor_plane(
    points: &[PickedPoint],
    up: [f32; 3],
    flip: bool,
) -> Option<([f32; 3], f32)> {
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
    if !len.is_finite() || len < 1e-4 {
        return None;
    }
    let mut n = [cr[0] / len, cr[1] / len, cr[2] / len];
    // Keep the +Z side regardless of click winding. A vertical plane has
    // no upper side, so its initial direction follows the pick order.
    let vertical = n[0] * up[0] + n[1] * up[1] + n[2] * up[2];
    if (vertical < 0.) != flip {
        n = [-n[0], -n[1], -n[2]];
    }
    let d = -(n[0] * p0[0] + n[1] * p0[1] + n[2] * p0[2]);
    d.is_finite().then_some((n, d))
}
