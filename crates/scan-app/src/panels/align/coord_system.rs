//! Coordinate System Alignment tool:
//! - Auto PCA alignment (X-Y floor plane, Z axis centered)
//! - 3-Point Base Plane -> X-Y alignment via clickable points or 3D markers
//! - Quick 90° / 180° turns and fine Rotate/Translate sliders with live 3D viewport preview

use super::{Tool, Value, json, text};
use crate::interaction::{PickedPoint, SinglePickMode};
use crate::panels::PanelCtx;
use crate::ui_kit::{labeled_slider, secondary_button};
use scan_api::{AppStateSnapshot, CoordAlignAction, EditCmd, SceneNode, SceneNodeKind, UiCommand};

const MODES: [(&str, &str, &str); 4] = [
    ("pca", "Automatisch ausrichten (PCA)", "Auto-align (PCA)"),
    ("floor", "Auf X-Y-Ebene setzen", "Place on X-Y plane"),
    ("axis", "Auf Z-Achse zentrieren", "Center on Z axis"),
    ("origin", "Im Ursprung zentrieren", "Center at origin"),
];

pub struct CoordSystemTool {
    mode: &'static str,
    place_on_xy: bool,
    center_xy: bool,
    base_center: bool,
    flip_up: bool,
    rot_deg: [f32; 3],
    translate_mm: [f32; 3],
}

impl Default for CoordSystemTool {
    fn default() -> Self {
        Self {
            mode: "pca",
            place_on_xy: true,
            center_xy: true,
            base_center: true,
            flip_up: false,
            rot_deg: [0.; 3],
            translate_mm: [0.; 3],
        }
    }
}

fn target(snap: &AppStateSnapshot) -> Option<&SceneNode> {
    let id = snap.active_node?;
    snap.scene.iter().find(|n| {
        n.id == id
            && !n.locked
            && matches!(
                n.kind,
                SceneNodeKind::PointCloud | SceneNodeKind::Mesh | SceneNodeKind::CadReference
            )
    })
}

fn base_points(picks: &[PickedPoint]) -> Option<[[f32; 3]; 3]> {
    let [a, b, c] = picks else { return None };
    let points = [a.pos_mm, b.pos_mm, c.pos_mm];
    if !points.iter().flatten().all(|v| v.is_finite()) {
        return None;
    }
    // Use the backend's own degeneracy threshold without copying the target cloud.
    let [p, q, r] = points.map(|p| p.map(f64::from));
    scan_slam::metrology::align_plane_to_xy(&[], p, q, r, false, false)?;
    Some(points)
}

fn triple(v: &Value, max: f64) -> Option<[f32; 3]> {
    let [a, b, c] = v.as_array()?.as_slice() else {
        return None;
    };
    let values = [a.as_f64()?, b.as_f64()?, c.as_f64()?];
    values
        .iter()
        .all(|x| x.abs() <= max)
        .then(|| values.map(|x| x as f32))
}

impl CoordSystemTool {
    // Preset keys predate Z-up; they store floor/centering toggles, not replay actions.
    pub(super) fn parameters(&self, tool: Tool) -> Value {
        match tool {
            Tool::Coordinates => {
                json!({"mode":self.mode,"place_on_xz":self.place_on_xy,"center_xz":self.center_xy})
            }
            Tool::Base => json!({"flip_up":self.flip_up,"center_xz":self.base_center}),
            Tool::Transform => json!({"rot_deg":self.rot_deg,"translate_mm":self.translate_mm}),
            _ => json!({}),
        }
    }
    pub(super) fn restore(&mut self, tool: Tool, v: &Value, len: usize) -> bool {
        match (tool, len) {
            (Tool::Coordinates, 3) => {
                let Some(&(mode, _, _)) = MODES.iter().find(|m| v["mode"] == m.0) else {
                    return false;
                };
                let (Some(place), Some(center)) =
                    (v["place_on_xz"].as_bool(), v["center_xz"].as_bool())
                else {
                    return false;
                };
                self.mode = mode;
                self.place_on_xy = place;
                self.center_xy = center;
            }
            (Tool::Base, 2) => {
                let (Some(flip), Some(center)) = (v["flip_up"].as_bool(), v["center_xz"].as_bool())
                else {
                    return false;
                };
                self.flip_up = flip;
                self.base_center = center;
            }
            (Tool::Transform, 2) => {
                let (Some(rot), Some(translate)) = (
                    triple(&v["rot_deg"], 180.),
                    triple(&v["translate_mm"], 250.),
                ) else {
                    return false;
                };
                self.rot_deg = rot;
                self.translate_mm = translate;
            }
            _ => return false,
        }
        true
    }

    fn has_delta(&self) -> bool {
        self.rot_deg
            .iter()
            .chain(&self.translate_mm)
            .any(|x| x.abs() > 1e-3)
    }

    pub(super) fn apply(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) -> bool {
        let Some(node) = target(ctx.snap) else {
            return false;
        };
        let target = node.id;
        let action = match tool {
            Tool::Coordinates => match self.mode {
                "pca" if node.vertex_count >= 3 => CoordAlignAction::AutoPcaXy {
                    place_on_xy: self.place_on_xy,
                    center_xy: self.center_xy,
                },
                "floor" => CoordAlignAction::PlaceOnXyPlane,
                "axis" => CoordAlignAction::CenterOnZAxis,
                "origin" => CoordAlignAction::CenterOrigin,
                _ => return false,
            },
            Tool::Base => {
                let Some(points) = base_points(&ctx.interaction.coord_pick_points) else {
                    return false;
                };
                CoordAlignAction::PlaneToXy {
                    points,
                    flip_up: self.flip_up,
                    center_xy: self.base_center,
                }
            }
            Tool::Transform if self.has_delta() => CoordAlignAction::Transform {
                rot_deg: self.rot_deg,
                translate_mm: self.translate_mm,
            },
            _ => return false,
        };
        ctx.commands
            .push(UiCommand::Edit(EditCmd::AlignToCoordSystem {
                target,
                action,
            }));
        if tool == Tool::Transform {
            self.reset_preview(ctx);
        } else {
            *ctx.fit_node = Some(target);
        }
        if tool == Tool::Base {
            ctx.interaction.coord_pick_points.clear();
            ctx.interaction.single_pick_mode = SinglePickMode::None;
        }
        true
    }

    pub(super) fn cancel(&mut self, ctx: &mut PanelCtx<'_>, tool: Tool) {
        ctx.interaction.force_grid = false;
        if tool == Tool::Transform {
            self.reset_preview(ctx);
        }
        if tool == Tool::Base {
            ctx.interaction.coord_pick_points.clear();
            ctx.interaction.coord_flip_up = false;
            if ctx.interaction.single_pick_mode == SinglePickMode::CoordThreePoint {
                ctx.interaction.single_pick_mode = SinglePickMode::None;
            }
        }
    }

    pub(super) fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, tool: Tool, de: bool) {
        let tr = text(de);
        ctx.interaction.force_grid = true;
        ctx.interaction.split_align.active = false;
        match tool {
            Tool::Coordinates => {
                for (mode, german, english) in MODES {
                    ui.radio_value(&mut self.mode, mode, tr(german, english));
                }
                if self.mode == "pca" {
                    ui.separator();
                    ui.checkbox(
                        &mut self.place_on_xy,
                        tr(
                            "Unterseite auf X-Y-Ebene (Z = 0)",
                            "Place bottom on X-Y plane (Z = 0)",
                        ),
                    );
                    ui.checkbox(
                        &mut self.center_xy,
                        tr("Um Z-Achse zentrieren", "Center on Z axis"),
                    );
                }
            }
            Tool::Base => {
                ui.label(tr(
                    "Drei Punkte oder Marker auf der Unterseite wählen. P1 → P2 legt +X fest, die Normale zeigt in Richtung +Z.",
                    "Pick three points or markers on the bottom face. P1 → P2 sets +X; the normal faces toward +Z.",
                ));
                let state = &mut ctx.interaction;
                let picking = state.single_pick_mode == SinglePickMode::CoordThreePoint;
                let label = if picking {
                    tr("Auswahl anhalten", "Pause picking")
                } else {
                    tr("Punkte wählen", "Pick points")
                };
                let count = state.coord_pick_points.len();
                if ui.button(format!("{label} ({count}/3)")).clicked() {
                    state.single_pick_mode = if picking {
                        SinglePickMode::None
                    } else {
                        SinglePickMode::CoordThreePoint
                    };
                }
                if secondary_button(ui, tr("Punkte löschen", "Clear points"), count > 0).clicked()
                {
                    state.coord_pick_points.clear();
                }
                if state.coord_pick_points.len() == 3
                    && base_points(&state.coord_pick_points).is_none()
                {
                    ui.label(tr(
                        "Die Punkte dürfen nicht auf einer Geraden liegen.",
                        "Pick three non-collinear points.",
                    ));
                }
                ui.checkbox(
                    &mut self.flip_up,
                    tr("Ober- und Unterseite tauschen", "Flip up/down"),
                );
                state.coord_flip_up = self.flip_up;
                ui.checkbox(
                    &mut self.base_center,
                    tr("Um Z-Achse zentrieren", "Center on Z axis"),
                );
            }
            Tool::Transform => self.transform_ui(ui, ctx, de),
            _ => {}
        }
    }

    fn transform_ui(&mut self, ui: &mut egui::Ui, ctx: &mut PanelCtx<'_>, de: bool) {
        let tr = text(de);
        ui.small(tr(
            "+X rechts · +Y nach hinten · +Z oben",
            "+X right · +Y away · +Z up",
        ));
        ui.label(tr("Drehung (Live-Vorschau)", "Rotation (live preview)"));
        ui.horizontal_wrapped(|ui| {
            for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                for angle in [-90, 90] {
                    if ui.small_button(format!("{axis}{angle:+}°")).clicked() {
                        let a = self.rot_deg[i] + angle as f32;
                        self.rot_deg[i] = if a.abs() > 180. {
                            a - 360. * a.signum()
                        } else {
                            a
                        };
                    }
                }
            }
            if ui.small_button("X 180°").clicked() {
                self.rot_deg[0] = 180.;
            }
        });
        for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
            labeled_slider(ui, axis, &mut self.rot_deg[i], -180.0..=180.0, |v| {
                format!("{v:+.1}°")
            });
        }
        ui.label(tr("Verschiebung", "Translation"));
        for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
            labeled_slider(ui, axis, &mut self.translate_mm[i], -250.0..=250.0, |v| {
                format!("{v:+.1} mm")
            });
        }
        if secondary_button(ui, tr("Zurücksetzen", "Reset"), self.has_delta()).clicked() {
            self.reset_preview(ctx);
        }
        ctx.interaction.preview_transform =
            target(ctx.snap).filter(|_| self.has_delta()).map(|node| {
                let [lo, hi] = node.bounds_mm;
                let pivot = std::array::from_fn(|i| 0.5 * (lo[i] + hi[i]));
                (
                    node.id,
                    euler_deg_and_translation_mat4(self.rot_deg, self.translate_mm, pivot),
                )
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
