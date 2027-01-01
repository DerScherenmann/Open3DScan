//! One world-space local conflict threshold. Never edit the published mesh or rule.
use super::{
    ViewportPane, ViewportWidget,
    picking::{transform_normal, transform_point},
    region::{Gesture, bump_overlay_revision, resize},
    surface::Surface,
    toolbar::overlap,
};
use crate::{preferences::Preferences, theme::STATUS_RED, ui_kit::glass_frame};
use egui::{Color32, Rect, Response, Ui};
use scan_api::{AppStateSnapshot, MeshBuffer, OverlapMap, SceneNode, SeamRule, UiCommand};
use scan_compute::{OrbitCamera, camera::identity_mat4};
use std::sync::Arc;

const PAINT: Color32 = Color32::from_rgb(185, 112, 255);

pub(super) struct Editor {
    original: OverlapMap,
    transform: [[f32; 4]; 4],
    rule: SeamRule,
    diameter: f32,
    painting: bool,
    rejected: bool,
    rect: Rect,
    gesture: Gesture,
    surface: Surface,
    pub(super) overlay: MeshBuffer,
    by_x: Vec<usize>,
}

impl Editor {
    pub(super) fn new(snap: &AppStateSnapshot, map: &OverlapMap) -> Option<Self> {
        let mesh = map.mesh.upgrade()?;
        if !overlap::can_repeat(snap, map) || !map.matches(map.node, &mesh) {
            return None;
        }
        let transform = snap.scene.iter().find(|n| n.id == map.node)?.transform;
        // Surface::hit returns local coordinates. Bake the displayed transform once
        // so hit samples, normals, radii and the overlay all use field-space mm.
        let mut overlay = (*mesh).clone();
        for p in &mut overlay.positions {
            *p = transform_point(transform, *p);
        }
        for n in &mut overlay.normals {
            *n = transform_normal(transform, *n);
        }
        let mut by_x: Vec<_> = (0..overlay.positions.len()).collect();
        by_x.sort_unstable_by(|&a, &b| overlay.positions[a][0].total_cmp(&overlay.positions[b][0]));
        let rule = map.seam.as_deref().cloned().unwrap_or_else(|| SeamRule {
            tolerance_mm: if map.tolerance_mm < 0.04 {
                0.04
            } else {
                map.tolerance_mm * 0.5
            },
            strokes: vec![],
        });
        let mut editor = Self {
            original: map.clone(),
            transform,
            rule,
            diameter: 4.,
            painting: true,
            rejected: false,
            rect: Rect::NOTHING,
            gesture: Gesture::default(),
            surface: Surface::new(&overlay),
            overlay,
            by_x,
        };
        editor.refresh();
        Some(editor)
    }

    pub(super) fn target<'a>(
        &self,
        snap: &'a AppStateSnapshot,
        map: &OverlapMap,
    ) -> Option<&'a SceneNode> {
        let old = &self.original;
        let node = snap.scene.iter().find(|n| n.id == map.node)?;
        (overlap::can_repeat(snap, map)
            && node.transform == self.transform
            && map.node == old.node
            && map.epoch == old.epoch
            && map.revision == old.revision
            && map.mesh.ptr_eq(&old.mesh)
            && map.source == old.source
            && map.source_revision == old.source_revision
            && map.tolerance_mm == old.tolerance_mm
            && map.seam == old.seam)
            .then_some(node)
    }

    fn refresh(&mut self) {
        self.rejected = false;
        self.overlay.colors_rgba = self
            .original
            .classes
            .iter()
            .map(|&c| class_color(c))
            .collect();
        self.apply_strokes(0);
    }

    // Only replay history when reopening or undoing. A new stroke overwrites
    // existing colors, including a return to the quality class on erase.
    fn apply_strokes(&mut self, start_stroke: usize) {
        for stroke in &self.rule.strokes[start_stroke..] {
            let r = stroke.radius_mm;
            for &(p, n) in &stroke.samples {
                let points = &self.overlay.positions;
                let start = self.by_x.partition_point(|&i| points[i][0] < p[0] - r);
                for &i in &self.by_x[start..] {
                    let q = points[i];
                    if q[0] > p[0] + r {
                        break;
                    }
                    if (q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2) > r * r
                    {
                        continue;
                    }
                    if let Some(v) = self.overlay.normals.get(i)
                        && v[0] * n[0] + v[1] * n[1] + v[2] * n[2] <= 0.
                    {
                        continue;
                    }
                    self.overlay.colors_rgba[i] = if stroke.erase {
                        class_color(self.original.classes[i])
                    } else {
                        PAINT.to_array()
                    };
                }
            }
        }
        bump_overlay_revision(&mut self.overlay, self.original.revision);
    }

    fn undo(&mut self) {
        self.gesture = Gesture::default();
        if self.rule.strokes.pop().is_some() {
            self.refresh();
        }
    }

    pub(super) fn input(&mut self, ui: &Ui, response: &Response, pane: &mut ViewportPane) {
        let resized = self.painting && resize(response, &mut self.diameter);
        let moved = !resized && pane.handle_camera_input(ui, response, self.painting);
        if !self.painting || moved || resized || self.rect != response.rect {
            self.rect = response.rect;
            self.gesture = Gesture::default();
            return;
        }
        if let Some(stroke) = self.gesture.update(response, self.diameter, |pos| {
            self.surface
                .hit(&self.overlay, &pane.camera, identity_mat4(), self.rect, pos)
        }) {
            if stroke.erase && self.rule.strokes.is_empty() {
                return;
            }
            self.rule.strokes.push(stroke);
            if self.rule.valid() {
                self.rejected = false;
                self.apply_strokes(self.rule.strokes.len() - 1);
            } else {
                self.rule.strokes.pop();
                self.rejected = true;
            }
            ui.ctx().request_repaint();
        }
    }

    pub(super) fn cursor(&self, ui: &Ui, response: &Response, camera: &OrbitCamera) {
        if !self.painting {
            return;
        }
        let cursor = response.hover_pos().and_then(|pos| {
            self.surface
                .hit(&self.overlay, camera, identity_mat4(), self.rect, pos)
                .map(|(_, scale)| (pos, scale * self.diameter * 0.5))
        });
        self.gesture
            .preview(&ui.painter_at(self.rect), cursor, PAINT);
    }

    pub(super) fn controls(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        prefs: &Preferences,
        commands: &mut Vec<UiCommand>,
    ) -> bool {
        let map = &self.original;
        let id = egui::Id::unique("seam-editor").with((
            map.epoch,
            map.node,
            map.source_revision,
            map.revision,
        ));
        let mut keep = true;
        egui::Area::new(id)
            .order(egui::Order::Middle)
            .pivot(egui::Align2::CENTER_BOTTOM)
            .fixed_pos(rect.center_bottom() - egui::vec2(0., 14.))
            .show(ui.ctx(), |ui| {
                glass_frame()
                    .inner_margin(egui::Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        keep = self.panel(ui, rect, prefs, commands);
                    });
            });
        keep
    }

    fn panel(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        prefs: &Preferences,
        commands: &mut Vec<UiCommand>,
    ) -> bool {
        let mut keep = true;
        ui.set_width((rect.width() - 36.).clamp(170., 465.));
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                PAINT,
                format!(
                    "● {} · #{}",
                    prefs.text("Naht", "Seam"),
                    self.original.node.0
                ),
            );
            ui.small(format!("Global {:.3} mm", self.original.tolerance_mm));
            ui.small(prefs.text("Lokal", "Local"));
            ui.add(
                egui::DragValue::new(&mut self.rule.tolerance_mm)
                    .range(0.02..=2.)
                    .speed(0.005)
                    .fixed_decimals(3)
                    .suffix(" mm"),
            );
        });
        ui.horizontal_wrapped(|ui| {
            ui.toggle_value(&mut self.painting, prefs.text("Malen", "Paint"));
            ui.small(prefs.text("Pinsel Ø", "Brush Ø"));
            ui.add(
                egui::DragValue::new(&mut self.diameter)
                    .range(0.1..=200.)
                    .speed(0.1)
                    .fixed_decimals(1)
                    .suffix(" mm"),
            );
            let any = !self.rule.strokes.is_empty();
            if ui
                .add_enabled(
                    any,
                    egui::Button::new(prefs.text("Strich zurück", "Undo stroke")),
                )
                .clicked()
            {
                self.undo();
            }
            if ui
                .add_enabled(any, egui::Button::new(prefs.text("Leeren", "Clear")))
                .clicked()
            {
                self.rule.strokes.clear();
                self.refresh();
            }
        });
        ui.small(prefs.text(
            "Links ziehen · Umschalt: radieren · Strg+Rad: Ø",
            "Left drag · Shift: erase · Ctrl+wheel: Ø",
        ));
        if self.rejected {
            ui.colored_label(
                STATUS_RED,
                prefs.text(
                    "Strich zu groß. Kürzer malen oder leeren.",
                    "Stroke too large. Use a shorter stroke or clear.",
                ),
            );
        }
        ui.horizontal_wrapped(|ui| {
            let next = (!self.rule.strokes.is_empty()).then_some(&self.rule);
            let enabled = next != self.original.seam.as_deref() && next.is_none_or(SeamRule::valid);
            if ui
                .add_enabled(
                    enabled,
                    egui::Button::new(prefs.text("Neue Kopie", "New copy")),
                )
                .on_disabled_hover_text(prefs.text(
                    "Naht malen oder bestehende Regel ändern.",
                    "Paint a seam or change the existing rule.",
                ))
                .on_hover_text(prefs.text(
                    "Aus Scan-Feldern neu berechnen. Außerhalb der Naht gilt die globale Grenze.",
                    "Recompute from scan fields. Outside the seam the global threshold applies.",
                ))
                .clicked()
            {
                commands.push(overlap::copy(
                    &self.original,
                    self.original.tolerance_mm,
                    next.cloned().map(Arc::new),
                ));
                keep = false;
            }
            if ui.button(prefs.text("Abbrechen", "Cancel")).clicked() {
                keep = false;
            }
        });
        keep
    }
}
fn class_color(c: u8) -> [u8; 4] {
    let [r, g, b] = OverlapMap::color(c);
    [r, g, b, 255]
}

impl ViewportWidget {
    pub(crate) fn seam_open(&self) -> bool {
        self.seam.is_some()
    }
    pub(crate) fn cancel_seam(&mut self) -> bool {
        self.seam.take().is_some()
    }
    pub(crate) fn undo_seam(&mut self) -> bool {
        if let Some(editor) = &mut self.seam {
            editor.undo();
            true
        } else {
            false
        }
    }
}
