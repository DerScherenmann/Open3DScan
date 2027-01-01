//! Mesh painting owns primary gestures and a transient, revisioned color buffer.
use super::{ViewportWidget, surface::Surface};
use crate::{
    paint::{self, PaintEditor},
    theme,
};
use egui::{Pos2, Rect, Response, Sense, Ui};
use scan_api::{
    AppStateSnapshot, MeshBuffer, PaintPlan, PaintStroke, ScannerBackend, SceneNodeId, ShadingMode,
};
use std::sync::Arc;

type Hit = (([f32; 3], [f32; 3]), f32);
#[derive(Default)]
pub(super) struct Gesture(Option<Drag>);
struct Drag {
    stroke: PaintStroke,
    last: Pos2,
    trail: Vec<(Pos2, f32)>,
}
impl Drag {
    // Recast intermediate dabs rather than interpolating through empty space
    // between the near rim of a hole and a more distant surface.
    fn sweep(&mut self, to: Pos2, hit: &impl Fn(Pos2) -> Option<Hit>) {
        let from = self.last;
        let length = from.distance(to);
        let mut dist = 0.;
        let mut step;
        let mut previous: Option<(f32, [f32; 3])> = None;
        if !length.is_finite() {
            return;
        }
        loop {
            let pos = if dist >= length {
                to
            } else {
                from.lerp(to, dist / length)
            };
            if let Some((sample, scale)) = hit(pos) {
                // Foreshortening can put adjacent screen dabs many radii apart.
                // Bisect in screen space; a true depth edge must stay a jump.
                if let Some((last_dist, last)) = previous
                    && dist - last_dist > 0.02
                    && sample
                        .0
                        .iter()
                        .zip(last)
                        .map(|(&a, b)| (a - b).powi(2))
                        .sum::<f32>()
                        > self.stroke.radius_mm.powi(2) * 1.001
                {
                    dist = (dist + last_dist) * 0.5;
                    continue;
                }
                previous = Some((dist, sample.0));
                let radius = self.stroke.radius_mm * scale;
                step = radius.clamp(0.01, 8.);
                if self.stroke.samples.last() != Some(&sample) {
                    self.stroke.samples.push(sample);
                    self.trail.push((pos, radius));
                }
            } else {
                previous = None;
                step = 1.;
            }
            if dist >= length || self.stroke.samples.len() > 200_000 {
                break;
            }
            dist += step;
        }
        self.last = to;
    }
}
impl Gesture {
    pub(super) fn preview(
        &self,
        painter: &egui::Painter,
        cursor: Option<(Pos2, f32)>,
        color: egui::Color32,
    ) {
        let erase = self.0.as_ref().map_or_else(
            || painter.ctx().input(|i| i.modifiers.shift),
            |d| d.stroke.erase,
        );
        let color = if erase { theme::STATUS_RED } else { color };
        if let Some(drag) = &self.0 {
            for &(p, r) in &drag.trail {
                painter.circle_filled(p, r.max(0.5), color.gamma_multiply(0.2));
            }
        }
        if let Some((pos, radius)) = cursor {
            painter.circle_stroke(pos, radius, (1.5, color));
            painter.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
    }

    pub(super) fn update(
        &mut self,
        response: &Response,
        diameter: f32,
        hit: impl Fn(Pos2) -> Option<Hit>,
    ) -> Option<PaintStroke> {
        use egui::{Event, PointerButton::Primary};
        let finished = response.clicked_by(Primary) || response.drag_stopped_by(Primary);
        if !(response.is_pointer_button_down_on() || finished) || !response.ctx.input(|i| i.focused)
        {
            self.0 = None;
            return None;
        }
        response.ctx.input(|i| {
            for event in &i.events {
                let pos = match *event {
                    Event::PointerButton {
                        button: Primary,
                        pos,
                        pressed,
                        modifiers,
                    } => {
                        if pressed {
                            self.0 = response.rect.contains(pos).then(|| Drag {
                                stroke: PaintStroke {
                                    radius_mm: (diameter * 0.5).clamp(0.05, 100.),
                                    erase: modifiers.shift,
                                    samples: vec![],
                                },
                                last: pos,
                                trail: vec![],
                            });
                        }
                        pos
                    }
                    Event::PointerMoved(pos) => pos,
                    _ => continue,
                };
                if let Some(drag) = &mut self.0 {
                    drag.sweep(pos, &hit);
                }
                if matches!(
                    event,
                    Event::PointerButton {
                        button: Primary,
                        pressed: false,
                        ..
                    }
                ) {
                    break;
                }
            }
        });
        if finished {
            let drag = self.0.take()?;
            return (!drag.stroke.samples.is_empty()).then_some(drag.stroke);
        }
        None
    }
}
fn fill(mesh: &MeshBuffer, point: [f32; 3], normal: [f32; 3], angle: f32) -> Vec<usize> {
    let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut links = vec![Vec::<u32>::new(); mesh.positions.len()];
    if mesh.normals.len() != links.len() {
        return vec![];
    }
    for face in mesh
        .indices
        .iter()
        .map(|t| t.as_slice())
        .chain(mesh.quad_indices.iter().flatten().map(|q| q.as_slice()))
    {
        for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
            if a as usize >= links.len() || b as usize >= links.len() {
                return vec![];
            }
            links[a as usize].push(b);
            links[b as usize].push(a);
        }
    }
    let distance = |i: usize| {
        (0..3)
            .map(|k| (point[k] - mesh.positions[i][k]).powi(2))
            .sum::<f32>()
    };
    let Some(seed) = (0..links.len())
        .filter(|&i| !links[i].is_empty() && dot(normal, mesh.normals[i]) > 0.)
        .min_by(|&a, &b| distance(a).total_cmp(&distance(b)))
    else {
        return vec![];
    };
    let mut marked = vec![false; links.len()];
    let mut stack = vec![seed];
    marked[seed] = true;
    let limit = angle.to_radians().cos();
    while let Some(i) = stack.pop() {
        for &idx in &links[i] {
            let j = idx as usize;
            if !marked[j]
                && dot(normal, mesh.normals[j]) > 0.
                && dot(mesh.normals[i], mesh.normals[j]) > limit
            {
                marked[j] = true;
                stack.push(j);
            }
        }
    }
    marked
        .into_iter()
        .enumerate()
        .filter_map(|(i, b)| b.then_some(i))
        .collect()
}

#[derive(Default)]
struct Outline {
    path: Vec<Pos2>,
    erase: bool,
}
impl Outline {
    fn update(&mut self, response: &Response) -> Option<Self> {
        let primary = egui::PointerButton::Primary;
        let finish = response.drag_stopped_by(primary) || response.clicked_by(primary);
        if !(response.is_pointer_button_down_on() || finish) || !response.ctx.input(|i| i.focused) {
            self.path.clear();
            return None;
        }
        response.ctx.input(|i| {
            for e in &i.events {
                match *e {
                    egui::Event::PointerButton {
                        button: egui::PointerButton::Primary,
                        pressed: true,
                        pos,
                        modifiers,
                    } if response.rect.contains(pos) => {
                        self.path = vec![pos];
                        self.erase = modifiers.shift;
                    }
                    egui::Event::PointerMoved(pos)
                        if self.path.last().is_some_and(|p| p.distance(pos) >= 1.) =>
                    {
                        self.path.push(pos)
                    }
                    _ => (),
                }
            }
        });
        (finish && !self.path.is_empty()).then(|| std::mem::take(self))
    }
}

pub(super) struct Session {
    mode: paint::Mode,
    outline: Outline,
    key: (u64, SceneNodeId, u64, u64),
    surface: Surface,
    overlay: MeshBuffer,
    plan: Option<PaintPlan>,
    heat: Option<Arc<[f32]>>,
    status: Option<Arc<[u8]>>,
    gesture: Gesture,
    active: usize,
    rect: Rect,
}

fn region_color(index: usize, protect: bool) -> egui::Color32 {
    let palette = if protect {
        [theme::ACCENT_CYAN, theme::STATUS_GREEN, theme::STATUS_BLUE]
    } else {
        [
            theme::STATUS_YELLOW,
            theme::STATUS_RED,
            egui::Color32::LIGHT_RED,
        ]
    };
    palette[index % palette.len()]
}
impl Session {
    fn sync_overlay(&mut self, mesh: &MeshBuffer, editor: &PaintEditor, snap: &AppStateSnapshot) {
        let plan = &editor.draft.paint;
        let heat = snap
            .rebuild_preview
            .as_ref()
            .filter(|p| {
                editor.heatmap
                    && p.draft == editor.draft
                    && p.displacement.len() == mesh.positions.len()
            })
            .filter(|p| {
                p.detail_status.is_empty() || p.detail_status.len() == mesh.positions.len()
            });
        let status = heat.map(|p| &p.detail_status);
        let heat = heat.map(|p| &p.displacement);
        let unchanged = match (heat, self.heat.as_ref()) {
            (Some(a), Some(b)) => {
                Arc::ptr_eq(a, b)
                    && status
                        .zip(self.status.as_ref())
                        .is_some_and(|(x, y)| Arc::ptr_eq(x, y))
            }
            (None, None) => self.plan.as_ref().is_some_and(|previous| {
                previous.regions.len() == plan.regions.len()
                    && previous
                        .regions
                        .iter()
                        .zip(&plan.regions)
                        .all(|(a, b)| a.protect == b.protect && a.strokes == b.strokes)
            }),
            _ => false,
        };
        if unchanged {
            return;
        }
        self.heat = heat.cloned();
        self.status = status.cloned();
        self.plan = Some(plan.clone());
        let colors = &mut self.overlay.colors_rgba;
        colors.clear();
        if let Some(values) = heat {
            let peak = values
                .iter()
                .copied()
                .fold(0.0_f32, f32::max)
                .max(f32::MIN_POSITIVE);
            let flags = status.map_or(&[][..], |v| v.as_ref());
            colors.extend(values.iter().enumerate().map(|(i, &v)| {
                if flags
                    .get(i)
                    .is_some_and(|&f| f >= scan_api::detail_status::NO_HIT)
                {
                    theme::STATUS_RED.to_array()
                } else {
                    paint::displacement_color(v / peak, !flags.is_empty()).to_array()
                }
            }));
        } else {
            let neutral = [142, 157, 175, 255];
            colors.resize(mesh.positions.len(), neutral);
            if plan.regions.iter().any(|r| !r.strokes.is_empty()) {
                for (color, owner) in colors.iter_mut().zip(plan.mask(mesh)) {
                    if let Some(i) = owner {
                        *color = region_color(i, plan.regions[i].protect).to_array();
                    }
                }
            }
        }
        // Distinct from both the underlying mesh and the previous editor session:
        // sync_mesh compares only (node id, revision), including on Cancel.
        bump_overlay_revision(&mut self.overlay, mesh.revision);
    }
}

pub(super) fn bump_overlay_revision(overlay: &mut MeshBuffer, source: u64) {
    static REVISION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(u64::MAX);
    loop {
        overlay.revision = REVISION.fetch_sub(1, std::sync::atomic::Ordering::Relaxed);
        if overlay.revision != source {
            break;
        }
    }
}
pub(super) fn resize(response: &Response, diameter: &mut f32) -> bool {
    if !response.hovered() {
        return false;
    }
    let delta = response.ctx.input(|i| {
        i.events
            .iter()
            .filter_map(|e| match e {
                egui::Event::MouseWheel {
                    unit,
                    delta,
                    modifiers,
                    ..
                } if modifiers.ctrl => Some(
                    delta.y
                        * match unit {
                            egui::MouseWheelUnit::Point => 1.,
                            egui::MouseWheelUnit::Line => 40.,
                            egui::MouseWheelUnit::Page => 120.,
                        },
                ),
                _ => None,
            })
            .sum::<f32>()
    });
    if delta == 0. {
        return false;
    }
    *diameter = (*diameter * (delta * 0.003).exp()).clamp(0.1, 200.);
    true
}

impl ViewportWidget {
    pub(super) fn paint_regions(
        &mut self,
        ui: &mut Ui,
        render_state: Option<&egui_wgpu::RenderState>,
        backend: &dyn ScannerBackend,
        snap: &AppStateSnapshot,
        mut editor: PaintEditor,
    ) -> Rect {
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(egui::vec2(64., 64.)),
            Sense::click_and_drag(),
        );
        let id = editor.old.target;
        let node = snap.scene.iter().find(|n| n.id == id && n.visible);
        let valid = editor.epoch == snap.project_epoch
            && editor.draft.target == id
            && paint::target(snap, false).ok() == Some(&editor.old)
            && snap.timeline_preview.is_none()
            && self.offline_preview.is_none();
        let (Some(node), Some(mesh)) = (node.filter(|_| valid), backend.mesh_buffer(id)) else {
            self.region = None;
            let nodes: Vec<_> = snap
                .scene
                .iter()
                .filter(|n| n.visible)
                .map(|n| (n, n.transform))
                .collect();
            self.main_pane.render_into_rect(
                ui,
                rect,
                render_state,
                backend,
                snap,
                &nodes,
                &[],
                false,
                false,
                snap.shading_mode,
                self.show_grid,
                None,
            );
            return rect;
        };
        let key = (editor.epoch, id, editor.old.version, mesh.revision);
        if self.region.as_ref().is_none_or(|s| s.key != key) {
            self.region = Some(Session {
                key,
                surface: Surface::new(mesh),
                overlay: mesh.clone(),
                plan: None,
                heat: None,
                status: None,
                gesture: Gesture::default(),
                mode: editor.mode,
                outline: Outline::default(),
                active: editor.active,
                rect,
            });
        }
        let session = self.region.as_mut().unwrap();
        let mut changed =
            editor.mode == paint::Mode::Brush && resize(&response, &mut editor.diameter_mm);
        let moved = !changed && self.main_pane.handle_camera_input(ui, &response, true);
        if moved || session.active != editor.active || session.rect != rect || changed {
            session.outline = Outline::default();
            session.gesture = Gesture::default();
            session.active = editor.active;
            session.rect = rect;
        }
        if session.mode != editor.mode {
            session.mode = editor.mode;
            session.outline = Outline::default();
            session.gesture = Gesture::default();
        }
        let hit = |pos| {
            session
                .surface
                .hit(mesh, &self.main_pane.camera, node.transform, rect, pos)
        };
        if editor.active >= editor.draft.paint.regions.len() {
            session.gesture = Gesture::default();
            session.outline = Outline::default();
        } else if editor.mode == paint::Mode::Brush {
            if let Some(stroke) = session.gesture.update(&response, editor.diameter_mm, hit) {
                editor.draft.paint.regions[editor.active]
                    .strokes
                    .push(stroke);
                editor.selection_failed = false;
                changed = true;
            }
        } else if let Some(outline) = session.outline.update(&response) {
            let selected = match editor.mode {
                paint::Mode::Lasso => super::lasso::select(
                    mesh,
                    &session.surface,
                    &self.main_pane.camera,
                    node.transform,
                    rect,
                    &outline.path,
                ),
                paint::Mode::Cylinder => hit(outline.path[0])
                    .map(|((p, n), _)| super::cylinder::select(mesh, p, n, editor.tolerance_mm))
                    .unwrap_or_default(),
                paint::Mode::Fill => hit(outline.path[0])
                    .map(|((p, n), _)| fill(mesh, p, n, editor.angle))
                    .unwrap_or_default(),
                paint::Mode::Brush => unreachable!(),
            };
            editor.selection_failed = true;
            if !selected.is_empty() && selected.len() <= 200_000 {
                let samples = selected
                    .into_iter()
                    .map(|i| (mesh.positions[i], mesh.normals[i]))
                    .collect();
                editor.draft.paint.regions[editor.active]
                    .strokes
                    .push(PaintStroke {
                        erase: outline.erase,
                        radius_mm: 0.,
                        samples,
                    });
                if editor.draft.paint.valid() {
                    editor.selection_failed = false;
                } else {
                    editor.draft.paint.regions[editor.active].strokes.pop();
                }
            }
            changed = true;
        }
        let cursor = response
            .hover_pos()
            .and_then(|pos| hit(pos).map(|(_, scale)| (pos, scale * editor.diameter_mm * 0.5)));
        session.sync_overlay(mesh, &editor, snap);
        // Isolate without changing scene visibility. Picking and depth testing now
        // use the very same surface even if other scans overlap the edited part.
        self.main_pane.render_into_rect(
            ui,
            rect,
            render_state,
            backend,
            snap,
            &[(node, node.transform)],
            &[],
            false,
            false,
            ShadingMode::VertexColor,
            self.show_grid,
            Some((id, &session.overlay)),
        );
        let painter = ui.painter_at(rect);
        if editor.mode == paint::Mode::Lasso && session.outline.path.len() > 1 {
            let color = if session.outline.erase {
                theme::STATUS_RED
            } else {
                theme::ACCENT_CYAN
            };
            painter.add(egui::Shape::closed_line(
                session.outline.path.clone(),
                (1.5, color),
            ));
        }
        if editor.mode == paint::Mode::Brush {
            let color = editor
                .draft
                .paint
                .regions
                .get(editor.active)
                .map_or(theme::TEXT_MUTED, |r| {
                    region_color(editor.active, r.protect)
                });
            session.gesture.preview(&painter, cursor, color);
        } else if cursor.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
        }
        if changed {
            paint::put(ui.ctx(), editor);
            ui.ctx().request_repaint();
        }
        rect
    }
}
#[cfg(test)]
#[path = "region_tests.rs"]
mod tests;
