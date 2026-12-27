//! Interactive, read-only hole previews until the user applies one patch.
use std::{sync::mpsc, time::Duration};

use egui::{Color32, Painter, Pos2, Rect, Response, Shape, Stroke};
use scan_api::{
    AppStateSnapshot, MeshBuffer, MeshCmd, ScanSessionState, SceneNode, SceneNodeId, SceneNodeKind,
    UiCommand,
};
use scan_compute::OrbitCamera;
use scan_geom::hole_patch::{self, Patch, Rim};

use crate::viewport::picking::{project_to_screen, transform_point};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MeshKey {
    project: u64,
    node: SceneNodeId,
    revision: u64,
    // Distinguish restored/replaced GUI buffers even if a revision was reused.
    buffer: usize,
}

#[derive(Debug)]
pub(crate) struct HoleTool {
    pub(crate) active: bool,
    max_mm: f32,
    curvature: f32,
    key: Option<MeshKey>,
    pending: Option<(MeshKey, mpsc::Receiver<Vec<Rim>>)>,
    rims: Option<Vec<Rim>>,
    search_failed: bool,
    selected: Option<usize>,
    preview: Option<Result<Patch, &'static str>>,
}

impl Default for HoleTool {
    fn default() -> Self {
        Self {
            active: false,
            max_mm: 40.0,
            curvature: 0.0,
            key: None,
            pending: None,
            rims: None,
            search_failed: false,
            selected: None,
            preview: None,
        }
    }
}

impl HoleTool {
    pub(crate) fn target(snap: &AppStateSnapshot) -> Option<&SceneNode> {
        if snap.active_job.is_some()
            || matches!(snap.device.session_state, ScanSessionState::Scanning | ScanSessionState::Paused)
            || snap.scanner_pose.is_some_and(|p| p.attach_viewport)
        {
            return None;
        }
        snap.scene.iter().find(|n| {
            Some(n.id) == snap.active_node
                && n.kind == SceneNodeKind::Mesh
                && n.visible
                && !n.locked
                && !snap.archived_variants.iter().any(|a| a.result_node == n.id)
                && !snap.precision_history.iter().any(|h| h.result == Some(n.id))
                && !snap.feature_meshes.iter().any(|h| h.result == n.id)
        })
    }

    pub(crate) fn close(&mut self) {
        self.active = false;
        self.key = None;
        self.rims = None;
        self.search_failed = false;
        self.selected = None;
        self.preview = None;
        // Retain the single in-flight job until it finishes (no unbounded spawn loop).
    }

    pub(crate) fn sync(
        &mut self,
        ctx: &egui::Context,
        snap: &AppStateSnapshot,
        mesh: Option<&MeshBuffer>,
    ) {
        let key = mesh
            .zip(Self::target(snap))
            .filter(|_| self.active)
            .map(|(m, n)| MeshKey {
                project: snap.project_epoch,
                node: n.id,
                revision: m.revision,
                buffer: m.positions.as_ptr() as usize,
            });
        if key != self.key {
            self.key = key;
            self.rims = None;
            self.search_failed = false;
            self.selected = None;
            self.preview = None;
        }
        if let Some((request, rx)) = &self.pending {
            match rx.try_recv() {
                Ok(rims) => {
                    if Some(*request) == key {
                        self.rims = Some(rims);
                    }
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.search_failed = Some(*request) == key;
                    self.pending = None;
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if let (Some(key), Some(m)) = (key, mesh)
            && self.pending.is_none()
            && self.rims.is_none()
            && !self.search_failed
        {
            let (pos, tris, quads) = (
                m.positions.clone(),
                m.indices.clone(),
                m.quad_indices.clone(),
            );
            let (tx, rx) = mpsc::channel();
            self.pending = Some((key, rx));
            let ctx = ctx.clone();
            std::thread::spawn(move || {
                let _ = tx.send(hole_patch::boundary_rims(
                    &pos,
                    &tris,
                    quads.as_deref().unwrap_or(&[]),
                ));
                ctx.request_repaint();
            });
        }
        if key.is_some() && self.pending.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
    }

    fn rim(&self) -> Option<&Rim> {
        self.rims.as_ref()?.get(self.selected?)
    }

    fn select(&mut self, id: Option<usize>, mesh: &MeshBuffer) {
        self.selected = id;
        self.preview = self.rim().map(|rim| {
            let patch = hole_patch::preview(&mesh.positions, &mesh.normals, rim, self.curvature)?;
            if !hole_patch::compatible(
                rim,
                &patch,
                &mesh.indices,
                mesh.quad_indices.as_deref().unwrap_or(&[]),
            ) {
                return Err("Füllung würde bereits vorhandene Flächen oder Kanten überlagern.");
            }
            Ok(patch)
        });
    }

    fn command(&self, mesh: &MeshBuffer) -> Option<UiCommand> {
        let key = self.key?;
        if key.revision != mesh.revision || key.buffer != mesh.positions.as_ptr() as usize {
            return None;
        }
        let rim = self.rim()?;
        let patch = self.preview.as_ref()?.as_ref().ok()?;
        Some(UiCommand::Mesh(MeshCmd::FillSelectedHole {
            target: key.node,
            project_epoch: key.project,
            revision: key.revision,
            rim: rim
                .vertices
                .iter()
                .map(|&id| (id, mesh.positions[id as usize]))
                .collect(),
            max_perimeter_mm: self.max_mm,
            follow: self.curvature,
            preview_center: patch.center,
        }))
    }

    pub(crate) fn parameters(&self) -> serde_json::Value {
        serde_json::json!({"max_mm":self.max_mm,"curvature":self.curvature})
    }

    pub(crate) fn restore(&mut self, value: &serde_json::Value) -> bool {
        let (Some(limit),Some(curvature))=(value["max_mm"].as_f64(),value["curvature"].as_f64()) else {return false};
        if !(2.0..=2000.0).contains(&limit) || !(0.0..=1.0).contains(&curvature) {return false;}
        self.max_mm=limit as f32;
        self.curvature=curvature as f32;
        self.selected=None;
        self.preview=None;
        true
    }

    pub(crate) fn apply(&mut self, mesh: &MeshBuffer, commands: &mut Vec<UiCommand>) -> bool {
        let Some(command)=self.command(mesh) else {return false};
        commands.push(command);
        self.select(None,mesh);
        true
    }

    pub(crate) fn controls(
        &mut self,
        ui: &mut egui::Ui,
        mesh: Option<&MeshBuffer>,
        de: bool,
    ) {
        if !self.active {
            return;
        }
        ui.separator();
        ui.scope(|ui| {
            // Leave room for the editable value, including units, on each track.
            ui.spacing_mut().slider_width = (ui.available_width() - 92.).max(40.);
            let limit = ui.label(if de { "Max. Lochumfang" } else { "Max. perimeter" });
            let limit_changed = ui
                .add(egui::Slider::new(&mut self.max_mm, 2.0..=2000.0)
                    .logarithmic(true)
                    .suffix(" mm"))
                .labelled_by(limit.id)
                .changed();
            let mut percent = self.curvature * 100.0;
            let follow_changed = ui.add_enabled_ui(self.selected.is_some(), |ui| {
                let follow = ui.label(if de { "Krümmung folgen" } else { "Follow curvature" });
                ui.add(egui::Slider::new(&mut percent, 0.0..=100.0).suffix(" %").integer())
                    .labelled_by(follow.id)
                    .changed()
            }).inner;
            if follow_changed {
                self.curvature = percent / 100.0;
            }
            if let Some(mesh) = mesh {
                if limit_changed
                    && self
                        .rim()
                        .is_some_and(|r| r.perimeter_mm > f64::from(self.max_mm))
                {
                    self.select(None, mesh);
                } else if follow_changed {
                    self.select(self.selected, mesh);
                }
            }
        });
        let tr = |a,b| if de {a} else {b};
        let text = if let Some(rim) = self.rim() {
            let length=rim.perimeter_mm;
            if de {format!("Ausgewählt: {length:.1} mm Umfang · gelbe Fläche ist nur Vorschau")}
            else {format!("Selected: {length:.1} mm perimeter · yellow patch is a preview")}
        } else if let Some(rims) = &self.rims {
            let count = rims.iter().filter(|r| r.perimeter_mm <= f64::from(self.max_mm)).count();
            if count == 0 {
                tr("Keine geschlossenen Randkonturen bis zu diesem Umfang gefunden.","No closed boundaries within this perimeter.").into()
            } else if de {
                format!("{count} Lochränder · blaue Kontur im 3D-View anklicken (auch rückseitige Konturen sichtbar)")
            } else {
                format!("{count} boundaries · pick a blue contour in 3D (including back-facing contours)")
            }
        } else if self.search_failed {
            tr("Lochrandsuche fehlgeschlagen. Werkzeug bitte neu öffnen.","Boundary search failed. Reopen this tool.").into()
        } else if self.key.is_some() {
            tr("Lochränder werden gesucht …","Searching for boundaries …").into()
        } else {
            tr("Ein sichtbares, bearbeitbares Netz auswählen.","Select a visible, editable mesh.").into()
        };
        ui.small(text);
        if let Some(Err(error)) = self.preview {
            ui.colored_label(crate::theme::STATUS_YELLOW, error);
        }
    }

    pub(crate) fn viewport(
        &mut self,
        painter: &Painter,
        response: &Response,
        camera: &OrbitCamera,
        node: &SceneNode,
        mesh: &MeshBuffer,
    ) {
        if !self.active
            || !self.key.is_some_and(|k| {
                k.node == node.id
                    && k.revision == mesh.revision
                    && k.buffer == mesh.positions.as_ptr() as usize
            })
        {
            return;
        }
        let Some(rims) = &self.rims else { return };
        let rect: Rect = response.rect;
        let aspect = rect.width() / rect.height().max(1.0);
        let cursor = response
            .interact_pointer_pos()
            .filter(|_| response.clicked_by(egui::PointerButton::Primary));
        let mut nearest = None;
        let eye = camera.eye();
        let project =
            |p| project_to_screen(camera, rect, aspect, transform_point(node.transform, p));
        for (i, rim) in rims
            .iter()
            .enumerate()
            .filter(|(_, r)| r.perimeter_mm <= f64::from(self.max_mm))
        {
            let selected = self.selected == Some(i);
            let stroke = if selected {
                Stroke::new(3.0, Color32::YELLOW)
            } else {
                Stroke::new(2.0, Color32::from_rgb(58, 206, 244))
            };
            for (&a, &b) in rim.vertices.iter().zip(rim.vertices.iter().cycle().skip(1)) {
                let a = mesh.positions[a as usize];
                let b = mesh.positions[b as usize];
                let (Some(pa), Some(pb)) = (project(a), project(b)) else {
                    continue;
                };
                painter.line_segment([pa, pb], stroke);
                if let Some(cursor) = cursor {
                    let t = segment_t(cursor, pa, pb);
                    let d = cursor.distance(pa.lerp(pb, t));
                    let at = std::array::from_fn(|k| a[k] + t * (b[k] - a[k]));
                    let world = transform_point(node.transform, at);
                    let depth = (0..3).map(|k| (world[k] - eye[k]).powi(2)).sum::<f32>();
                    let candidate = (d, depth, i);
                    if d <= 9.0 && nearest.is_none_or(|old| nearer(candidate, old)) {
                        nearest = Some(candidate);
                    }
                }
            }
        }
        if cursor.is_some() {
            self.select(nearest.map(|hit| hit.2), mesh);
            response.ctx.request_repaint();
        }
        if let Some(Ok(patch)) = &self.preview {
            let position = |id: u32| mesh.positions.get(id as usize).copied().or(patch.center);
            for &tri in &patch.triangles {
                if let [Some(a), Some(b), Some(c)] = tri.map(|id| position(id).and_then(project)) {
                    let clockwise = (b.x - a.x) * (c.y - a.y) >= (b.y - a.y) * (c.x - a.x);
                    painter.add(Shape::convex_polygon(
                        if clockwise { vec![a, b, c] } else { vec![a, c, b] },
                        Color32::from_rgba_unmultiplied(255, 217, 58, 80),
                        Stroke::new(0.7, Color32::from_rgb(235, 192, 42)),
                    ));
                }
            }
        }
    }
}

fn segment_t(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    if ab.length_sq() <= f32::EPSILON {
        0.0
    } else {
        ((p - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0)
    }
}
fn nearer(candidate: (f32, f32, usize), old: (f32, f32, usize)) -> bool {
    // Within a screen-distance bucket, give the front rim priority.
    ((candidate.0 / 2.0) as u32, candidate.1, candidate.2) < ((old.0 / 2.0) as u32, old.1, old.2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ui114_hole_sliders_fit_narrow_inspector_before_picking() {
        for de in [true, false] {
            let mut tool = HoleTool { active: true, max_mm: 2000., ..Default::default() };
            let mut out = egui::Context::default().run_ui(Default::default(), |ui| {
                ui.set_width(215.);
                tool.controls(ui, None, de);
                assert!(ui.min_rect().width() <= 216., "{:?}", ui.min_rect());
            });
            out.textures_delta.clear();
            let labels = out.shapes.iter().filter_map(|s| match &s.shape {
                egui::Shape::Text(t) => Some(t.galley.text()),
                _ => None,
            }).collect::<Vec<_>>();
            assert!(labels.contains(&if de { "Krümmung folgen" } else { "Follow curvature" }));
        }
    }

    #[test]
    fn projected_rim_click_is_filtered_and_only_apply_dispatches_the_preview() {
        let positions = vec![
            [0., 0., 0.],
            [2., 0., 0.],
            [2., 2., 0.],
            [0., 2., 0.],
            [0., 0., 3.],
            [2., 0., 3.],
            [2., 2., 3.],
            [0., 2., 3.],
        ];
        let quads = vec![[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mesh = MeshBuffer {
            positions,
            quad_indices: Some(quads.clone()),
            revision: 3,
            ..Default::default()
        };
        let node = SceneNode {
            id: SceneNodeId(5),
            kind: SceneNodeKind::Mesh,
            name: "Two rims".into(),
            visible: true,
            locked: false,
            vertex_count: 8,
            triangle_count: 8,
            bounds_mm: [[0.; 3], [2., 2., 3.]],
            transform: [
                [1., 0., 0., 0.],
                [0., 1., 0., 0.],
                [0., 0., 1., 0.],
                [0., 0., 0., 1.],
            ],
        };
        let camera = OrbitCamera {
            orientation: [1., 0., 0., 0.],
            target: [1., 1., 0.],
            distance: 18.,
            ..Default::default()
        };
        let mut tool = HoleTool {
            active: true,
            max_mm: 6.0,
            key: Some(MeshKey {
                project: 7,
                node: node.id,
                revision: 3,
                buffer: mesh.positions.as_ptr() as usize,
            }),
            rims: Some(hole_patch::boundary_rims(
                &mesh.positions,
                &mesh.indices,
                &quads,
            )),
            ..Default::default()
        };
        let input = |events| egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(900., 650.))),
            events,
            ..Default::default()
        };
        let press = |pos| {
            let mut events = vec![egui::Event::PointerMoved(pos)];
            for pressed in [true, false] {
                events.push(egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                });
            }
            input(events)
        };
        let ctx = egui::Context::default();
        let mut rect = Rect::NOTHING;
        let mut viewport_frame = |tool: &mut HoleTool, event: Option<Pos2>| {
            let mut output = ctx.run_ui(event.map_or_else(|| input(vec![]), press), |ui| {
                let (r, response) =
                    ui.allocate_exact_size(egui::vec2(600., 500.), egui::Sense::click_and_drag());
                rect = r;
                tool.viewport(&ui.painter_at(r), &response, &camera, &node, &mesh);
            });
            output.textures_delta.clear();
            (rect, output)
        };
        let (rect, _) = viewport_frame(&mut tool, None);
        let pos =
            project_to_screen(&camera, rect, rect.width() / rect.height(), [1., 0., 3.]).unwrap();
        viewport_frame(&mut tool, Some(pos));
        assert!(tool.preview.is_none(), "8 mm rim is above the 6 mm limit");
        tool.max_mm = 9.0;
        let (_, output) = viewport_frame(&mut tool, Some(pos));
        assert_eq!(tool.rim().unwrap().vertices, [4, 5, 6, 7]);
        assert_eq!(
            tool.preview
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap()
                .triangles
                .len(),
            2
        );
        assert!(
            output
                .shapes
                .iter()
                .any(|s| matches!(&s.shape, Shape::Path(p) if p.fill.a() > 0))
        );
        assert!(mesh.indices.is_empty());

        let mut commands = Vec::new();
        let ribbon = egui::Context::default();
        ribbon.run_ui(input(vec![]), |ui| {
            tool.controls(ui, Some(&mesh), true);
        }).textures_delta.clear();
        assert!(commands.is_empty());
        assert!(tool.apply(&mesh, &mut commands));
        assert!(
            matches!(commands.as_slice(), [UiCommand::Mesh(MeshCmd::FillSelectedHole {
            target: SceneNodeId(5), project_epoch: 7, revision: 3, preview_center: None, rim, ..
        })] if rim.iter().map(|(i, _)| *i).eq([4, 5, 6, 7]))
        );
        assert!(tool.preview.is_none());
    }
}
