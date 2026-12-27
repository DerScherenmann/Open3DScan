//! Preview locally; the worker accepts only one outstanding edit.
use super::{ViewportWidget, picking::hit_test_points};
use crate::theme::{ACCENT_CYAN, STATUS_RED};
use egui::{PointerButton::Primary, Pos2, Rect};
use scan_api::{AppStateSnapshot, EditCmd, ScannerBackend, SceneNodeId, SelectionTool, UiCommand};

pub(super) struct Stroke {
    target: SceneNodeId,
    epoch: u64,
    revision: u64,
    rect: Rect,
    radius: f32,
    additive: bool,
    pub(super) deselect: bool,
    path: Vec<Pos2>,
}

impl Stroke {
    pub(super) fn paint(&self, painter: &egui::Painter) {
        let color = if self.deselect {
            ACCENT_CYAN
        } else {
            STATUS_RED
        }
        .gamma_multiply(0.18);
        if self.path.len() > 1 {
            painter.add(egui::Shape::line(
                self.path.clone(),
                egui::Stroke::new(self.radius * 2., color),
            ));
        }
        painter.circle_filled(self.path[0], self.radius, color);
    }

    // Broad phase in small overlapping chunks, then exact distance to the swept disc.
    // Project each cloud point just once, even when the path crosses itself.
    fn mask(&self) -> impl Fn(Pos2) -> bool + '_ {
        let bounds = Rect::from_points(&self.path).expand(self.radius);
        let chunks: Vec<_> = (0..self.path.len())
            .step_by(16)
            .map(|start| {
                let points = &self.path[start..(start + 17).min(self.path.len())];
                (Rect::from_points(points).expand(self.radius), points)
            })
            .collect();
        let r2 = self.radius * self.radius;
        move |p| {
            bounds.contains(p)
                && chunks.iter().any(|(rect, points)| {
                    rect.contains(p)
                        && (p.distance_sq(points[0]) <= r2
                            || points.windows(2).any(|pair| {
                                let v = pair[1] - pair[0];
                                let t = ((p - pair[0]).dot(v) / v.length_sq()).clamp(0., 1.);
                                p.distance_sq(pair[0] + v * t) <= r2
                            }))
                })
        }
    }
}

impl ViewportWidget {
    pub(super) fn update_brush(
        &mut self,
        response: &egui::Response,
        snap: &AppStateSnapshot,
        backend: &dyn ScannerBackend,
        target: Option<SceneNodeId>,
        shift: bool,
        commands: &mut Vec<UiCommand>,
    ) {
        let previous = self.brush.take();
        let SelectionTool::Brush { radius_px } = snap.selection_tool else {
            return;
        };
        let Some(target) = target else { return };
        let Some(buf) = backend.point_cloud_buffer(target) else {
            return;
        };
        let (pressed, down, focused) = response.ctx.input(|i| {
            (
                i.pointer.button_pressed(Primary),
                i.pointer.button_down(Primary),
                i.focused,
            )
        });
        if !focused
            || snap.active_job.is_some()
            || commands.iter().any(|c| matches!(c, UiCommand::Edit(_)))
        {
            return;
        }
        let finished = response.drag_stopped_by(Primary) || response.clicked_by(Primary);
        let Some(pos) = response.interact_pointer_pos() else {
            return;
        };
        let rect = response.rect;
        let mut stroke = if pressed && (response.is_pointer_button_down_on() || finished) {
            Stroke {
                target,
                epoch: snap.project_epoch,
                revision: buf.revision,
                rect,
                radius: radius_px,
                additive: self.selection_additive || shift,
                deselect: shift,
                path: vec![pos],
            }
        } else if let Some(s) = previous
            && s.target == target
            && s.epoch == snap.project_epoch
            && s.revision == buf.revision
            && s.rect == rect
            && s.radius == radius_px
        {
            s
        } else {
            return;
        };
        if stroke.path.last() != Some(&pos) {
            stroke.path.push(pos);
        }
        if !finished {
            if down {
                self.brush = Some(stroke);
            }
            return;
        }
        let Some(node) = snap.scene.iter().find(|n| n.id == target && n.visible) else {
            return;
        };
        let indices = hit_test_points(
            &self.main_pane.camera,
            rect,
            rect.aspect_ratio(),
            node.transform,
            &buf.positions,
            stroke.mask(),
        );
        if !indices.is_empty() || !stroke.additive {
            commands.push(UiCommand::Edit(EditCmd::SelectPoints {
                target,
                indices,
                additive: stroke.additive,
                deselect: stroke.deselect,
            }));
        }
    }
}
