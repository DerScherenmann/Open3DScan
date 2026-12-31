//! Orthographic navigation overlay. Directions name the eye side, not the viewing ray.
use egui::{Color32, Pos2, Rect, Response, Vec2};
use scan_compute::OrbitCamera;

type Direction = [i8; 3];

fn directions() -> impl Iterator<Item = Direction> {
    (0..27i8)
        .filter(|&i| i != 13)
        .map(|i| [i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1])
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn snap(cam: &mut OrbitCamera, dir: Direction) {
    let up = if dir[0] == 0 && dir[1] == 0 {
        [0., 1., 0.]
    } else {
        [0., 0., 1.]
    };
    let mut view = OrbitCamera::default();
    view.set_look_at(dir.map(|c| f32::from(c) * 100.), [0.; 3], up, 1.);
    cam.orientation = view.orientation;
}

struct Facet {
    dir: Direction,
    points: Vec<Pos2>,
    center: Pos2,
    facing: f32,
}

fn facets(rect: Rect, cam: &OrbitCamera) -> Vec<Facet> {
    // Each of the 8 corners contributes 3 vertices. The same supporting planes
    // define the visible polygon and its exact pointer target, even under roll.
    const K: f32 = 0.56;
    let (right, up, back) = (cam.right(), cam.up(), cam.back());
    let verts: [[f32; 3]; 24] = std::array::from_fn(|i| {
        std::array::from_fn(|a| {
            let size = if a == i % 3 { 1. } else { K };
            if (i / 3) & (1 << a) == 0 { -size } else { size }
        })
    });
    directions()
        .filter_map(|dir| {
            let n = dir.map(f32::from);
            let k = dot(n, n);
            let facing = dot(n, back) / k.sqrt();
            if facing <= 0.0001 {
                return None;
            }
            let mut points: Vec<_> = verts
                .iter()
                .copied()
                .filter(|&v| dot(n, v) >= 1. + (k - 1.) * K - 0.0001)
                .map(|v| {
                    rect.center() + Vec2::new(dot(v, right), -dot(v, up)) * (rect.width() * 0.36)
                })
                .collect();
            let center = (points.iter().fold(Vec2::ZERO, |s, p| s + p.to_vec2())
                / points.len() as f32)
                .to_pos2();
            let angle = |p: &Pos2| (*p - center).angle();
            points.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
            Some(Facet {
                dir,
                points,
                center,
                facing,
            })
        })
        .collect()
}

fn hit(faces: &[Facet], p: Pos2) -> Option<Direction> {
    faces
        .iter()
        .find(|f| super::picking::point_in_polygon(p, &f.points))
        .map(|f| f.dir)
}

fn label(dir: Direction) -> String {
    dir.into_iter()
        .zip(['X', 'Y', 'Z'])
        .filter(|(s, _)| *s != 0)
        .map(|(s, a)| format!("{}{a}", if s < 0 { "−" } else { "+" }))
        .collect::<Vec<_>>()
        .join("  ")
}

pub(super) struct Cube {
    rect: Rect,
    response: Option<Response>,
}

impl Cube {
    pub(super) fn new(ui: &egui::Ui, canvas: &Response, area: Rect, top: f32) -> Self {
        let size = 136_f32
            .min(area.width() * 0.38)
            .min((area.height() - top) * 0.45);
        let rect = Rect::from_min_size(
            area.right_top() + Vec2::new(-size - 8., top),
            Vec2::splat(size),
        );
        let response = (size >= 76.).then(|| {
            ui.interact(
                rect,
                canvas.id.with("view_cube"),
                egui::Sense::click_and_drag(),
            )
        });
        Self { rect, response }
    }

    pub(super) fn input(&self, cam: &mut OrbitCamera) -> bool {
        let Some(r) = &self.response else {
            return false;
        };
        if (r.clicked() || r.secondary_clicked())
            && let Some(p) = r.interact_pointer_pos()
            && let Some(dir) = hit(&facets(self.rect, cam), p)
        {
            snap(
                cam,
                if r.secondary_clicked() {
                    dir.map(|v| -v)
                } else {
                    dir
                },
            );
            r.ctx.request_repaint();
            return true;
        }
        false
    }

    pub(super) fn paint(&self, ui: &egui::Ui, cam: &OrbitCamera) {
        let Some(r) = &self.response else { return };
        let painter = ui.painter_at(self.rect);
        let faces = facets(self.rect, cam);
        let hover = r.hover_pos().and_then(|p| hit(&faces, p));
        if let Some(dir) = hover {
            r.clone()
                .on_hover_cursor(egui::CursorIcon::PointingHand)
                .on_hover_text(label(dir));
        }
        let colors = [
            Color32::from_rgb(255, 132, 126),
            Color32::from_rgb(108, 235, 156),
            Color32::from_rgb(115, 192, 255),
        ];
        for f in faces {
            let active = Some(f.dir) == hover;
            let face = f.dir.iter().filter(|&&c| c != 0).count() == 1;
            let shade = (f.facing * 28.) as u8 + if face { 19 } else { 44 };
            let fill = if active {
                Color32::from_rgb(0, 177, 229)
            } else {
                Color32::from_rgb(shade, shade + 14, shade + 31)
            };
            painter.add(egui::Shape::convex_polygon(
                f.points,
                fill,
                egui::Stroke::new(1., Color32::from_rgb(10, 21, 34)),
            ));
            if face && f.facing > 0.43 {
                let axis = f.dir.iter().position(|&s| s != 0).unwrap();
                let font = (self.rect.width() * 0.13 * f.facing.sqrt()).clamp(9., 16.);
                painter.text(
                    f.center,
                    egui::Align2::CENTER_CENTER,
                    label(f.dir),
                    egui::FontId::monospace(font),
                    if active { Color32::BLACK } else { colors[axis] },
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_face_bevel_and_corner_centres_snap_without_moving_pivot() {
        let mut cam = OrbitCamera {
            target: [7., -3., 25.],
            distance: 876.,
            ..Default::default()
        };
        let rect = Rect::from_min_size(Pos2::ZERO, Vec2::splat(136.));
        let mut counts = [0; 4];
        for d in directions() {
            snap(&mut cam, d);
            let n = d.iter().filter(|&&c| c != 0).count();
            counts[n] += 1;
            assert!(dot(cam.back(), d.map(f32::from)) > (n as f32).sqrt() - 0.00001);
            assert_eq!(cam.target, [7., -3., 25.]);
            assert_eq!(cam.distance, 876.);
            let faces = facets(rect, &cam);
            assert_eq!(hit(&faces, rect.center()), Some(d));
            for f in faces.iter() {
                assert_eq!(hit(&faces, f.center), Some(f.dir));
                assert!(f.points.iter().all(|&p| rect.contains(p)));
            }
        }
        assert_eq!(counts, [0, 6, 12, 8]);
        snap(&mut cam, [0, 0, 1]);
        assert!(cam.right()[0] > 0.999 && cam.up()[1] > 0.999);
        snap(&mut cam, [0, -1, 0]);
        assert!(cam.right()[0] > 0.999 && cam.up()[2] > 0.999);
    }

    #[test]
    fn bevel_click_does_not_pick_a_point() {
        let ctx = egui::Context::default();
        let mut cam = OrbitCamera::default();
        snap(&mut cam, [0, 0, 1]);
        let mut pos = Pos2::ZERO;
        let mut snapped = false;
        for down in [None, Some(true), Some(false)] {
            let mut input = egui::RawInput::default();
            if let Some(pressed) = down {
                input.events.push(egui::Event::PointerMoved(pos));
                input.events.push(egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                });
            }
            let mut out = ctx.run_ui(input, |ui| {
                let (r, canvas) =
                    ui.allocate_exact_size(Vec2::splat(450.), egui::Sense::click_and_drag());
                let cube = Cube::new(ui, &canvas, r, 8.);
                if down.is_none() {
                    pos = facets(cube.rect, &cam)
                        .iter()
                        .find(|f| f.dir == [1, 0, 1])
                        .unwrap()
                        .center;
                }
                snapped |= cube.input(&mut cam);
                cube.paint(ui, &cam);
                assert!(!canvas.clicked());
            });
            out.textures_delta.clear();
        }
        assert!(snapped && cam.back()[0] > 0.70 && cam.back()[2] > 0.70);
    }
}
