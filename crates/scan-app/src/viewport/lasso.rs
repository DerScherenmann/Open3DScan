use super::surface::Surface;
use egui::{Pos2, Rect};
use scan_api::MeshBuffer;
use scan_compute::OrbitCamera;

#[derive(Clone, Copy)]
struct Vertex {
    screen: Pos2,
    xy: egui::Vec2,
    depth: f32,
}

/// Test a candidate at its exact projection, including faces that straddle
/// the eye plane. Translating each corner relative to the ray at that corner's
/// depth gives perspective-correct signed area weights before division.
fn occludes([a, b, c]: [Vertex; 3], sample: Vertex, near: f32) -> bool {
    let ray = sample.xy / sample.depth;
    let offset = |v: Vertex| v.xy - ray * v.depth;
    let cross = |a: egui::Vec2, b: egui::Vec2| a.x * b.y - a.y * b.x;
    let (pa, pb, pc) = (offset(a), offset(b), offset(c));
    let u = cross(pb, pc);
    let v = cross(pc, pa);
    let w = cross(pa, pb);
    let sum = u + v + w;
    let tolerance = sum.abs() * 1e-6;
    if sum == 0. || (u.min(v).min(w) < -tolerance && u.max(v).max(w) > tolerance) {
        return false;
    }
    let depth = (u * a.depth + v * b.depth + w * c.depth) / sum;
    depth >= near && depth < sample.depth * (1. - 8. * f32::EPSILON)
}

pub(super) fn select(
    mesh: &MeshBuffer,
    _surface: &Surface,
    camera: &OrbitCamera,
    model: [[f32; 4]; 4],
    rect: Rect,
    path: &[Pos2],
) -> Vec<usize> {
    use scan_compute::camera::{mat4_mul, mat4_mul_vec4};
    let bounds = Rect::from_points(path).intersect(rect);
    if path.len() < 3 || !bounds.is_positive() || path.iter().any(|p| !p.is_finite()) {
        return Vec::new();
    }
    let mvp = mat4_mul(camera.view_proj(rect.aspect_ratio()), model);
    // Rasterize at candidate vertices, not rounded pixel centers. This keeps
    // subpixel gaps and sloping surfaces intact. Tiles only narrow the search;
    // they never share a depth value. Bound the grid even on a large display.
    let tile = (bounds.size().max_elem() / 1024.).max(1.);
    let cell = |p: Pos2| {
        let d = (p - bounds.min) / tile;
        (d.x as usize, d.y as usize)
    };
    let (cols, rows) = cell(bounds.max);
    let stride = cols + 1;
    let mut heads = vec![usize::MAX; stride * (rows + 1)];
    let center = rect.center();
    let scale = rect.size() * 0.5;
    let mut projected = Vec::with_capacity(mesh.positions.len());
    let mut next = vec![usize::MAX; mesh.positions.len()];
    let mut selected = Vec::new();
    for (i, &[x, y, z]) in mesh.positions.iter().enumerate() {
        let [x, y, _, w] = mat4_mul_vec4(mvp, [x, y, z, 1.]);
        let xy = scale * egui::vec2(x, -y);
        let p = center + xy / w;
        projected.push(Vertex {
            screen: p,
            xy,
            depth: w,
        });
        if (camera.near..camera.far).contains(&w)
            && bounds.contains(p)
            && super::picking::point_in_polygon(p, path)
        {
            let (col, row) = cell(p);
            next[i] = std::mem::replace(&mut heads[row * stride + col], i);
            selected.push(i);
        }
    }
    if selected.is_empty() {
        return selected;
    }
    let quads = mesh
        .quad_indices
        .iter()
        .flatten()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]);
    let mut hidden = vec![false; mesh.positions.len()];
    for ids in mesh.indices.iter().copied().chain(quads) {
        let [Some(&a), Some(&b), Some(&c)] = ids.map(|i| projected.get(i as usize)) else {
            continue;
        };
        let nearest = a.depth.min(b.depth).min(c.depth);
        if a.depth.max(b.depth).max(c.depth) < camera.near {
            continue;
        }
        // A triangle crossing the eye plane has no finite projected box.
        let bbox = if nearest <= 0. {
            bounds
        } else {
            Rect::from_points(&[a.screen, b.screen, c.screen]).intersect(bounds)
        };
        if bbox.is_negative() {
            continue;
        }
        let (left, top) = cell(bbox.min);
        let (right, bottom) = cell(bbox.max);
        for row in top..=bottom {
            for col in left..=right {
                let mut index = heads[row * stride + col];
                while index != usize::MAX {
                    let i = index;
                    index = next[i];
                    let sample = projected[i];
                    if !hidden[i]
                        && sample.depth > nearest
                        && bbox.contains(sample.screen)
                        && !ids.contains(&(i as u32))
                        && occludes([a, b, c], sample, camera.near)
                    {
                        hidden[i] = true;
                    }
                }
            }
        }
    }
    selected.retain(|&i| !hidden[i]);
    selected
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{pos2, vec2};
    use scan_compute::camera::identity_mat4;

    fn selected(mesh: &MeshBuffer, path: &[Pos2]) -> Vec<usize> {
        let camera = OrbitCamera {
            target: [20., 0., 0.],
            orientation: [1., 0., 0., 0.],
            distance: 100.,
            fov_y_rad: std::f32::consts::FRAC_PI_2,
            ..Default::default()
        };
        let mut model = identity_mat4();
        model[3][0] = 20.;
        let rect = Rect::from_min_size(pos2(40., 10.), vec2(300., 200.));
        select(mesh, &Surface::new(mesh), &camera, model, rect, path)
    }

    #[test]
    fn thin_front_quad_occludes_rear_even_on_diagonal_and_outside_path() {
        let mesh = MeshBuffer {
            positions: vec![
                [-30., -30., 0.02],
                [30., -30., 0.02],
                [30., 30., 0.02],
                [-30., 30., 0.02],
                [0., 0., 0.],
                [2., 3., 0.],
                [-2., -2., 0.],
                [1., 1., 0.04],
                [2., 1., 0.04],
                [1., 2., 0.04],
            ],
            indices: vec![[4, 5, 6], [7, 8, 9]],
            quad_indices: Some(vec![[0, 1, 2, 3]]),
            ..Default::default()
        };
        let path = [
            pos2(180., 100.),
            pos2(200., 100.),
            pos2(200., 120.),
            pos2(180., 120.),
        ];
        assert_eq!(selected(&mesh, &path), [7, 8, 9]);
    }

    #[test]
    fn face_crossing_eye_plane_still_occludes_in_front_of_near_clip() {
        let mesh = MeshBuffer {
            positions: vec![
                [-20., -20., 50.],
                [20., -20., 50.],
                [0., 20., 110.],
                [0., 0., 0.],
                [1., 0., 0.],
                [0., 1., 0.],
            ],
            indices: vec![[0, 1, 2], [3, 4, 5]],
            ..Default::default()
        };
        let path = [
            pos2(180., 100.),
            pos2(200., 100.),
            pos2(200., 120.),
            pos2(180., 120.),
        ];
        assert!(selected(&mesh, &path).is_empty());
    }

    #[test]
    fn transformed_triangle_inside_concave_path() {
        let mesh = MeshBuffer {
            positions: vec![[-5., 5., 0.], [5., 5., 0.], [5., -5., 0.]],
            indices: vec![[0, 1, 2]],
            ..Default::default()
        };
        let path = [
            pos2(180., 100.),
            pos2(200., 100.),
            pos2(200., 110.),
            pos2(190., 110.),
            pos2(190., 120.),
            pos2(180., 120.),
        ];
        assert_eq!(selected(&mesh, &path), [0, 1]);
        assert!(selected(&mesh, &path[..2]).is_empty());
    }
}
