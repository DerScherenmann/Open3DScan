use egui::{Pos2, Rect};
use scan_api::MeshBuffer;
use scan_compute::OrbitCamera;

type V = [f32; 3];
type Model = [[f32; 4]; 4];
type Sample = (V, V);

fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: V, b: V) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: V) -> Option<V> {
    let len = dot(a, a).sqrt();
    (len > 0. && len.is_finite()).then(|| a.map(|x| x / len))
}

// Keep the mesh's existing spatial order. A bottom-up tree over short runs of
// faces avoids sorting or duplicating mesh data on entry to the editor.
const RUN: usize = 16;
#[derive(Clone, Copy)]
struct Bounds {
    min: V,
    max: V,
}
impl Bounds {
    fn include(&mut self, p: V) {
        for (i, x) in p.into_iter().enumerate() {
            self.min[i] = self.min[i].min(x);
            self.max[i] = self.max[i].max(x);
        }
    }
    fn intersects(self, o: V, d: V, mut lo: f32, mut hi: f32) -> bool {
        for i in 0..3 {
            if d[i] == 0. {
                if o[i] < self.min[i] || o[i] > self.max[i] {
                    return false;
                }
                continue;
            }
            let a = (self.min[i] - o[i]) / d[i];
            let b = (self.max[i] - o[i]) / d[i];
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
            if lo > hi {
                return false;
            }
        }
        true
    }
}

pub(super) struct Surface {
    tree: Vec<Bounds>,
    count: usize,
}
fn triangle(mesh: &MeshBuffer, i: usize) -> [usize; 3] {
    if let Some(t) = mesh.indices.get(i) {
        return t.map(|x| x as usize);
    }
    let j = i - mesh.indices.len();
    let [a, b, c, d] = mesh.quad_indices.as_ref().unwrap()[j / 2];
    (if j.is_multiple_of(2) {
        [a, b, c]
    } else {
        [a, c, d]
    })
    .map(|x| x as usize)
}
impl Surface {
    pub(super) fn new(mesh: &MeshBuffer) -> Self {
        let count = mesh.indices.len() + mesh.quad_indices.as_ref().map_or(0, |q| q.len() * 2);
        let leaves = count.div_ceil(RUN).next_power_of_two();
        let mut tree = vec![
            Bounds {
                min: [f32::INFINITY; 3],
                max: [f32::NEG_INFINITY; 3]
            };
            2 * leaves
        ];
        for i in 0..count {
            for idx in triangle(mesh, i) {
                if let Some(&p) = mesh.positions.get(idx) {
                    tree[leaves + i / RUN].include(p);
                }
            }
        }
        for i in (1..leaves).rev() {
            for child in [i * 2, i * 2 + 1] {
                let b = tree[child];
                if b.min[0] <= b.max[0] {
                    tree[i].include(b.min);
                    tree[i].include(b.max);
                }
            }
        }
        Self { tree, count }
    }
    // Cast in mesh coordinates; ray parameter is camera depth in mm. Keep the
    // original surface orientation (never flip a rear normal toward the eye).
    pub(super) fn hit(
        &self,
        mesh: &MeshBuffer,
        cam: &OrbitCamera,
        model: Model,
        rect: Rect,
        pos: Pos2,
    ) -> Option<(Sample, f32)> {
        if !rect.contains(pos) {
            return None;
        }
        let [x, y, z, t] = model.map(|[a, b, c, _]| [a, b, c]);
        let inverse = [cross(y, z), cross(z, x), cross(x, y)];
        let det = dot(x, inverse[0]);
        if det.abs() < 1e-10 {
            return None;
        }
        let local = |v: V| inverse.map(|row| dot(row, v) / det);
        let focal = 0.5 * rect.height() / (0.5 * cam.fov_y_rad).tan();
        let uv = (pos - rect.center()) / focal;
        let (right, up, back) = (cam.right(), cam.up(), cam.back());
        let offset = |i: usize| right[i] * uv.x - up[i] * uv.y;
        let eye = sub(cam.eye(), t);
        let (o, d) = if cam.orthographic {
            (local(std::array::from_fn(|i| eye[i] + offset(i) * cam.distance)), local(back.map(|x| -x)))
        } else {
            (local(eye), local(std::array::from_fn(|i| offset(i) - back[i])))
        };
        let mut best = cam.far;
        let mut result = None;
        let leaves = self.tree.len() / 2;
        let mut node = 1usize;
        loop {
            let b = self.tree[node];
            if b.min[0] <= b.max[0] && b.intersects(o, d, cam.near, best) {
                if node < leaves {
                    node *= 2;
                    continue;
                }
                let start = (node - leaves) * RUN;
                for i in start..(start + RUN).min(self.count) {
                    let ids = triangle(mesh, i);
                    let [Some(&a), Some(&b), Some(&c)] = ids.map(|j| mesh.positions.get(j)) else {
                        continue;
                    };
                    let e = sub(b, a);
                    let f = sub(c, a);
                    let h = cross(d, f);
                    let den = dot(e, h);
                    if den == 0. {
                        continue;
                    }
                    let s = sub(o, a);
                    let u = dot(s, h) / den;
                    let q = cross(s, e);
                    let v = dot(d, q) / den;
                    if u < -1e-6 || v < -1e-6 || u + v > 1.000001 {
                        continue;
                    }
                    let depth = dot(f, q) / den;
                    if !(cam.near..best).contains(&depth) {
                        continue;
                    }
                    let normal = match ids.map(|j| mesh.normals.get(j)) {
                        [Some(a), Some(b), Some(c)] => unit(std::array::from_fn(|i| {
                            a[i] * (1. - u - v) + b[i] * u + c[i] * v
                        })),
                        _ => None,
                    }
                    .or_else(|| unit(cross(e, f)));
                    if let Some(n) = normal {
                        best = depth;
                        result = Some((
                            (std::array::from_fn(|i| o[i] + depth * d[i]), n),
                            focal / if cam.orthographic { cam.distance } else { depth },
                        ));
                    }
                }
            }
            // Next sibling, or climb until there is an unvisited right branch.
            while node % 2 == 1 {
                node /= 2;
            }
            if node == 0 {
                break;
            }
            node += 1;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_compute::camera::identity_mat4;
    #[test]
    fn nearest_surface_in_local_mm_including_quads() {
        let cam = OrbitCamera {
            target: [3., 4., 0.],
            orientation: [1., 0., 0., 0.],
            distance: 50.,
            ..Default::default()
        };
        let mut model = identity_mat4();
        model[3] = [2., 4., 1., 1.];
        let rect = Rect::from_min_size(egui::pos2(7., 20.), egui::vec2(600., 400.));
        let mesh = MeshBuffer {
            positions: vec![
                [-10., -10., 0.],
                [10., -10., 0.],
                [0., 10., 0.],
                [-4., -4., 2.],
                [4., -4., 2.],
                [4., 4., 2.],
                [-4., 4., 2.],
            ],
            // Span multiple tree leaves, including a degenerate run and
            // a partially filled final level containing the nearest face.
            indices: std::iter::once([0, 1, 2])
                .chain(std::iter::repeat_n([0, 0, 0], 32))
                .collect(),
            quad_indices: Some(vec![[3, 4, 5, 6]]),
            ..Default::default()
        };
        let surface = Surface::new(&mesh);
        let ((p, n), scale) = surface
            .hit(&mesh, &cam, model, rect, rect.center())
            .expect("center hits close quad, not rear triangle");
        assert_eq!(p, [1., 0., 2.]);
        assert_eq!(n, [0., 0., 1.]);
        let offset =
            super::super::picking::project_to_screen(&cam, rect, rect.aspect_ratio(), [4., 4., 3.])
                .unwrap();
        assert!((scale - offset.distance(rect.center())).abs() < 0.001);
        assert!(surface.hit(&mesh, &cam, model, rect, rect.min).is_none());
        let parallel = OrbitCamera {orthographic:true, ..cam};
        let cursor = super::super::picking::project_to_screen(&parallel, rect, rect.aspect_ratio(), [4.,4.,0.]).unwrap();
        let ((point,_), px) = surface.hit(&mesh, &parallel, model, rect, cursor).unwrap();
        assert!((point[0]-2.).abs()<1e-4 && (point[2]-2.).abs()<1e-4);
        assert!((px-cursor.distance(rect.center())).abs()<0.001);
    }
}
