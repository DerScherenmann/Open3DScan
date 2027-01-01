//! Select by face connectivity, never by spatial proximity across a thin wall.
use scan_api::MeshBuffer;

type V = [f64; 3];
fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross([a, b, c]: V, [x, y, z]: V) -> V {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}
fn unit(a: V) -> Option<V> {
    let len = dot(a, a).sqrt();
    (len > 0. && len.is_finite()).then(|| a.map(|x| x / len))
}

// Match the picker’s quad diagonal. Store only incident face IDs, not a
// second copy of the positions, triangles or an edge hash table.
struct Topology<'a> {
    mesh: &'a MeshBuffer,
    offsets: Vec<usize>,
    incident: Vec<u32>,
}
impl Topology<'_> {
    fn ids(&self, id: u32) -> [usize; 3] {
        let i = id as usize;
        if let Some(t) = self.mesh.indices.get(i) {
            return t.map(|x| x as usize);
        }
        let j = i - self.mesh.indices.len();
        let [a, b, c, d] = self.mesh.quad_indices.as_ref().unwrap()[j / 2];
        (if j.is_multiple_of(2) {
            [a, b, c]
        } else {
            [a, c, d]
        })
        .map(|x| x as usize)
    }
    fn pos(&self, i: usize) -> V {
        self.mesh.positions[i].map(f64::from)
    }
    fn normal(&self, id: u32) -> Option<V> {
        let [a, b, c] = self.ids(id).map(|i| self.pos(i));
        unit(cross(sub(b, a), sub(c, a)))
    }
    fn build(mesh: &MeshBuffer, p: V, n: V, tol: f64) -> Option<(Topology<'_>, u32)> {
        let count = u32::try_from(
            mesh.indices.len() + mesh.quad_indices.as_ref().map_or(0, |q| q.len() * 2),
        )
        .ok()?;
        let mut graph = Topology {
            mesh,
            offsets: vec![0; mesh.positions.len() + 1],
            incident: vec![0; 3 * count as usize],
        };
        let mut seed = None;
        let mut ambiguous = false;
        let mut alignment = 0.;
        let mut best = tol.max(1e-5);
        for id in 0..count {
            let ids = graph.ids(id);
            for i in ids {
                if i >= mesh.positions.len() {
                    return None;
                }
                graph.offsets[i] += 1;
            }
            // Only test faces whose bounding box contains the pick within tolerance.
            let [a, b, c] = ids.map(|i| graph.pos(i));
            if (0..3).any(|k| {
                p[k] < a[k].min(b[k]).min(c[k]) - best || p[k] > a[k].max(b[k]).max(c[k]) + best
            }) {
                continue;
            }
            let Some(face) = graph.normal(id) else {
                continue;
            };
            let dist = dot(sub(p, a), face).abs();
            if dist <= best + 1e-6
                && [(a, b), (b, c), (c, a)]
                    .into_iter()
                    .all(|(x, y)| dot(cross(sub(y, x), sub(p, x)), face) >= -1e-6)
            {
                // Adjacent triangles can tie on an edge, but disjoint layers
                // at the same depth cannot be resolved from a point and normal.
                if dist + 1e-6 < best {
                    ambiguous = false;
                } else if let Some(other) = seed {
                    ambiguous |= !graph.ids(other).iter().any(|i| ids.contains(i));
                }
                // Smooth vertex normals can lean towards the wall on a cap.
                // Use alignment only to break ties, never to skip a nearer surface.
                let score = dot(face, n).abs();
                if seed.is_none() || dist + 1e-6 < best || score > alignment {
                    seed = Some(id);
                    alignment = score;
                }
                best = best.min(dist);
            }
        }
        if ambiguous || alignment < 0.7 {
            return None;
        }
        let seed = seed?;
        let mut total = 0;
        for end in &mut graph.offsets {
            total += *end;
            *end = total;
        }
        for id in 0..count {
            for i in graph.ids(id) {
                graph.offsets[i] -= 1;
                graph.incident[graph.offsets[i]] = id;
            }
        }
        Some((graph, seed))
    }
    fn vertices(&self, faces: &[u32]) -> Vec<usize> {
        let mut seen = vec![false; self.mesh.positions.len()];
        let mut ids = Vec::new();
        for i in faces.iter().flat_map(|&f| self.ids(f)) {
            if !seen[i] {
                seen[i] = true;
                ids.push(i);
            }
        }
        ids
    }
    fn grow(&self, seed: u32, min_dot: f64, accept: impl Fn(u32, V) -> bool) -> Vec<u32> {
        let mut visited = vec![false; self.incident.len() / 3];
        let mut faces = vec![seed];
        visited[seed as usize] = true;
        let mut cursor = 0;
        while cursor < faces.len() {
            let id = faces[cursor];
            cursor += 1;
            let normal = self.normal(id).unwrap();
            let [a, b, c] = self.ids(id);
            for (i, j) in [(a, b), (b, c), (c, a)] {
                // Avoid repeatedly scanning a whole fan at a cap's center.
                let degree = |k: usize| self.offsets[k + 1] - self.offsets[k];
                let (i, j) = if degree(i) <= degree(j) {
                    (i, j)
                } else {
                    (j, i)
                };
                for &next in &self.incident[self.offsets[i]..self.offsets[i + 1]] {
                    if !visited[next as usize]
                        && self.ids(next).contains(&j)
                        && self
                            .normal(next)
                            .is_some_and(|m| dot(normal, m) > min_dot && accept(next, m))
                    {
                        visited[next as usize] = true;
                        faces.push(next);
                    }
                }
            }
        }
        faces
    }
}

// Cylinder face normals span a plane. Its normal is the smallest eigenvector
// of sum(n nᵀ), equivalently the largest of the cofactor matrix. Require two
// resolved directions and little out-of-plane energy (not a sphere or plane).
fn axis(graph: &Topology<'_>, faces: &[u32]) -> Option<V> {
    if faces.len() < 6 {
        return None;
    }
    let mut scatter = [[0.; 3]; 3];
    for &f in faces {
        let n = graph.normal(f)?;
        for i in 0..3 {
            for j in 0..3 {
                scatter[i][j] += n[i] * n[j] / faces.len() as f64;
            }
        }
    }
    let [a, b, c] = scatter;
    let cof = [cross(b, c), cross(c, a), cross(a, b)];
    let mut dir = cof
        .into_iter()
        .max_by(|&u, &v| dot(u, u).total_cmp(&dot(v, v)))?;
    for _ in 0..8 {
        dir = unit(cof.map(|row| dot(row, dir)))?;
    }
    let strength = dot(dir, cof.map(|row| dot(row, dir)));
    let noise = dot(dir, scatter.map(|row| dot(row, dir)));
    (strength > 0.065 && noise < 0.15 * strength).then_some(dir)
}

struct Cylinder {
    origin: V,
    axis: V,
    radius: f64,
}
impl Cylinder {
    // Fit the projected positions independently of shading normals. Centering
    // eliminates the constant in x²+y² = 2 cx x + 2 cy y + k.
    fn fit(graph: &Topology<'_>, ids: &[usize], axis: V) -> Option<Self> {
        let mut mean = [0.; 3];
        for &i in ids {
            let p = graph.pos(i);
            for j in 0..3 {
                mean[j] += p[j];
            }
        }
        let mean = mean.map(|v| v / ids.len() as f64);
        let u = unit(cross(
            axis,
            if axis[0].abs() < 0.8 {
                [1., 0., 0.]
            } else {
                [0., 1., 0.]
            },
        ))?;
        let v = cross(axis, u);
        let (mut xx, mut xy, mut yy, mut xq, mut yq) = (0., 0., 0., 0., 0.);
        for &i in ids {
            let p = sub(graph.pos(i), mean);
            let (x, y) = (dot(p, u), dot(p, v));
            let q = x * x + y * y;
            xx += x * x;
            xy += x * y;
            yy += y * y;
            xq += x * q;
            yq += y * q;
        }
        let det = xx * yy - xy * xy;
        if det <= 1e-4 * (xx + yy).powi(2) {
            return None;
        }
        let cx = (yy * xq - xy * yq) / (2. * det);
        let cy = (xx * yq - xy * xq) / (2. * det);
        let origin = std::array::from_fn(|j| mean[j] + cx * u[j] + cy * v[j]);
        let radius = ((xx + yy) / ids.len() as f64 + cx * cx + cy * cy).sqrt();
        (radius > 0. && radius.is_finite()).then_some(Self {
            origin,
            axis,
            radius,
        })
    }
    fn radial(&self, p: V) -> V {
        let d = sub(p, self.origin);
        let h = dot(d, self.axis);
        sub(d, self.axis.map(|x| x * h))
    }
    fn contains(&self, p: V, tol: f64) -> bool {
        let r = self.radial(p);
        (dot(r, r).sqrt() - self.radius).abs() <= tol.min(0.1 * self.radius)
    }
}

/// Return the sorted vertex IDs of the picked cylindrical wall, or no IDs
/// if the connected surface does not constrain a single cylinder.
pub(super) fn select(
    mesh: &MeshBuffer,
    point: [f32; 3],
    normal: [f32; 3],
    tolerance_mm: f32,
) -> Vec<usize> {
    let Some(n) = unit(normal.map(f64::from)) else {
        return vec![];
    };
    let tol = f64::from(tolerance_mm);
    if !tol.is_finite() || tol <= 0. {
        return vec![];
    }
    let Some((graph, seed)) = Topology::build(mesh, point.map(f64::from), n, tol) else {
        return vec![];
    };
    // Stop at ordinary 45° chamfers. If the seed patch has no usable
    // axis, retry for coarse low-sided cylinders; never relax the fit tests.
    let Some((faces, axis, min_dot)) = [0.75, 0.6].into_iter().find_map(|limit| {
        let faces = graph.grow(seed, limit, |_, _| true);
        let dir = axis(&graph, &faces)?;
        Some((faces, dir, limit))
    }) else {
        return vec![];
    };
    let Some(model) = Cylinder::fit(&graph, &graph.vertices(&faces), axis) else {
        return vec![];
    };
    // Traverse again with a fixed model, so rejected faces cannot serve as
    // bridges to detached inliers. Keep the seed winding (inside or outside).
    let sign = dot(
        graph.normal(seed).unwrap(),
        model.radial(point.map(f64::from)),
    )
    .signum();
    let accepts = |f, m| {
        let corners = graph.ids(f).map(|i| graph.pos(i));
        let centroid =
            std::array::from_fn(|i| (corners[0][i] + corners[1][i] + corners[2][i]) / 3.);
        unit(model.radial(centroid)).is_some_and(|r| sign * dot(m, r) > 0.85)
            && corners
                .into_iter()
                .filter(|&p| model.contains(p, tol))
                .count()
                >= 2
    };
    if !accepts(seed, graph.normal(seed).unwrap()) {
        return vec![];
    }
    let verified = graph.grow(seed, min_dot, accepts);
    if verified.len() * 4 < faces.len() * 3 {
        return vec![];
    }
    let mut ids = graph.vertices(&verified);
    ids.retain(|&i| model.contains(graph.pos(i), tol));
    // Three projected points always define a circle, including the two
    // sides of a single fold. Require at least five distinct radial directions.
    let mut directions = Vec::with_capacity(5);
    for &i in &ids {
        let p = graph.pos(i);
        if let Some(r) = unit(model.radial(p))
            && directions.iter().all(|&d| dot(r, d) < 0.99)
        {
            directions.push(r);
            if directions.len() == 5 {
                break;
            }
        }
    }
    if directions.len() < 5 {
        return vec![];
    }
    ids.sort_unstable();
    ids
}
#[cfg(test)]
mod tests {
    use super::*;

    fn wall(n: u32, radius: f32, inward: bool) -> MeshBuffer {
        let mut mesh = MeshBuffer::default();
        for i in 0..n {
            let (s, c) = (std::f32::consts::TAU * i as f32 / 32.).sin_cos();
            for z in [0., 2., 4.] {
                mesh.positions.push([radius * c, radius * s, z]);
                let sign = if inward { -1. } else { 1. };
                mesh.normals.push([sign * c, sign * s, 0.]);
            }
            if i + 1 < n || n == 32 {
                for j in 0..2 {
                    let a = 3 * i + j;
                    let b = 3 * ((i + 1) % n) + j;
                    let mut q = [a, b, b + 1, a + 1];
                    if inward {
                        q.reverse();
                    }
                    mesh.quad_indices.get_or_insert_default().push(q);
                }
            }
        }
        mesh
    }

    #[test]
    fn wraps_bore_or_shaft_without_crossing_thin_annular_cap() {
        let mut mesh = wall(32, 5., true);
        let outer = wall(32, 5.1, false);
        mesh.positions.extend(outer.positions);
        mesh.normals.extend(outer.normals);
        for [a, b, c, d] in outer.quad_indices.unwrap() {
            mesh.indices
                .extend([[a, b, c], [a, c, d]].map(|tri| tri.map(|v| v + 96)));
        }
        for i in 0..32 {
            let a = 3 * i + 2;
            let b = (a + 3) % 96;
            mesh.quad_indices
                .as_mut()
                .unwrap()
                .push([a, a + 96, b + 96, b]);
        }
        for start in [0, 96] {
            let hit = start + 1;
            assert_eq!(
                select(&mesh, mesh.positions[hit], mesh.normals[hit], 0.2),
                (start..start + 96).collect::<Vec<_>>()
            );
        }
    }

    #[test]
    fn rejects_plane_even_with_radial_shading_and_ambiguous_short_arc() {
        let mut mesh = wall(16, 5., false);
        for (i, p) in mesh.positions.iter_mut().enumerate() {
            p[0] = 5.;
            p[1] = (i / 3) as f32;
        }
        assert!(select(&mesh, mesh.positions[1], mesh.normals[1], 0.2).is_empty());
        let mesh = wall(4, 5., false);
        assert!(select(&mesh, mesh.positions[1], mesh.normals[1], 0.2).is_empty());
    }

    #[test]
    fn verifies_positions_independently_of_the_normal_field() {
        let mut mesh = wall(32, 5., false);
        for p in &mut mesh.positions {
            p[1] *= 1.4;
        }
        assert!(select(&mesh, mesh.positions[1], mesh.normals[1], 0.1).is_empty());
    }

    #[test]
    fn tilted_partial_noisy_scan_excludes_local_outlier() {
        let mut mesh = wall(17, 5., false);
        mesh.normals.clear();
        for (i, p) in mesh.positions.iter_mut().enumerate() {
            let [x, y, z] = *p;
            let noise = if i == 25 {
                0.25
            } else {
                0.02 * (i as f32 * 3.71).sin()
            };
            let y = y + noise;
            *p = [80. + x, 40. + 0.6 * y - 0.8 * z, 10. + 0.8 * y + 0.6 * z];
        }
        let hit = std::array::from_fn(|k| {
            (mesh.positions[0][k] + mesh.positions[3][k] + mesh.positions[4][k]) / 3.
        });
        assert_eq!(
            select(&mesh, hit, [1., 0., 0.], 0.07),
            (0..51).filter(|&i| i != 25).collect::<Vec<_>>()
        );
    }

    #[test]
    fn coincident_disconnected_walls_are_ambiguous() {
        let mut mesh = wall(32, 5., false);
        mesh.positions.extend_from_within(..);
        let q = mesh.quad_indices.as_mut().unwrap();
        q.extend(q.clone().into_iter().map(|face| face.map(|id| id + 96)));
        assert!(select(&mesh, mesh.positions[1], mesh.normals[1], 0.1).is_empty());
    }

    #[test]
    fn rejects_two_flat_panels_meeting_at_a_fold() {
        let mut mesh = wall(3, 5., false);
        for (i, p) in mesh.positions.iter_mut().enumerate() {
            let s = (i / 3) as f32 - 1.;
            *p = [5. - 0.4 * s.abs(), s, p[2]];
        }
        // Extra axial samples don't add independent curvature evidence.
        for i in 0..3 {
            let [x, y, _] = mesh.positions[3 * i];
            mesh.positions.push([x, y, 6.]);
        }
        mesh.quad_indices
            .as_mut()
            .unwrap()
            .extend([[2, 5, 10, 9], [5, 8, 11, 10]]);
        assert!(select(&mesh, mesh.positions[4], [1., 0., 0.], 0.1).is_empty());
    }

    #[test]
    fn stops_before_chamfer_and_flat_cap() {
        let mut mesh = wall(32, 5., false);
        for i in 0..32 {
            let [x, y, _] = mesh.positions[3 * i + 2];
            mesh.positions.push([0.96 * x, 0.96 * y, 4.2]);
        }
        mesh.positions.push([0., 0., 4.2]);
        for i in 0..32 {
            let j = (i + 1) % 32;
            mesh.quad_indices
                .as_mut()
                .unwrap()
                .push([3 * i + 2, 3 * j + 2, 96 + j, 96 + i]);
            mesh.indices.push([96 + i, 96 + j, 128]);
        }
        assert_eq!(
            select(&mesh, mesh.positions[1], mesh.normals[1], 0.3),
            (0..96).collect::<Vec<_>>()
        );
        assert!(select(&mesh, [0., 0., 4.2], [0., 0., 1.], 0.3).is_empty());
    }

    #[test]
    fn wraps_coarse_octagonal_mesh_without_vertex_normals() {
        let mut mesh = wall(32, 5., false);
        mesh.normals.clear();
        mesh.quad_indices = Some(
            (0..8)
                .map(|i| {
                    let a = 12 * i;
                    let b = (a + 12) % 96;
                    [a, b, b + 2, a + 2]
                })
                .collect(),
        );
        let expected = (0..8)
            .flat_map(|i| [12 * i, 12 * i + 2])
            .collect::<Vec<_>>();
        assert_eq!(
            select(&mesh, mesh.positions[0], [1., 0., 0.], 0.1),
            expected
        );
    }

    #[test]
    fn a_pick_on_the_cap_cannot_snap_sideways_despite_smooth_rim_normals() {
        let mut mesh = wall(32, 5., false);
        mesh.positions.push([0., 0., 4.]);
        for i in 0..32 {
            mesh.indices.push([3 * i + 2, 3 * ((i + 1) % 32) + 2, 96]);
        }
        assert!(select(&mesh, [4.96, 0., 4.], [1., 0., 0.], 0.1).is_empty());
    }
}
