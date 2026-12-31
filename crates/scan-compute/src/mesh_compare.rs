//! Offline, area-sampled mesh comparison. No registration or geometry changes.
use scan_api::MeshBuffer;
type Model = [[f32; 4]; 4];
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    Match,
    Nearby,
    Missing,
    Angle,
    Multiple,
    SourceUnclear,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub position: [f32; 3],
    pub class: Class,
}
#[derive(Clone, Debug)]
pub struct Comparison {
    pub forward: Vec<Sample>,
    pub reverse: Vec<Sample>,
}
pub fn compare(
    reference: &MeshBuffer,
    reference_model: Model,
    candidate: &MeshBuffer,
    candidate_model: Model,
    radius_mm: f32,
) -> Result<Comparison, &'static str> {
    if !(0.05..=2.).contains(&radius_mm) {
        return Err("radius");
    }
    let a = Surface::build(reference, reference_model)?;
    let b = Surface::build(candidate, candidate_model)?;
    Ok(Comparison {
        forward: a.sample(&b, radius_mm.into()),
        reverse: b.sample(&a, radius_mm.into()),
    })
}

type V = [f64; 3];
type Face = [u32; 3];
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn normal([a, b, c]: [V; 3]) -> (V, f64) {
    let n = cross(sub(b, a), sub(c, a));
    let len = dot(n, n).sqrt();
    (n.map(|x| x / len.max(1e-10)), len)
}

// Partition face indices only. Each internal node covers two consecutive subtrees.
struct Node {
    lo: V,
    hi: V,
    range: std::ops::Range<usize>,
    end: usize,
}
struct Surface {
    points: Vec<V>,
    faces: Vec<Face>,
    nodes: Vec<Node>,
}
impl Surface {
    fn build(mesh: &MeshBuffer, m: Model) -> Result<Self, &'static str> {
        if m.iter().flatten().any(|x| !x.is_finite()) || m.map(|col| col[3]) != [0., 0., 0., 1.] {
            return Err("transform");
        }
        let mut points = Vec::with_capacity(mesh.positions.len());
        for p in &mesh.positions {
            let v: V = std::array::from_fn(|i| {
                f64::from(m[3][i])
                    + (0..3)
                        .map(|j| f64::from(p[j]) * f64::from(m[j][i]))
                        .sum::<f64>()
            });
            if v.iter().any(|x| !(*x as f32).is_finite()) {
                return Err("position");
            }
            points.push(v);
        }
        let mut faces = Vec::with_capacity(mesh.indices.len());
        let quads = mesh
            .quad_indices
            .iter()
            .flatten()
            .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]);
        for face in mesh.indices.iter().copied().chain(quads) {
            if face.iter().any(|&i| i as usize >= points.len()) {
                return Err("index");
            }
            if normal(face.map(|i| points[i as usize])).1 >= 1e-10 {
                faces.push(face);
            }
        }
        if faces.is_empty() {
            return Err("empty");
        }
        let mut s = Self {
            points,
            faces,
            nodes: vec![],
        };
        s.split(0..s.faces.len());
        Ok(s)
    }
    fn split(&mut self, range: std::ops::Range<usize>) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let points = &self.points;
        for f in &self.faces[range.clone()] {
            for &i in f {
                let p = points[i as usize];
                for j in 0..3 {
                    lo[j] = lo[j].min(p[j]);
                    hi[j] = hi[j].max(p[j]);
                }
            }
        }
        let id = self.nodes.len();
        self.nodes.push(Node {
            lo,
            hi,
            range: range.clone(),
            end: 0,
        });
        if range.len() > 16 {
            let size = sub(hi, lo);
            let axis = (0..3).max_by(|&a, &b| size[a].total_cmp(&size[b])).unwrap();
            let center = |f: &Face| f.iter().map(|&i| points[i as usize][axis]).sum::<f64>();
            let half = range.len() / 2;
            self.faces[range.clone()]
                .select_nth_unstable_by(half, |a, b| center(a).total_cmp(&center(b)));
            let mid = range.start + half;
            self.split(range.start..mid);
            self.split(mid..range.end);
        }
        self.nodes[id].end = self.nodes.len();
    }
    fn triangle(&self, f: Face) -> [V; 3] {
        f.map(|i| self.points[i as usize])
    }
    fn classify(&self, p: V, n: V, r: f64) -> Class {
        let mut hits = Hits::default();
        let mut i = 0;
        while i < self.nodes.len() {
            let node = &self.nodes[i];
            if (0..3).any(|j| p[j] + r < node.lo[j] || p[j] - r > node.hi[j]) {
                i = node.end;
                continue;
            }
            i += 1;
            if i == node.end {
                for &f in &self.faces[node.range.clone()] {
                    hits.visit(self.triangle(f), p, n, r);
                }
            }
        }
        hits.class()
    }
    fn sample(&self, other: &Self, r: f64) -> Vec<Sample> {
        // One random location per equal-area stratum, stable across repeated previews.
        let mut seed = 210240u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((seed >> 32) as f64 + 0.5) / 4294967296.
        };
        let mut sum = 0.;
        let cumulative: Vec<_> = self
            .faces
            .iter()
            .map(|&f| {
                sum += normal(self.triangle(f)).1;
                sum
            })
            .collect();
        const COUNT: usize = 2048;
        (0..COUNT)
            .map(|i| {
                let at = sum * ((i as f64 + next()) / COUNT as f64);
                let idx = cumulative.partition_point(|&x| x < at);
                let tri = self.triangle(self.faces[idx]);
                let n = normal(tri).0;
                let u = next().sqrt();
                let v = next();
                let p = std::array::from_fn(|j| {
                    (1. - u) * tri[0][j] + u * ((1. - v) * tri[1][j] + v * tri[2][j])
                });
                let class = if self.classify(p, n, r) == Class::Match {
                    other.classify(p, n, r)
                } else {
                    Class::SourceUnclear
                };
                Sample {
                    position: p.map(|x| x as f32),
                    class,
                }
            })
            .collect()
    }
}

#[derive(Default)]
struct Hits {
    near: bool,
    compatible: bool,
    span: Option<(f64, f64)>,
    wrong_angle: bool,
}
impl Hits {
    fn visit(&mut self, tri: [V; 3], point: V, direction: V, r: f64) {
        let (n, _) = normal(tri);
        let [a, b, c] = tri.map(|v| sub(v, point));
        let plane = dot(n, a);
        if plane.abs() > r {
            return;
        }
        let cos = dot(n, direction);
        let along = if cos.abs() > 1e-10 {
            plane / cos
        } else {
            f64::INFINITY
        };
        let mut inside = true;
        let mut hit = along.abs() <= r;
        let mut close = false;
        for (start, end) in [(a, b), (b, c), (c, a)] {
            let e = sub(end, start);
            let inward = cross(n, e);
            let offset = dot(inward, start);
            inside &= offset <= 1e-10;
            hit &= along * dot(inward, direction) >= offset - 1e-10;
            let t = (-dot(start, e) / dot(e, e)).clamp(0., 1.);
            let d = sub(start, e.map(|x| -t * x));
            close |= dot(d, d) <= r * r;
        }
        if close || inside {
            self.near = true;
            self.compatible |= cos >= 0.8;
        }
        if hit {
            let (lo, hi) = self.span.unwrap_or((along, along));
            self.span = Some((lo.min(along), hi.max(along)));
            self.wrong_angle |= cos < 0.8;
        }
    }
    fn class(&self) -> Class {
        match self.span {
            Some((lo, hi)) if hi - lo > 1e-6 => Class::Multiple,
            Some(_) if !self.wrong_angle => Class::Match,
            _ if self.compatible => Class::Nearby,
            _ if self.near => Class::Angle,
            _ => Class::Missing,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::identity_mat4 as id;
    fn square(z: f32) -> MeshBuffer {
        MeshBuffer {
            positions: vec![[0., 0., z], [1., 0., z], [1., 1., z], [0., 1., z]],
            quad_indices: Some(vec![[0, 1, 2, 3]]),
            ..Default::default()
        }
    }
    #[test]
    fn world_space_retriangulation_and_repeatability() {
        let a = square(0.);
        let mut b = square(2.);
        b.quad_indices = None;
        b.indices = vec![[0, 1, 3], [1, 2, 3]];
        let mut m = id();
        m[3][2] = -2.;
        let c = compare(&a, id(), &b, m, 0.25).unwrap();
        assert_eq!(c.forward.len(), 2048);
        assert_eq!(c.reverse.len(), 2048);
        assert!(
            c.forward
                .iter()
                .chain(&c.reverse)
                .all(|s| s.class == Class::Match && s.position[2] == 0.)
        );
        assert_eq!(compare(&a, id(), &b, m, 0.25).unwrap().forward, c.forward);
        assert_eq!(b.positions[0][2], 2.);
    }
    #[test]
    fn source_double_sheet_and_opposite_wall() {
        let a = square(0.);
        let mut b = square(0.1);
        b.quad_indices = Some(vec![[3, 2, 1, 0]]);
        let c = compare(&a, id(), &b, id(), 0.25).unwrap();
        assert!(c.forward.iter().all(|s| s.class == Class::Angle));
        b.positions.extend(&a.positions);
        b.indices = vec![[4, 5, 6], [4, 6, 7]];
        let c = compare(&a, id(), &b, id(), 0.25).unwrap();
        assert!(c.forward.iter().all(|s| s.class == Class::Multiple));
        assert!(c.reverse.iter().all(|s| s.class == Class::SourceUnclear));
    }
    #[test]
    fn extension_is_not_a_match() {
        let a = square(0.);
        let mut b = a.clone();
        for p in &mut b.positions {
            p[0] *= 2.;
        }
        let c = compare(&a, id(), &b, id(), 0.25).unwrap();
        assert!(c.forward.iter().all(|s| s.class == Class::Match));
        for s in &c.reverse {
            assert_eq!(
                s.class,
                if s.position[0] <= 1. {
                    Class::Match
                } else if s.position[0] <= 1.25 {
                    Class::Nearby
                } else {
                    Class::Missing
                }
            );
        }
        assert!(c.reverse.iter().any(|s| s.class == Class::Missing));
    }
    #[test]
    fn invalid_inputs() {
        let a = square(0.);
        let mut bad = a.clone();
        bad.indices.push([0, 2, 88]);
        assert!(compare(&a, id(), &bad, id(), 0.25).is_err());
        assert!(compare(&a, id(), &a, id(), f32::NAN).is_err());
        assert!(compare(&a, id(), &MeshBuffer::default(), id(), 0.25).is_err());
    }
    #[test]
    #[ignore = "requires private wave_loss.py --oracle replay data"]
    fn replay_oracle() {
        let dir = std::path::PathBuf::from(std::env::var_os("SCAN_COMPARE_DIR").unwrap());
        let load = |name: &str| {
            let records = |file: &str| {
                let bytes = std::fs::read(dir.join(file)).unwrap();
                let (rows, rest) = bytes.as_chunks::<12>();
                assert!(rest.is_empty());
                rows.iter()
                    .map(|row| {
                        std::array::from_fn(|i| {
                            u32::from_le_bytes(row[i * 4..i * 4 + 4].try_into().unwrap())
                        })
                    })
                    .collect::<Vec<[u32; 3]>>()
            };
            MeshBuffer {
                positions: records(name)
                    .into_iter()
                    .map(|p| p.map(f32::from_bits))
                    .collect(),
                indices: records(&format!("{name}.tri")),
                ..Default::default()
            }
        };
        let old = load("prefix_210");
        let new = load("prefix_240");
        let start = std::time::Instant::now();
        let result = compare(&old, id(), &new, id(), 0.25).unwrap();
        eprintln!("comparison elapsed {:?}", start.elapsed());
        for (name, src, dst, samples) in [
            ("210", &old, &new, result.forward),
            ("240", &new, &old, result.reverse),
        ] {
            assert_eq!(samples.len(), 2048);
            let a = Surface::build(src, id()).unwrap();
            let b = Surface::build(dst, id()).unwrap();
            let oracle = std::fs::read_to_string(dir.join(format!("oracle_{name}.txt"))).unwrap();
            assert_eq!(oracle.lines().count(), 2048);
            for row in oracle.lines() {
                let mut it = row.split_whitespace();
                let mut vector =
                    || std::array::from_fn(|_| it.next().unwrap().parse::<f64>().unwrap());
                let p = vector();
                let n = vector();
                let class = if a.classify(p, n, 0.25) == Class::Match {
                    b.classify(p, n, 0.25)
                } else {
                    Class::SourceUnclear
                };
                assert_eq!(format!("{class:?}"), it.next().unwrap());
            }
        }
    }
}
