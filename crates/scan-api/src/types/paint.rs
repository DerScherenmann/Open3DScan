//! Mesh-local brush anchors, never persistent triangle numbers.
use super::MeshBuffer;

/// A local overlap tolerance, never a request to fill gaps or move measurements.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SeamRule {
    pub tolerance_mm: f32,
    pub strokes: Vec<PaintStroke>,
}

impl SeamRule {
    pub fn valid(&self) -> bool {
        let mut budget = 200_000usize;
        (0.02..=2.).contains(&self.tolerance_mm)
            && self.strokes.iter().any(|s| !s.erase)
            && self.strokes.iter().all(|s| {
                if s.samples.is_empty() || s.samples.len() > budget {
                    return false;
                }
                budget -= s.samples.len();
                (0.05..=100.).contains(&s.radius_mm)
                    && s.samples.iter().all(|&(p, n)| {
                        p.iter().all(|x| x.is_finite()) && (0.8..=1.2).contains(&dot(n, n))
                    })
            })
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PaintPlan {
    pub iterations: u8,
    pub regions: Vec<PaintRegion>,
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PaintRegion {
    /// Smallest requested feature, not an accuracy guarantee.
    pub detail_mm: Option<f32>,
    pub name: String,
    pub protect: bool,
    pub strokes: Vec<PaintStroke>,
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PaintStroke {
    pub erase: bool,
    /// Zero encodes an exact surface selection, not a brush footprint.
    pub radius_mm: f32,
    pub samples: Vec<([f32; 3], [f32; 3])>,
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn anchor_index(mesh: &MeshBuffer) -> std::collections::HashMap<[u32; 3], Option<usize>> {
    let mut map = std::collections::HashMap::with_capacity(mesh.positions.len());
    for (i, p) in mesh.positions.iter().enumerate() {
        map.entry(p.map(f32::to_bits))
            .and_modify(|v| *v = None)
            .or_insert(Some(i));
    }
    map
}

impl PaintPlan {
    pub fn has_exact(&self) -> bool {
        self.regions
            .iter()
            .flat_map(|r| &r.strokes)
            .any(|s| s.radius_mm == 0.)
    }

    /// Transfer between the base and its position-only smoothing pass. Never
    /// infer correspondence from equal vertex counts on different topologies.
    pub fn transfer_exact(&mut self, from: &MeshBuffer, to: &MeshBuffer) -> bool {
        if !self.has_exact() {
            return true;
        }
        if from.positions.len() != to.positions.len()
            || from.indices != to.indices
            || from.quad_indices != to.quad_indices
        {
            return false;
        }
        let lookup = anchor_index(from);
        for s in self
            .regions
            .iter_mut()
            .flat_map(|r| &mut r.strokes)
            .filter(|s| s.radius_mm == 0.)
        {
            for (p, n) in &mut s.samples {
                let Some(&Some(i)) = lookup.get(&p.map(f32::to_bits)) else {
                    return false;
                };
                *p = to.positions[i];
                let Some(&next) = to.normals.get(i) else {
                    return false;
                };
                *n = next;
            }
        }
        self.valid()
    }
    pub fn valid(&self) -> bool {
        let mut budget = 200_000usize;
        self.iterations <= 10
            && self.regions.len() <= 256
            && self.regions.iter().all(|r| {
                r.name.len() <= 256
                    && r.detail_mm
                        .is_none_or(|d| r.protect && (0.06..=6.).contains(&d))
                    && r.strokes.iter().all(|s| {
                        if s.samples.is_empty() || s.samples.len() > budget {
                            return false;
                        }
                        budget -= s.samples.len();
                        (s.radius_mm == 0. || (0.05..=100.).contains(&s.radius_mm))
                            && s.samples.iter().all(|&(p, n)| {
                                p.iter().all(|v| v.is_finite()) && (0.8..=1.2).contains(&dot(n, n))
                            })
                    })
            })
    }

    pub fn mask(&self, mesh: &MeshBuffer) -> Vec<Option<usize>> {
        self.resolve(mesh).0
    }

    /// Replay in layer order. Grow each dab from just one seed through actual
    /// edges, allowing corners but rejecting surfaces facing the other way.
    /// A missing seed invalidates the edit for the backend, not just its UI.
    pub fn resolve(&self, mesh: &MeshBuffer) -> (Vec<Option<usize>>, bool) {
        let pts = &mesh.positions;
        let mut result = vec![None; pts.len()];
        if !self.valid() {
            return (result, false);
        }
        if self.regions.is_empty() {
            return (result, true);
        }
        let mut links = vec![Vec::<u32>::new(); pts.len()];
        for face in mesh
            .indices
            .iter()
            .map(|t| t.as_slice())
            .chain(mesh.quad_indices.iter().flatten().map(|q| q.as_slice()))
        {
            for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
                if a as usize >= pts.len() || b as usize >= pts.len() {
                    return (result, false);
                }
                links[a as usize].push(b);
                links[b as usize].push(a);
            }
        }
        let mut order: Vec<_> = (0..pts.len()).collect();
        order.sort_unstable_by(|&a, &b| pts[a][0].total_cmp(&pts[b][0]).then(a.cmp(&b)));
        let mut visited = vec![0u32; pts.len()];
        let mut layer = vec![false; pts.len()];
        let mut stack = Vec::new();
        let mut stamp = 0;
        let mut complete = true;
        let exact = self.has_exact().then(|| anchor_index(mesh));
        for (index, r) in self.regions.iter().enumerate() {
            layer.fill(false);
            for s in &r.strokes {
                let radius = s.radius_mm;
                for &(p, n) in &s.samples {
                    if radius == 0. {
                        if let Some(&Some(i)) =
                            exact.as_ref().and_then(|m| m.get(&p.map(f32::to_bits)))
                            && mesh.normals.get(i).is_some_and(|&v| dot(v, n) > 0.)
                        {
                            layer[i] = !s.erase;
                        } else {
                            complete = false;
                        }
                        continue;
                    }
                    stamp += 1;
                    let distance = |i: usize| {
                        let q = pts[i];
                        let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
                        dot(d, d)
                    };
                    let facing =
                        |i: usize| mesh.normals.get(i).is_some_and(|&v| dot(v, n) >= -0.15);
                    let start = order.partition_point(|&i| pts[i][0] < p[0] - radius);
                    let mut best = radius * radius;
                    let mut seed = None;
                    for &i in &order[start..] {
                        if pts[i][0] > p[0] + radius {
                            break;
                        }
                        let d = distance(i);
                        if d <= best && facing(i) && !links[i].is_empty() {
                            seed = Some(i);
                            best = d;
                        }
                    }
                    let Some(i) = seed else {
                        complete = false;
                        continue;
                    };
                    stack.push(i);
                    while let Some(j) = stack.pop() {
                        if visited[j] == stamp {
                            continue;
                        }
                        visited[j] = stamp;
                        if distance(j) > radius * radius || !facing(j) {
                            continue;
                        }
                        layer[j] = !s.erase;
                        stack.extend(links[j].iter().map(|&k| k as usize));
                    }
                }
            }
            for (hit, owner) in layer.iter().zip(&mut result) {
                if *hit {
                    *owner = Some(index);
                }
            }
        }
        (result, complete)
    }
}
