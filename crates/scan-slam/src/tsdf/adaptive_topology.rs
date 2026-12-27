//! Sparse two-level TSDF cells with one canonical sample for every shared boundary.
//! Coarse roots may be absent. Selected roots have eight active children, not an
//! overlapping coarse field. All keys are integer quarter-coarse-voxel coordinates.
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

pub type AdaptiveKey = [i32; 3];
type Vec3 = [f64; 3];
type Edge = (AdaptiveKey, AdaptiveKey);

#[derive(Clone, Copy)]
struct Cell {
    lo: AdaptiveKey,
    size: i32,
}

fn root_leaves(key: AdaptiveKey, refined: bool) -> impl Iterator<Item = Cell> {
    let size = if refined { 2 } else { 4 };
    (0..if refined { 8 } else { 1 }).map(move |i| Cell {
        lo: std::array::from_fn(|a| key[a] * 4 + 2 * ((i >> a) & 1)),
        size,
    })
}

impl Cell {
    fn center(self) -> AdaptiveKey {
        self.lo.map(|p| p + self.size / 2)
    }

    fn visit_tets(
        self,
        is_refined: impl Fn(AdaptiveKey) -> bool,
        mut emit: impl FnMut([AdaptiveKey; 4]),
    ) {
        let center = self.center();
        for a in 0..3 {
            let (u, v) = ((a + 1) % 3, (a + 2) % 3);
            for high in [false, true] {
                let mut neighbor = self.lo.map(|p| p.div_euclid(4));
                neighbor[a] += if high { 1 } else { -1 };
                let split = self.size == 4 && is_refined(neighbor);
                let side = if split { 2 } else { self.size };
                for du in (0..self.size).step_by(side as usize) {
                    for dv in (0..self.size).step_by(side as usize) {
                        let mut origin = self.lo;
                        origin[a] += if high { self.size } else { 0 };
                        origin[u] += du;
                        origin[v] += dv;
                        let p = |i, j| {
                            let mut key = origin;
                            key[u] += i;
                            key[v] += j;
                            key
                        };
                        let half = side / 2;
                        // Same-level coarse faces always carry their edge midpoints,
                        // also when the fine neighbor touches only an edge/corner.
                        // A subdivided coarse face uses exactly the fine neighbor fans.
                        let ring: &[AdaptiveKey] = if side == 4 {
                            &[
                                p(0, 0),
                                p(half, 0),
                                p(side, 0),
                                p(side, half),
                                p(side, side),
                                p(half, side),
                                p(0, side),
                                p(0, half),
                            ]
                        } else {
                            &[p(0, 0), p(side, 0), p(side, side), p(0, side)]
                        };
                        for i in 0..ring.len() {
                            let t = [center, p(half, half), ring[i], ring[(i + 1) % ring.len()]];
                            emit(t);
                        }
                    }
                }
            }
        }
    }
}

fn position(key: AdaptiveKey, coarse_mm: f64) -> Vec3 {
    key.map(|x| f64::from(x) * coarse_mm / 4.0)
}

/// Canonical topology for an explicit bounded set of coarse roots. A true flag
/// replaces a root with child leaves. Repeated roots are rejected.
pub struct AdaptiveTopology {
    coarse_mm: f64,
    cells: Vec<Cell>,
    samples: BTreeSet<AdaptiveKey>,
    tets: Vec<[AdaptiveKey; 4]>,
    pub coarse_leaves: usize,
    pub fine_leaves: usize,
}

impl AdaptiveTopology {
    pub fn new(
        roots: &[(AdaptiveKey, bool)],
        coarse_mm: f64,
        sample_budget: usize,
    ) -> Result<Self, &'static str> {
        if !coarse_mm.is_finite() || !(f64::from(0.04_f32)..=2.0).contains(&coarse_mm) {
            return Err("two-level coarse spacing must be 0.04..=2.00 mm");
        }
        if roots.len() > sample_budget
            || roots.iter().any(|(key, _)| {
                key.iter()
                    .any(|&v| !(-100_000_000..=100_000_000).contains(&v))
            })
        {
            return Err("adaptive domain outside budget or key range");
        }
        let sorted: BTreeMap<_, _> = roots.iter().copied().collect();
        if sorted.len() != roots.len() {
            return Err("duplicate adaptive root");
        }
        let sorted: Vec<_> = sorted.into_iter().collect();
        let refined: BTreeSet<_> = sorted.iter().filter_map(|&(k, r)| r.then_some(k)).collect();
        let cells: Vec<_> = sorted
            .into_iter()
            .flat_map(|(k, r)| root_leaves(k, r))
            .collect();
        if cells.len() > sample_budget {
            return Err("adaptive leaf budget exceeded");
        }
        let mut result = Self {
            coarse_mm,
            cells,
            samples: BTreeSet::new(),
            tets: Vec::new(),
            coarse_leaves: 0,
            fine_leaves: 0,
        };
        for &cell in &result.cells {
            if cell.size == 2 {
                result.fine_leaves += 1;
            } else {
                result.coarse_leaves += 1;
            }
            cell.visit_tets(
                |k| refined.contains(&k),
                |t| {
                    result.samples.extend(t);
                    result.tets.push(t);
                },
            );
            if result.samples.len() > sample_budget {
                return Err("adaptive sample budget exceeded");
            }
        }
        Ok(result)
    }

    pub fn position(&self, key: AdaptiveKey) -> Vec3 {
        position(key, self.coarse_mm)
    }
    pub fn sample_keys(&self) -> impl Iterator<Item = AdaptiveKey> + '_ {
        self.samples.iter().copied()
    }

    /// Bounded display sample per level, taken from actual leaves whose
    /// center passes the caller's support filter. Coordinates are in mm.
    pub fn preview_leaves(
        &self,
        supported: impl Fn(AdaptiveKey) -> bool,
        per_level: usize,
    ) -> Vec<(Vec3, f64)> {
        let mut result = Vec::new();
        for size in [4, 2] {
            let cells: Vec<_> = self
                .cells
                .iter()
                .filter(|c| c.size == size && supported(c.lo.map(|p| p + size / 2)))
                .collect();
            let count = cells.len().min(per_level);
            for i in 0..count {
                let cell = cells[i * cells.len() / count];
                result.push((
                    self.position(cell.lo),
                    self.coarse_mm * f64::from(size) / 4.0,
                ));
            }
        }
        result
    }

    /// March a single conforming complex over metric signed distances. A missing
    /// sample invalidates its tetrahedron; no gap filling or fabricated caps.
    pub fn extract(&self, signed_mm: impl Fn(AdaptiveKey) -> Option<f64>) -> super::TsdfMesh {
        self.march(signed_mm).finish()
    }

    fn march(&self, signed_mm: impl Fn(AdaptiveKey) -> Option<f64>) -> MeshBuilder {
        let values: BTreeMap<_, _> = self
            .sample_keys()
            .filter_map(|k| signed_mm(k).filter(|v| v.is_finite()).map(|v| (k, v)))
            .collect();
        let mut builder = MeshBuilder::default();
        for &t in &self.tets {
            if let [Some(a), Some(b), Some(c), Some(d)] = t.map(|p| values.get(&p).copied()) {
                builder.polygonize(self.coarse_mm, t, [a, b, c, d]);
            }
        }
        builder
    }

    /// A preview point lies on an actual triangle of each intersected leaf.
    /// Reuse the final marcher including transition fans and missing-data rules.
    pub(super) fn preview_root(
        key: AdaptiveKey,
        refined: bool,
        coarse_mm: f64,
        is_refined: impl Fn(AdaptiveKey) -> bool + Copy,
        signed_mm: impl Fn(AdaptiveKey) -> Option<f64>,
        mut emit: impl FnMut([f32; 3], [f32; 3]),
    ) {
        let [x, y, z] = key.map(|v| v * 4);
        let mut cache = [None; 125];
        let mut sample = |p: AdaptiveKey| {
            let i = ((p[0] - x) * 25 + (p[1] - y) * 5 + (p[2] - z)) as usize;
            *cache[i].get_or_insert_with(|| signed_mm(p).filter(|v| v.is_finite()))
        };
        for cell in root_leaves(key, refined) {
            let Some(a) = sample(cell.center()) else {
                continue;
            };
            let mut builder = MeshBuilder::default();
            cell.visit_tets(is_refined, |t| {
                if !builder.mesh.indices.is_empty() {
                    return;
                }
                let Some(b) = sample(t[1]) else { return };
                let Some(c) = sample(t[2]) else { return };
                let Some(d) = sample(t[3]) else { return };
                builder.polygonize(coarse_mm, t, [a, b, c, d]);
            });
            if let Some(&[i, j, k]) = builder.mesh.indices.first() {
                let m = builder.finish();
                emit(
                    std::array::from_fn(|a| {
                        (m.vertices[i as usize][a]
                            + m.vertices[j as usize][a]
                            + m.vertices[k as usize][a])
                            / 3.
                    }),
                    m.normals[i as usize],
                );
            }
        }
    }

    /// Stream sorted, unique, valid roots in offline traversal order. The field
    /// must be stable: adjacent roots can query the same boundary sample.
    pub fn extract_live(
        roots: &[(AdaptiveKey, bool)],
        coarse_mm: f64,
        signed_mm: impl Fn(AdaptiveKey) -> Option<f64>,
    ) -> super::TsdfMesh {
        let mut builder = MeshBuilder::default();
        Self::stream(&mut builder, roots, coarse_mm, signed_mm);
        builder.finish()
    }

    pub(super) fn extract_supported(
        roots: &[(AdaptiveKey, bool)],
        coarse_mm: f64,
        signed_mm: impl Fn(AdaptiveKey) -> Option<f64>,
        evidence: impl Fn(AdaptiveKey) -> (f32, u32, f32),
    ) -> super::TsdfMesh {
        let mut builder = MeshBuilder::default();
        Self::stream(&mut builder, roots, coarse_mm, signed_mm);
        builder.attach(coarse_mm, evidence);
        builder.finish()
    }

    fn stream(
        builder: &mut MeshBuilder,
        roots: &[(AdaptiveKey, bool)],
        coarse_mm: f64,
        signed_mm: impl Fn(AdaptiveKey) -> Option<f64>,
    ) {
        let is_refined = |k| roots.binary_search(&(k, true)).is_ok();
        for &(key, refined) in roots {
            // Quarter-grid offsets 0..=4. Cache misses as well as finite values.
            let [x, y, z] = key.map(|v| v * 4);
            let mut cache = [None; 125];
            let mut sample = |p: AdaptiveKey| {
                let i = ((p[0] - x) * 25 + (p[1] - y) * 5 + (p[2] - z)) as usize;
                *cache[i].get_or_insert_with(|| signed_mm(p).filter(|v| v.is_finite()))
            };
            for cell in root_leaves(key, refined) {
                let Some(a) = sample(cell.center()) else {
                    continue;
                };
                cell.visit_tets(is_refined, |t| {
                    let Some(b) = sample(t[1]) else { return };
                    let Some(c) = sample(t[2]) else { return };
                    let Some(d) = sample(t[3]) else { return };
                    builder.polygonize(coarse_mm, t, [a, b, c, d]);
                });
            }
        }
    }
}

#[derive(Default)]
struct MeshBuilder {
    mesh: super::TsdfMesh,
    vertices: HashMap<Edge, u32>,
    faces: HashSet<[u32; 3]>,
}

impl MeshBuilder {
    // Both endpoints must support the crossing. Do not sum overlapping frame sets.
    fn attach(&mut self, h: f64, evidence: impl Fn(AdaptiveKey) -> (f32, u32, f32)) {
        let mesh = &mut self.mesh;
        mesh.stats.resize(mesh.vertices.len(), Default::default());
        mesh.quality.resize(mesh.vertices.len(), 0.);
        for (&(a, b), &id) in &self.vertices {
            let (w, n, r) = evidence(a);
            let (v, m, s) = evidence(b);
            let weight = w.min(v);
            let obs_frames = n.min(m) as f32;
            let spread = r.max(s);
            mesh.stats[id as usize] = super::VertexStats {
                weight,
                obs_frames,
                residual_ema: (spread / h as f32).min(1.),
                view_diversity: 0.,
            };
            mesh.quality[id as usize] = super::geometric_quality(weight, obs_frames, spread);
        }
    }

    fn polygonize(&mut self, coarse_mm: f64, t: [AdaptiveKey; 4], data: [f64; 4]) {
        let count = data.iter().filter(|&&v| v < 0.0).count();
        if count == 0 || count == 4 {
            return;
        }
        let mut order = [0, 1, 2, 3];
        order.sort_unstable_by_key(|&i| (data[i] >= 0.0, t[i]));
        let (neg, pos) = order.split_at(count);
        let Self {
            mesh,
            vertices,
            faces,
        } = self;
        let point = |key| position(key, coarse_mm);
        let mut vertex = |i: usize, j: usize| {
            let (a, b) = (t[i], t[j]);
            let (x, y) = (data[i], data[j]);
            let key = if x == 0.0 {
                (a, a)
            } else if y == 0.0 {
                (b, b)
            } else if a < b {
                (a, b)
            } else {
                (b, a)
            };
            *vertices.entry(key).or_insert_with(|| {
                let u = (x / (x - y)).clamp(0.0, 1.0);
                let (p, q) = (point(a), point(b));
                let vertex = std::array::from_fn(|k| (p[k] + (q[k] - p[k]) * u) as f32);
                let id = mesh.vertices.len() as u32;
                mesh.vertices.push(vertex);
                mesh.normals.push([0.0; 3]);
                id
            })
        };
        let poly: &[u32] = match (neg, pos) {
            ([n], [p, q, r]) | ([p, q, r], [n]) => {
                &[vertex(*n, *p), vertex(*n, *q), vertex(*n, *r)]
            }
            ([n, m], [p, q]) => &[
                vertex(*n, *p),
                vertex(*n, *q),
                vertex(*m, *q),
                vertex(*m, *p),
            ],
            _ => unreachable!(),
        };
        let outward = sub(point(t[pos[0]]), point(t[neg[0]]));
        for i in 1..poly.len() - 1 {
            let mut tri = [poly[0], poly[i], poly[i + 1]];
            let pts = tri.map(|id| mesh.vertices[id as usize].map(f64::from));
            let mut n = cross(sub(pts[1], pts[0]), sub(pts[2], pts[0]));
            if dot(n, n) == 0.0 {
                continue;
            }
            if dot(n, outward) < 0.0 {
                tri.swap(1, 2);
                n = n.map(|v| -v);
            }
            let mut key = tri;
            key.sort_unstable();
            if faces.insert(key) {
                mesh.indices.push(tri);
                for id in tri {
                    for (out, value) in mesh.normals[id as usize].iter_mut().zip(n) {
                        *out += value as f32;
                    }
                }
            }
        }
    }

    fn finish(self) -> super::TsdfMesh {
        let mut mesh = self.mesh;
        for n in &mut mesh.normals {
            let length = dot(n.map(f64::from), n.map(f64::from)).sqrt() as f32;
            if length > 0.0 {
                *n = n.map(|a| a / length);
            }
        }
        mesh
    }
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|i| a[i] - b[i])
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}

/// World-space input to the adaptive field. Unmeasured σ must not be encoded
/// as zero or substituted with nominal precision.
#[derive(Clone, Copy, Debug)]
pub struct AdaptiveObservation {
    pub position_mm: Vec3,
    pub unit_normal: Vec3,
    pub sigma_mm: f64,
}

/// Statistics at a canonical lattice sample; spread is observed consistency,
/// not physical uncertainty of the final surface.
#[derive(Clone, Copy, Default)]
pub struct AdaptiveSample {
    pub sdf_mm: f64,
    pub frames: u32,
    pub rejected_frames: u32,
    weight: f64,
    second_moment: f64,
    last: Option<i64>,
}

impl AdaptiveSample {
    fn observe(&mut self, sdf: f64, weight: f64, timestamp: i64) {
        if self.last.is_some_and(|last| timestamp <= last) {
            return;
        }
        let total = self.weight + weight;
        let diff = sdf - self.sdf_mm;
        self.sdf_mm += diff * weight / total;
        self.second_moment += weight * diff * (sdf - self.sdf_mm);
        // Bound stored influence with proportional decay of both moments.
        self.weight = total.min(128.0);
        self.second_moment *= self.weight / total;
        self.frames = self.frames.saturating_add(1);
        self.last = Some(timestamp);
    }

    pub fn variance_mm2(self) -> Option<f64> {
        (self.frames > 1).then(|| (self.second_moment / self.weight).max(0.0))
    }
}

#[derive(Clone, Copy)]
pub struct AdaptiveFusionSettings {
    pub truncation_mm: f64,
    pub tangent_radius_mm: f64,
    pub sigma_ref_mm: f64,
    pub variance_floor_mm2: f64,
    pub robust: super::WeightingMode,
}

/// Metric, quality-weighted field on the sparse mixed-level complex. One
/// selected observation per source frame and sample prevents dense stripes
/// from being counted as independent support. No synthetic observations.
pub struct AdaptiveTsdf {
    topology: AdaptiveTopology,
    settings: AdaptiveFusionSettings,
    buckets: BTreeMap<AdaptiveKey, Vec<AdaptiveKey>>,
    observations: BTreeMap<AdaptiveKey, AdaptiveSample>,
    last_frame: Option<i64>,
}

impl AdaptiveTsdf {
    pub fn new(
        topology: AdaptiveTopology,
        settings: AdaptiveFusionSettings,
    ) -> Result<Self, &'static str> {
        if ![
            settings.truncation_mm,
            settings.tangent_radius_mm,
            settings.sigma_ref_mm,
            settings.variance_floor_mm2,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v > 0.0)
            || settings.truncation_mm.hypot(settings.tangent_radius_mm) > topology.coarse_mm * 8.0
            || match settings.robust {
                super::WeightingMode::Uniform => false,
                super::WeightingMode::Huber { delta_mm } => {
                    !delta_mm.is_finite() || delta_mm <= 0.0
                }
                super::WeightingMode::Tukey { c_mm } => !c_mm.is_finite() || c_mm <= 0.0,
            }
        {
            return Err("invalid metric adaptive field parameters");
        }
        let mut buckets: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for key in topology.sample_keys() {
            buckets
                .entry(key.map(|x| x.div_euclid(4)))
                .or_default()
                .push(key);
        }
        Ok(Self {
            topology,
            settings,
            buckets,
            observations: BTreeMap::new(),
            last_frame: None,
        })
    }

    pub fn topology(&self) -> &AdaptiveTopology {
        &self.topology
    }

    pub fn sample(&self, key: AdaptiveKey) -> Option<AdaptiveSample> {
        self.observations.get(&key).copied()
    }

    pub fn integrate_frame(
        &mut self,
        timestamp: i64,
        data: &[AdaptiveObservation],
    ) -> Result<(), &'static str> {
        if self.last_frame.is_some_and(|last| timestamp <= last) {
            return Err("duplicate or out-of-order adaptive frame");
        }
        let h = self.topology.coarse_mm;
        if data.iter().any(|o| {
            !o.position_mm
                .iter()
                .all(|v| v.is_finite() && v.abs() <= h * 99_999_900.0)
                || !o.unit_normal.iter().all(|v| v.is_finite())
                || (dot(o.unit_normal, o.unit_normal) - 1.0).abs() > 0.001
                || !o.sigma_mm.is_finite()
                || o.sigma_mm <= 0.0
        }) {
            return Err("invalid or unmeasured adaptive observation");
        }
        let s = self.settings;
        let radius = s.truncation_mm.hypot(s.tangent_radius_mm);
        let mut selected: BTreeMap<AdaptiveKey, (f64, f64, f64)> = BTreeMap::new();
        for o in data {
            let lo = o.position_mm.map(|v| ((v - radius) / h).floor() as i32);
            let hi = o.position_mm.map(|v| ((v + radius) / h).floor() as i32);
            let variance =
                o.sigma_mm.powi(2).max((0.001 * s.sigma_ref_mm).powi(2)) + s.variance_floor_mm2;
            for z in lo[2]..=hi[2] {
                for y in lo[1]..=hi[1] {
                    for x in lo[0]..=hi[0] {
                        let Some(keys) = self.buckets.get(&[x, y, z]) else {
                            continue;
                        };
                        for &key in keys {
                            let v = sub(self.topology.position(key), o.position_mm);
                            let sdf = dot(v, o.unit_normal);
                            let perpendicular = (dot(v, v) - sdf * sdf).max(0.0);
                            if sdf.abs() > s.truncation_mm
                                || perpendicular > s.tangent_radius_mm.powi(2)
                            {
                                continue;
                            }
                            let rank = perpendicular;
                            let value = (rank, variance, sdf);
                            let current = selected.entry(key).or_insert(value);
                            if value < *current {
                                *current = value;
                            }
                        }
                    }
                }
            }
        }
        for (key, (_, variance, sdf)) in selected {
            let sample = self.observations.entry(key).or_default();
            let residual = (sdf - sample.sdf_mm).abs();
            let local = (variance + sample.variance_mm2().unwrap_or(0.0)).sqrt();
            let robust = if sample.frames == 0 {
                1.0
            } else {
                match s.robust {
                    super::WeightingMode::Uniform => 1.0,
                    super::WeightingMode::Huber { delta_mm } => {
                        let threshold = f64::from(delta_mm).max(local);
                        if residual > threshold {
                            threshold / residual
                        } else {
                            1.0
                        }
                    }
                    super::WeightingMode::Tukey { c_mm } => {
                        let threshold = f64::from(c_mm).max(local);
                        (1.0 - (residual / threshold).powi(2)).max(0.0).powi(2)
                    }
                }
            };
            let weight = robust * (s.sigma_ref_mm.powi(2) / variance).min(128.0);
            if weight.is_finite() && weight > f64::EPSILON {
                sample.observe(sdf, weight, timestamp);
            } else {
                sample.rejected_frames = sample.rejected_frames.saturating_add(1);
            }
        }
        self.last_frame = Some(timestamp);
        Ok(())
    }

    pub fn extract(&self, min_frames: u32) -> super::TsdfMesh {
        let mut builder = self.topology.march(|key| {
            self.sample(key)
                .filter(|v| v.frames >= min_frames.max(1))
                .map(|v| v.sdf_mm)
        });
        builder.attach(self.topology.coarse_mm, |key| {
            let s = self.observations[&key];
            (
                s.weight as f32,
                s.frames,
                s.variance_mm2().unwrap_or_default().sqrt() as f32,
            )
        });
        builder.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adaptive_edges_transfer_weight_and_frames() {
        let run = |weight| {
            AdaptiveTopology::extract_supported(
                &[([0; 3], false)],
                0.5,
                |k| Some(k[2] as f64 - 1.),
                |_| (weight, 4, 0.),
            )
        };
        let a = run(1.);
        let b = run(10.);
        assert!(!a.vertices.is_empty());
        assert_eq!(a.vertices, b.vertices);
        assert_eq!(a.stats.len(), a.vertices.len());
        assert_eq!(a.stats[0].obs_frames, 4.);
        assert!(a.quality[0] < b.quality[0]);
    }

    #[test]
    fn live_matches_offline_across_transitions_and_sample_gaps() {
        let roots = [
            ([-1, 0, 0], true),
            ([0, -1, 0], false),
            ([0, 0, 0], false),
            ([0, 0, 1], true),
            ([0, 1, 0], true),
            ([1, 0, 0], false),
        ];
        let topology = AdaptiveTopology::new(&roots, 0.47, 1000).unwrap();
        for gaps in [false, true] {
            let field = |[x, y, z]: AdaptiveKey| match (gaps, x, y, z) {
                (true, 0, _, _) => None,
                (true, _, 3, _) => Some(f64::NAN),
                _ => Some(f64::from(x + y - z - 1)),
            };
            let expected = topology.extract(field);
            let actual = AdaptiveTopology::extract_live(&roots, 0.47, field);
            assert!(!expected.indices.is_empty());
            assert_eq!(actual.indices, expected.indices);
            assert_eq!(actual.vertices, expected.vertices);
            assert_eq!(actual.normals, expected.normals);
        }
    }

    #[test]
    fn preview_bounds_use_real_leaf_size_and_origin() {
        let topology =
            AdaptiveTopology::new(&[([-1, 0, 0], false), ([0, 0, 0], true)], 0.5, 1000).unwrap();
        let cells = topology.preview_leaves(|_| true, 32);
        assert_eq!(cells.len(), 9);
        assert!(cells.contains(&([-0.5, 0.0, 0.0], 0.5)));
        assert!(cells.contains(&([0.25, 0.25, 0.25], 0.25)));
        assert!(!cells.contains(&([0.0; 3], 0.5)));
        assert_eq!(topology.preview_leaves(|_| true, 1).len(), 2);
    }

    #[test]
    fn minimum_coarse_spacing_accepts_f32_api_value() {
        assert!(AdaptiveTopology::new(&[([0, 0, 0], true)], f64::from(0.04_f32), 1000).is_ok());
    }

    #[test]
    fn canonical_weighted_observation_counts_frames_not_splats() {
        let mut sample = AdaptiveSample::default();
        sample.observe(0.0, 4.0, 1);
        sample.observe(0.0, 4.0, 1);
        sample.observe(1.0, 1.0, 2);
        assert_eq!(sample.frames, 2);
        assert!((sample.sdf_mm - 0.2).abs() < 1e-12);
        assert!((sample.variance_mm2().unwrap() - 0.16).abs() < 1e-12);
    }

    #[test]
    fn selected_root_owns_eight_fine_cells_without_refining_its_neighbours() {
        let roots = [([-1, 0, 0], false), ([0, 0, 0], true), ([1, 0, 0], false)];
        let cells: Vec<_> = roots
            .into_iter()
            .flat_map(|(k, r)| root_leaves(k, r))
            .collect();
        assert_eq!(cells.iter().filter(|c| c.size == 2).count(), 8);
        assert_eq!(cells.iter().filter(|c| c.size == 4).count(), 2);
    }

    fn topology(n: i32) -> AdaptiveTopology {
        let mut roots = vec![];
        for x in -n..n {
            for y in -n..n {
                for z in -n..n {
                    roots.push(([x, y, z], x == 0 && y == -1 && z == 0));
                }
            }
        }
        AdaptiveTopology::new(&roots, 1.0, 50_000).unwrap()
    }

    #[test]
    fn shared_transition_surface_has_no_open_or_double_edges() {
        let topology = topology(2);
        let mesh = topology.extract(|p| {
            let offset = sub(topology.position(p), [0.19, -0.23, 0.31]);
            Some(dot(offset, offset).sqrt() - 1.21)
        });
        assert!(!mesh.indices.is_empty());
        let mut edges = BTreeMap::new();
        for f in mesh.indices {
            for (a, b) in [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])] {
                let e = edges.entry((a.min(b), a.max(b))).or_insert((0, 0));
                e.0 += 1;
                e.1 += if a < b { 1 } else { -1 };
            }
        }
        assert!(
            edges.values().all(|e| *e == (2, 0)),
            "unpaired or doubled transition edge"
        );
    }

    #[test]
    fn growing_unrefined_domain_does_not_allocate_more_fine_only_samples() {
        let fine = |t: AdaptiveTopology| {
            t.sample_keys()
                .filter(|p| p.iter().any(|x| x.rem_euclid(2) == 1))
                .count()
        };
        assert!(fine(topology(2)) > 0);
        assert_eq!(fine(topology(2)), fine(topology(4)));
    }

    #[test]
    fn missing_samples_do_not_invent_surface_patches() {
        let topology = topology(2);
        let field = |key| Some(topology.position(key)[2] - 0.3);
        let full = topology.extract(field);
        let gap = topology.extract(|key| if key[0] == 0 { None } else { field(key) });
        assert!(!gap.indices.is_empty());
        assert!(gap.face_count() < full.face_count());
        let faces = |m: super::super::TsdfMesh| {
            m.indices
                .into_iter()
                .map(|t| t.map(|i| m.vertices[i as usize].map(f32::to_bits)))
                .collect::<BTreeSet<_>>()
        };
        assert!(faces(gap).is_subset(&faces(full)));
    }
}
