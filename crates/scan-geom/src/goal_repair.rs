//! Goal-directed, quality-adaptive mesh repair operating on dual-surface meshes
//! (triangles and/or quads) extracted from a TSDF volume.
//!
//! The pipeline distinguishes, per vertex, between
//! - **flat** regions (planes) — strong smoothing allowed,
//! - **round** regions (fillets, cylinders) — moderate smoothing for uniform rounds,
//! - **edge** vertices (two tight normal clusters meeting at a sharp dihedral) —
//!   movement restricted to the edge tangent plus plane-intersection snapping so
//!   sharp edges reconstruct burr-free without being rounded away, and
//! - **artifact** vertices (poor TSDF quality: high residual, low view diversity) —
//!   strong smoothing and spike suppression, because they are measurement noise
//!   rather than geometry.
//!
//! Per-vertex TSDF quality (weight, residual, view diversity) scales the smoothing
//! strength locally: low-confidence vertices get more smoothing, well-observed
//! vertices keep their detail.

use crate::SmoothStrength;

/// Per-vertex TSDF/scan quality attributes feeding adaptive repair decisions.
#[derive(Debug, Clone, Copy, Default)]
pub struct VertexQuality {
    /// Blended observation quality in `0.0..=1.0` (coverage × accuracy).
    pub quality: f32,
    /// TSDF SDF-consistency residual EMA in `0.0..=1.0` (higher = conflicting).
    pub residual: f32,
    /// Number of distinct view-direction buckets that observed the cell.
    pub view_diversity: f32,
}

/// Local surface class used to gate smoothing and sharpening.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegionClass {
    /// Smooth plane region — full smoothing strength.
    Flat,
    /// Curved region (fillet, cylinder, freeform) — reduced smoothing for uniform rounds.
    Round,
    /// Two tight normal clusters meet at a sharp dihedral — protected + sharpened.
    Edge,
    /// Measurement artifact (low quality / high residual / single view) — strong repair.
    Artifact,
}

/// Concrete repair parameters; derived from the eight user goal axes
/// (see `scan_api::derive_mesh_recipe`).
#[derive(Debug, Clone, Copy)]
pub struct RepairParams {
    /// Taubin iteration count applied to flat regions.
    pub smooth_iterations_flat: u32,
    /// Taubin iteration count applied to round regions.
    pub smooth_iterations_round: u32,
    /// Taubin λ (μ follows as `-(λ + 0.03)`), volume-preserving pair.
    pub smooth_lambda: f32,
    /// Smoothing strength multiplier for round regions (`0..=1`).
    pub round_strength: f32,
    /// Extra smoothing iterations for artifact vertices.
    pub artifact_extra_iterations: u32,
    /// Minimum dihedral (deg) between the two neighbor normal clusters to call an edge.
    pub edge_angle_deg: f32,
    /// Maximum normal spread (deg) inside a neighborhood to call it flat.
    pub flat_tolerance_deg: f32,
    /// Maximum within-cluster normal spread (deg) for the two-cluster edge test.
    pub cluster_tolerance_deg: f32,
    /// Residual EMA above which low-diversity vertices are treated as artifacts.
    pub artifact_residual: f32,
    /// View-direction diversity below which high-residual vertices are artifacts.
    pub artifact_view_diversity: f32,
    /// Robust MAD multiplier for spike/burr detection.
    pub spike_sigma: f32,
    /// Absolute spike height floor (mm) below which nothing is suppressed.
    pub spike_abs_mm: f32,
    /// Maximum pull toward the local regression plane per suppression pass (mm).
    pub spike_max_pull_mm: f32,
    /// Snap-to-edge iterations (0 = off).
    pub sharpen_iterations: u32,
    /// Maximum snap distance toward the edge line per iteration (mm).
    pub sharpen_max_snap_mm: f32,
    /// Only vertices closer than this to the edge line are snapped (mm).
    pub sharpen_snap_range_mm: f32,
}

impl Default for RepairParams {
    fn default() -> Self {
        Self {
            smooth_iterations_flat: 5,
            smooth_iterations_round: 3,
            smooth_lambda: 0.5,
            round_strength: 0.7,
            artifact_extra_iterations: 2,
            edge_angle_deg: 40.0,
            flat_tolerance_deg: 18.0,
            cluster_tolerance_deg: 30.0,
            artifact_residual: 0.25,
            artifact_view_diversity: 2.0,
            spike_sigma: 4.0,
            spike_abs_mm: 0.15,
            spike_max_pull_mm: 0.5,
            sharpen_iterations: 2,
            sharpen_max_snap_mm: 0.25,
            sharpen_snap_range_mm: 2.0,
        }
    }
}

/// Repair outcome metrics for UI readouts and regression tests.
#[derive(Debug, Clone, Copy, Default)]
pub struct RepairReport {
    pub flat_count: usize,
    pub round_count: usize,
    pub edge_count: usize,
    pub artifact_count: usize,
    pub spikes_suppressed: usize,
    /// Mean absolute snap distance applied to edge vertices (mm).
    pub edge_snap_mean_mm: f32,
    /// Mean dihedral angle (deg) across edge vertices after repair.
    pub edge_dihedral_deg: f32,
}

/// Mesh in the mixed triangle/quad representation used by the repair pipeline.
#[derive(Debug, Clone, Default)]
pub struct RepairMesh {
    pub positions: Vec<[f32; 3]>,
    pub tri_faces: Vec<[u32; 3]>,
    pub quad_faces: Vec<[u32; 4]>,
    /// Per-vertex quality attributes (may be shorter than `positions`; missing = default).
    pub quality: Vec<VertexQuality>,
}

impl RepairMesh {
    pub fn face_count(&self) -> usize {
        self.tri_faces.len() + self.quad_faces.len()
    }
}

#[derive(Clone, Copy, Default)]
struct EdgeData {
    /// Mean normals of the two side clusters (unit vectors).
    na: [f32; 3],
    nb: [f32; 3],
    /// Mean dihedral between the clusters (deg).
    dihedral_deg: f32,
}

struct Adjacency {
    offsets: Vec<u32>,
    neighbors: Vec<u32>,
}

impl Adjacency {
    fn build(vertex_count: usize, tris: &[[u32; 3]], quads: &[[u32; 4]]) -> Self {
        let mut edges: Vec<(u32, u32)> = Vec::with_capacity((tris.len() * 3 + quads.len() * 4) * 2);
        let mut push = |a: u32, b: u32| {
            if a == b {
                return;
            }
            if a < b {
                edges.push((a, b));
                edges.push((b, a));
            } else {
                edges.push((b, a));
                edges.push((a, b));
            }
        };
        for &[a, b, c] in tris {
            push(a, b);
            push(b, c);
            push(c, a);
        }
        for &[a, b, c, d] in quads {
            push(a, b);
            push(b, c);
            push(c, d);
            push(d, a);
        }
        edges.sort_unstable();
        edges.dedup();
        let mut offsets = vec![0u32; vertex_count + 1];
        for &(a, _) in &edges {
            offsets[a as usize + 1] += 1;
        }
        for i in 0..vertex_count {
            offsets[i + 1] += offsets[i];
        }
        let mut neighbors = vec![0u32; edges.len()];
        // edges sorted by (a, b) with both directions present:
        let mut cursor = offsets.clone();
        let mut fill = |a: u32, b: u32, neighbors: &mut [u32], cursor: &mut [u32]| {
            let slot = cursor[a as usize] as usize;
            neighbors[slot] = b;
            cursor[a as usize] += 1;
        };
        for &(a, b) in &edges {
            fill(a, b, &mut neighbors, &mut cursor);
        }
        // The duplicate push (a,b)+(b,a) plus dedup gives each direction exactly once.
        Self { offsets, neighbors }
    }

    #[inline]
    fn neighbors(&self, v: u32) -> &[u32] {
        &self.neighbors[self.offsets[v as usize] as usize..self.offsets[v as usize + 1] as usize]
    }
}

#[inline]
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn len3(a: [f32; 3]) -> f32 {
    dot(a, a).sqrt()
}

#[inline]
fn normalize3(a: [f32; 3]) -> [f32; 3] {
    let l = len3(a);
    if l < 1e-12 {
        [0.0, 0.0, 0.0]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

#[inline]
fn angle_between_deg(a: [f32; 3], b: [f32; 3]) -> f32 {
    let c = dot(a, b).clamp(-1.0, 1.0);
    c.acos().to_degrees()
}

/// Area-weighted smooth vertex normals for mixed tri/quad meshes.
pub fn recompute_normals_mixed(
    positions: &[[f32; 3]],
    tris: &[[u32; 3]],
    quads: &[[u32; 4]],
) -> Vec<[f32; 3]> {
    let mut normals = vec![[0.0f32; 3]; positions.len()];
    let mut accumulate = |tri: [u32; 3], normals: &mut [[f32; 3]]| {
        let a = positions[tri[0] as usize];
        let b = positions[tri[1] as usize];
        let c = positions[tri[2] as usize];
        let n = cross(
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        );
        for &i in &tri {
            let v = &mut normals[i as usize];
            v[0] += n[0];
            v[1] += n[1];
            v[2] += n[2];
        }
    };
    for &[a, b, c] in tris {
        accumulate([a, b, c], &mut normals);
    }
    for &[a, b, c, d] in quads {
        // Split into two triangles sharing the a-c diagonal: (a,b,c) and (a,c,d).
        accumulate([a, b, c], &mut normals);
        accumulate([a, c, d], &mut normals);
    }
    for n in &mut normals {
        *n = normalize3(*n);
    }
    normals
}

/// Mean edge length (mm) across all face edges.
pub fn mean_edge_length(positions: &[[f32; 3]], tris: &[[u32; 3]], quads: &[[u32; 4]]) -> f32 {
    let mut sum = 0.0f64;
    let mut count = 0usize;
    let mut add = |a: [f32; 3], b: [f32; 3], sum: &mut f64, count: &mut usize| {
        *sum += len3([a[0] - b[0], a[1] - b[1], a[2] - b[2]]) as f64;
        *count += 1;
    };
    for &[a, b, c] in tris {
        let pa = positions[a as usize];
        let pb = positions[b as usize];
        let pc = positions[c as usize];
        add(pa, pb, &mut sum, &mut count);
        add(pb, pc, &mut sum, &mut count);
        add(pc, pa, &mut sum, &mut count);
    }
    for &[a, b, c, d] in quads {
        let pa = positions[a as usize];
        let pb = positions[b as usize];
        let pc = positions[c as usize];
        let pd = positions[d as usize];
        add(pa, pb, &mut sum, &mut count);
        add(pb, pc, &mut sum, &mut count);
        add(pc, pd, &mut sum, &mut count);
        add(pd, pa, &mut sum, &mut count);
    }
    if count == 0 {
        0.0
    } else {
        (sum / count as f64) as f32
    }
}

/// Number of open boundary loops (holes) in the mesh.
pub fn boundary_loop_count(tris: &[[u32; 3]], quads: &[[u32; 4]]) -> usize {
    // Directed edges appearing exactly once are boundary half-edges; each undirected
    // boundary edge belongs to exactly one loop. Walk loops by consuming undirected
    // boundary edges (robust even when loops touch at shared corner vertices).
    let mut edges: Vec<(u32, u32)> = Vec::with_capacity(tris.len() * 3 + quads.len() * 4);
    let mut push_dir = |a: u32, b: u32, edges: &mut Vec<(u32, u32)>| {
        if a != b {
            edges.push(if a < b { (a, b) } else { (b, a) });
        }
    };
    for &[a, b, c] in tris {
        push_dir(a, b, &mut edges);
        push_dir(b, c, &mut edges);
        push_dir(c, a, &mut edges);
    }
    for &[a, b, c, d] in quads {
        push_dir(a, b, &mut edges);
        push_dir(b, c, &mut edges);
        push_dir(c, d, &mut edges);
        push_dir(d, a, &mut edges);
    }
    edges.sort_unstable();
    let mut boundary: Vec<(u32, u32)> = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i + 1;
        while j < edges.len() && edges[j] == edges[i] {
            j += 1;
        }
        if j - i == 1 {
            boundary.push(edges[i]);
        }
        i = j;
    }
    if boundary.is_empty() {
        return 0;
    }
    // Adjacency over boundary edges.
    use std::collections::HashMap;
    let mut adj: HashMap<u32, Vec<(u32, usize)>> = HashMap::new();
    for (e, &(a, b)) in boundary.iter().enumerate() {
        adj.entry(a).or_default().push((b, e));
        adj.entry(b).or_default().push((a, e));
    }
    let mut used = vec![false; boundary.len()];
    let mut loops = 0usize;
    for start_edge in 0..boundary.len() {
        if used[start_edge] {
            continue;
        }
        used[start_edge] = true;
        let (start, mut cur) = boundary[start_edge];
        loops += 1;
        // Follow unused boundary edges until back at the start vertex.
        loop {
            if cur == start {
                break;
            }
            let mut advanced = false;
            if let Some(nbrs) = adj.get(&cur) {
                for &(nxt, e) in nbrs {
                    if !used[e] {
                        used[e] = true;
                        cur = nxt;
                        advanced = true;
                        break;
                    }
                }
            }
            if !advanced {
                break; // open chain (shouldn't happen on closed loops)
            }
        }
    }
    loops
}

struct Classifier {
    class: Vec<RegionClass>,
    edge_data: Vec<EdgeData>,
}

/// Per-face normals plus vertex→incident-face adjacency. Face normals stay pure per
/// planar patch (vertex normals average across sharp edges and would smear the
/// two-cluster structure the classifier relies on).
struct FaceField {
    normals: Vec<[f32; 3]>,
    vertex_faces: Vec<Vec<u32>>,
}

impl FaceField {
    fn build(
        vertex_count: usize,
        positions: &[[f32; 3]],
        tris: &[[u32; 3]],
        quads: &[[u32; 4]],
    ) -> Self {
        let mut normals = Vec::with_capacity(tris.len() + quads.len());
        let mut vertex_faces = vec![Vec::new(); vertex_count];
        let mut accumulate = |tri: [u32; 3], normals: &mut Vec<[f32; 3]>| {
            let a = positions[tri[0] as usize];
            let b = positions[tri[1] as usize];
            let c = positions[tri[2] as usize];
            let n = normalize3(cross(
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
            ));
            let fid = normals.len() as u32;
            normals.push(n);
            fid
        };
        for &t in tris {
            let fid = accumulate(t, &mut normals);
            for &v in &t {
                vertex_faces[v as usize].push(fid);
            }
        }
        for &[a, b, c, d] in quads {
            // Two triangles per quad so the face normal set matches render normals.
            for tri in [[a, b, c], [a, c, d]] {
                let fid = accumulate(tri, &mut normals);
                for &v in &tri {
                    vertex_faces[v as usize].push(fid);
                }
            }
        }
        Self {
            normals,
            vertex_faces,
        }
    }
}

fn classify_regions(
    positions: &[[f32; 3]],
    adj: &Adjacency,
    faces: &FaceField,
    quality: &[VertexQuality],
    params: &RepairParams,
) -> Classifier {
    let n = positions.len();
    let mut class = vec![RegionClass::Flat; n];
    let mut edge_data = vec![EdgeData::default(); n];

    // Collect the incident face normals of the vertex, its 1-ring, and its 2-ring
    // for a robust local orientation-spread estimate.
    let mut ring: Vec<u32> = Vec::with_capacity(96);
    for v in 0..n {
        ring.clear();
        ring.extend_from_slice(&faces.vertex_faces[v]);
        let one_ring: Vec<u32> = adj.neighbors(v as u32).to_vec();
        for &nb in &one_ring {
            for &f in &faces.vertex_faces[nb as usize] {
                if !ring.contains(&f) {
                    ring.push(f);
                }
            }
        }
        for &nb in &one_ring {
            for &nb2 in adj.neighbors(nb) {
                if (nb2 as usize) >= n {
                    continue;
                }
                for &f in &faces.vertex_faces[nb2 as usize] {
                    if !ring.contains(&f) {
                        ring.push(f);
                    }
                }
            }
        }

        // Artifact gating first: poor TSDF quality marks measurement noise.
        let q = quality.get(v).copied().unwrap_or_default();
        if q.residual > params.artifact_residual
            && q.view_diversity < params.artifact_view_diversity
        {
            class[v] = RegionClass::Artifact;
            continue;
        }

        // Find the maximum-angle normal pair in the neighborhood.
        let mut best = (0usize, 0usize, 0.0f32); // (ring index i, ring index j, angle)
        for (i, &a) in ring.iter().enumerate() {
            for (j, &b) in ring.iter().enumerate().skip(i + 1) {
                let ang = angle_between_deg(faces.normals[a as usize], faces.normals[b as usize]);
                if ang > best.2 {
                    best = (i, j, ang);
                }
            }
        }
        if best.2 < params.flat_tolerance_deg {
            class[v] = RegionClass::Flat;
            continue;
        }
        if best.2 < params.edge_angle_deg {
            class[v] = RegionClass::Round;
            continue;
        }
        // Cluster the neighborhood face normals with union-find (normals within
        // `cluster_tolerance_deg` merge). A genuine sharp feature has 2-3 tight
        // clusters with large pairwise angles between their means; round surfaces
        // (cylinders, fillets) chain-merge into a single wide cluster.
        let mut comp: Vec<usize> = (0..ring.len()).collect();
        fn find_comp(comp: &mut [usize], mut x: usize) -> usize {
            while comp[x] != x {
                let p = comp[x];
                comp[x] = comp[p];
                x = p;
            }
            x
        }
        for i in 0..ring.len() {
            for j in (i + 1)..ring.len() {
                let ang = angle_between_deg(
                    faces.normals[ring[i] as usize],
                    faces.normals[ring[j] as usize],
                );
                if ang <= params.cluster_tolerance_deg {
                    let (ri, rj) = (find_comp(&mut comp, i), find_comp(&mut comp, j));
                    if ri != rj {
                        comp[rj] = ri;
                    }
                }
            }
        }
        let mut clusters: Vec<(usize, [f32; 3])> = Vec::new(); // (count, sum normal)
        for i in 0..ring.len() {
            let root = find_comp(&mut comp, i);
            match clusters.iter_mut().find(|(slot, _)| *slot == root) {
                Some((_, sum)) => {
                    let nu = faces.normals[ring[i] as usize];
                    sum[0] += nu[0];
                    sum[1] += nu[1];
                    sum[2] += nu[2];
                }
                None => clusters.push((root, faces.normals[ring[i] as usize])),
            }
        }
        if !(2..=3).contains(&clusters.len()) {
            class[v] = RegionClass::Round;
            continue;
        }
        let means: Vec<[f32; 3]> = clusters.iter().map(|(_, s)| normalize3(*s)).collect();
        let mut all_sharp = true;
        for i in 0..means.len() {
            for j in (i + 1)..means.len() {
                if angle_between_deg(means[i], means[j]) < params.edge_angle_deg {
                    all_sharp = false;
                }
            }
        }
        if !all_sharp {
            class[v] = RegionClass::Round;
            continue;
        }
        // Edge: side normals = the two largest clusters (for a 3-cluster corner the
        // third side is still protected from smoothing because Edge vertices freeze).
        let mut order: Vec<usize> = (0..clusters.len()).collect();
        // Cluster sizes via a second pass over the ring.
        let mut sizes = vec![0usize; clusters.len()];
        for i in 0..ring.len() {
            let root = find_comp(&mut comp, i);
            if let Some(pos) = clusters.iter().position(|(slot, _)| *slot == root) {
                sizes[pos] += 1;
            }
        }
        order.sort_by_key(|&i| std::cmp::Reverse(sizes[i]));
        let mean_a = means[order[0]];
        let mean_b = means[order[1]];
        let dihedral = angle_between_deg(mean_a, mean_b);
        class[v] = RegionClass::Edge;
        edge_data[v] = EdgeData {
            na: mean_a,
            nb: mean_b,
            dihedral_deg: dihedral,
        };
    }
    Classifier { class, edge_data }
}

/// Robust spike/burr suppression: pull vertices whose height over their 1-ring
/// regression plane is a statistical outlier back onto that plane, bounded by
/// `spike_max_pull_mm` per pass. Edge vertices and their neighbors are skipped so
/// genuine sharp corners survive.
fn suppress_spikes(
    positions: &mut [[f32; 3]],
    normals: &[[f32; 3]],
    adj: &Adjacency,
    class: &[RegionClass],
    params: &RepairParams,
) -> usize {
    let n = positions.len();
    // Signed height over the local plane (centroid + vertex normal).
    let mut heights = vec![0.0f32; n];
    let mut valid = vec![false; n];
    for v in 0..n {
        if class[v] == RegionClass::Edge {
            continue;
        }
        let nbs = adj.neighbors(v as u32);
        if nbs.len() < 3 {
            continue;
        }
        let mut c = [0.0f64; 3];
        for &nb in nbs {
            let p = positions[nb as usize];
            c[0] += f64::from(p[0]);
            c[1] += f64::from(p[1]);
            c[2] += f64::from(p[2]);
        }
        let inv = 1.0 / nbs.len() as f64;
        c[0] *= inv;
        c[1] *= inv;
        c[2] *= inv;
        let nv = normals[v];
        let p = positions[v];
        heights[v] = ((p[0] as f64 - c[0]) * f64::from(nv[0])
            + (p[1] as f64 - c[1]) * f64::from(nv[1])
            + (p[2] as f64 - c[2]) * f64::from(nv[2])) as f32;
        valid[v] = true;
    }
    // Robust threshold from median + MAD of the height distribution.
    let mut sample: Vec<f32> = heights
        .iter()
        .zip(valid.iter())
        .filter(|(_, v)| **v)
        .map(|(&h, _)| h.abs())
        .collect();
    if sample.len() < 16 {
        return 0;
    }
    sample.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median = sample[sample.len() / 2];
    let mad = sample[sample.len() / 4]
        .abs()
        .max(sample[3 * sample.len() / 4] - median)
        .max(1e-6);
    let threshold = (median + params.spike_sigma * 1.4826 * mad).max(params.spike_abs_mm);

    let mut suppressed = 0usize;
    for v in 0..n {
        if !valid[v] || heights[v].abs() <= threshold {
            continue;
        }
        // Skip vertices adjacent to edges: spikes there are usually the edge itself
        // poking through a rounding (handled by sharpening, not flattening).
        if adj
            .neighbors(v as u32)
            .iter()
            .any(|&nb| class.get(nb as usize) == Some(&RegionClass::Edge))
        {
            continue;
        }
        let nbs = adj.neighbors(v as u32);
        let mut c = [0.0f64; 3];
        for &nb in nbs {
            let p = positions[nb as usize];
            c[0] += f64::from(p[0]);
            c[1] += f64::from(p[1]);
            c[2] += f64::from(p[2]);
        }
        let inv = 1.0 / nbs.len() as f64;
        c[0] *= inv;
        c[1] *= inv;
        c[2] *= inv;
        // Pull back toward the plane, clamped per pass.
        let pull = heights[v].abs().min(params.spike_max_pull_mm);
        let dir = normalize3(normals[v]);
        let sign = if heights[v] >= 0.0 { -1.0 } else { 1.0 };
        let p = &mut positions[v];
        for k in 0..3 {
            p[k] += sign * pull * dir[k];
        }
        suppressed += 1;
    }
    suppressed
}

/// Quality-weighted, region-aware Taubin smoothing.
///
/// Flat regions receive full-strength λ/μ Taubin iterations, round regions a reduced
/// strength for uniform rounds, artifacts extra iterations, and edge vertices move
/// only along the edge tangent so sharp dihedral angles are never rounded away.
fn adaptive_smooth(
    positions: &mut [[f32; 3]],
    adj: &Adjacency,
    class: &[RegionClass],
    edge_data: &[EdgeData],
    quality: &[VertexQuality],
    params: &RepairParams,
) {
    let n = positions.len();
    let max_iters = params
        .smooth_iterations_flat
        .max(params.smooth_iterations_round)
        .max(params.smooth_iterations_flat + params.artifact_extra_iterations)
        .max(params.smooth_iterations_round + params.artifact_extra_iterations);
    if max_iters == 0 {
        return;
    }
    let mu = -(params.smooth_lambda + 0.03);
    let base_iters = |c: RegionClass| -> u32 {
        match c {
            RegionClass::Flat | RegionClass::Artifact => params.smooth_iterations_flat,
            RegionClass::Round => params.smooth_iterations_round,
            RegionClass::Edge => 0,
        }
    };
    let strength = |v: usize, c: RegionClass| -> f32 {
        let mut s = match c {
            RegionClass::Flat | RegionClass::Artifact => 1.0,
            RegionClass::Round => params.round_strength,
            RegionClass::Edge => 0.0,
        };
        // Quality-adaptive scaling: noisy low-quality vertices smooth more,
        // well-observed vertices keep their detail.
        let q = quality.get(v).copied().unwrap_or_default();
        if q.quality > 0.0 || q.residual > 0.0 {
            // Attenuate rather than amplify: a flat region starts at unity,
            // so the old multiplier saturated for *every* quality value.
            let confidence = q.quality.clamp(0., 1.) * (1. - q.residual.clamp(0., 1.));
            s *= 1. - 0.75 * confidence;
        }
        // Amplifying both Taubin steps above unity caused 50,222,424 mm spikes
        // after 14 pairs on low-confidence observations. Confidence can raise a
        // reduced regional strength, but must never amplify the base pair.
        s.clamp(0.0, 1.0)
    };

    let mut buf = positions.to_vec();
    for iter in 0..max_iters {
        for &(lambda) in &[params.smooth_lambda, mu] {
            let src: Vec<[f32; 3]> = buf.clone();
            for v in 0..n {
                let c = class[v];
                let iters = base_iters(c)
                    + if c == RegionClass::Artifact {
                        params.artifact_extra_iterations
                    } else {
                        0
                    };
                let active = match c {
                    RegionClass::Edge => false,
                    _ => iter < iters,
                };
                if !active {
                    continue;
                }
                let nbs = adj.neighbors(v as u32);
                if nbs.is_empty() {
                    continue;
                }
                let mut centroid = [0.0f64; 3];
                let mut total = 0.;
                for &nb in nbs {
                    let p = src[nb as usize];
                    let w = quality
                        .get(nb as usize)
                        .map_or(0., |q| f64::from(q.quality.clamp(0., 1.)));
                    total += w;
                    for k in 0..3 {
                        centroid[k] += w * f64::from(p[k]);
                    }
                }
                if total == 0. {
                    // Legacy geometry without any measured neighbors.
                    for &nb in nbs {
                        for k in 0..3 {
                            centroid[k] += f64::from(src[nb as usize][k]);
                        }
                    }
                    total = nbs.len() as f64;
                }
                let inv = 1.0 / total;
                centroid[0] *= inv;
                centroid[1] *= inv;
                centroid[2] *= inv;
                let mut d = [
                    centroid[0] - f64::from(src[v][0]),
                    centroid[1] - f64::from(src[v][1]),
                    centroid[2] - f64::from(src[v][2]),
                ];
                let w = strength(v, c) * lambda;
                d[0] *= f64::from(w);
                d[1] *= f64::from(w);
                d[2] *= f64::from(w);
                buf[v] = [
                    src[v][0] + d[0] as f32,
                    src[v][1] + d[1] as f32,
                    src[v][2] + d[2] as f32,
                ];
            }
        }
    }
    // Tangential cleanup on edges: slide along the edge tangent to remove jitter
    // without touching the cross-edge position.
    if params.smooth_iterations_flat > 0 || params.smooth_iterations_round > 0 {
        let src = buf.clone();
        for v in 0..n {
            if class[v] != RegionClass::Edge {
                continue;
            }
            let ed = edge_data[v];
            let t = normalize3(cross(ed.na, ed.nb));
            if len3(t) < 0.5 {
                continue;
            }
            let nbs = adj.neighbors(v as u32);
            if nbs.is_empty() {
                continue;
            }
            let mut centroid = [0.0f64; 3];
            for &nb in nbs {
                let p = src[nb as usize];
                centroid[0] += f64::from(p[0]);
                centroid[1] += f64::from(p[1]);
                centroid[2] += f64::from(p[2]);
            }
            let inv = 1.0 / nbs.len() as f64;
            centroid[0] *= inv;
            centroid[1] *= inv;
            centroid[2] *= inv;
            let d = [
                centroid[0] - f64::from(src[v][0]),
                centroid[1] - f64::from(src[v][1]),
                centroid[2] - f64::from(src[v][2]),
            ];
            let dt = d[0] * f64::from(t[0]) + d[1] * f64::from(t[1]) + d[2] * f64::from(t[2]);
            let w = f64::from(params.smooth_lambda * 0.5);
            buf[v] = [
                (f64::from(src[v][0]) + w * dt * f64::from(t[0])) as f32,
                (f64::from(src[v][1]) + w * dt * f64::from(t[1])) as f32,
                (f64::from(src[v][2]) + w * dt * f64::from(t[2])) as f32,
            ];
        }
    }
    positions.copy_from_slice(&buf);
}

/// Snap edge vertices toward the intersection line of their two adjacent cluster
/// planes. Moves are clamped to `sharpen_max_snap_mm` per iteration and only apply
/// within `sharpen_snap_range_mm` of the edge, so rounded edges sharpen while
/// everything else (and degenerate configurations) stays untouched — sharp edges
/// reconstruct burr-free without inventing spikes.
fn sharpen_edges(
    positions: &mut [[f32; 3]],
    normals: &[[f32; 3]],
    adj: &Adjacency,
    class: &[RegionClass],
    edge_data: &[EdgeData],
    params: &RepairParams,
) -> (usize, f32) {
    if params.sharpen_iterations == 0 {
        return (0, 0.0);
    }
    let n = positions.len();
    let mut snapped = 0usize;
    let mut snap_sum = 0.0f64;
    let mut buf = positions.to_vec();
    for _ in 0..params.sharpen_iterations {
        for v in 0..n {
            if class[v] != RegionClass::Edge {
                continue;
            }
            let ed = edge_data[v];
            let c_na_nb = cross(ed.na, ed.nb);
            let t = normalize3(c_na_nb);
            if len3(t) < 0.5 {
                continue;
            }
            // Fit side planes: centroid + mean normal of same-side neighbors.
            let mut fit = |pick_a: bool| -> Option<([f32; 3], [f32; 3])> {
                let mut c = [0.0f64; 3];
                let mut cnt = 0usize;
                for &nb in adj.neighbors(v as u32) {
                    let nb = nb as usize;
                    if nb >= n {
                        continue;
                    }
                    let nu = normals[nb];
                    let alpha = angle_between_deg(nu, ed.na);
                    let beta = angle_between_deg(nu, ed.nb);
                    // Skip intermediate normals (averaged across the crease); assign
                    // the rest to the side their normal is closer to.
                    if alpha.min(beta) > 25.0 {
                        continue;
                    }
                    let side_a = alpha < beta;
                    if side_a == pick_a {
                        let p = buf[nb];
                        c[0] += f64::from(p[0]);
                        c[1] += f64::from(p[1]);
                        c[2] += f64::from(p[2]);
                        cnt += 1;
                    }
                }
                if cnt < 1 {
                    return None;
                }
                let inv = 1.0 / cnt as f64;
                let centroid = [
                    (c[0] * inv) as f32,
                    (c[1] * inv) as f32,
                    (c[2] * inv) as f32,
                ];
                let nrm = if pick_a { ed.na } else { ed.nb };
                Some((nrm, centroid))
            };
            let (Some((na, ca)), Some((nb, cb))) = (fit(true), fit(false)) else {
                continue;
            };
            let da = dot(na, ca);
            let db = dot(nb, cb);
            // Line intersection of planes na·x = da, nb·x = db with unit tangent
            // t = normalize(na × nb):
            // p = (da (nb × t) + db (t × na)) / |na × nb|
            // (na·(nb×t) = |na×nb| for unit t, so the denominator is the plain
            // cross-product length, not its square).
            let denom = dot(c_na_nb, c_na_nb).max(1e-9).sqrt();
            let nbt = cross(nb, t);
            let tna = cross(t, na);
            let p0 = [
                (da * nbt[0] + db * tna[0]) / denom,
                (da * nbt[1] + db * tna[1]) / denom,
                (da * nbt[2] + db * tna[2]) / denom,
            ];
            // Project vertex onto the line.
            let pv = buf[v];
            let rel = [pv[0] - p0[0], pv[1] - p0[1], pv[2] - p0[2]];
            let s = dot(rel, t);
            let proj = [p0[0] + s * t[0], p0[1] + s * t[1], p0[2] + s * t[2]];
            let dist = len3([pv[0] - proj[0], pv[1] - proj[1], pv[2] - proj[2]]);
            if dist > params.sharpen_snap_range_mm || dist < 1e-6 {
                continue;
            }
            let step = dist.min(params.sharpen_max_snap_mm);
            let dir = [
                (proj[0] - pv[0]) / dist,
                (proj[1] - pv[1]) / dist,
                (proj[2] - pv[2]) / dist,
            ];
            buf[v] = [
                pv[0] + step * dir[0],
                pv[1] + step * dir[1],
                pv[2] + step * dir[2],
            ];
            snapped += 1;
            snap_sum += f64::from(step);
        }
    }
    positions.copy_from_slice(&buf);
    let mean = if snapped > 0 {
        (snap_sum / snapped as f64) as f32
    } else {
        0.0
    };
    (snapped, mean)
}

/// Run the full goal-directed repair pipeline over `mesh` in place.
pub fn goal_repair(mesh: &mut RepairMesh, params: &RepairParams) -> RepairReport {
    let mut report = RepairReport::default();
    if mesh.positions.is_empty() || mesh.face_count() == 0 {
        return report;
    }
    let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
    let mut normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
    let faces = FaceField::build(
        mesh.positions.len(),
        &mesh.positions,
        &mesh.tri_faces,
        &mesh.quad_faces,
    );

    let classifier = classify_regions(&mesh.positions, &adj, &faces, &mesh.quality, params);
    for &c in &classifier.class {
        match c {
            RegionClass::Flat => report.flat_count += 1,
            RegionClass::Round => report.round_count += 1,
            RegionClass::Edge => report.edge_count += 1,
            RegionClass::Artifact => report.artifact_count += 1,
        }
    }

    report.spikes_suppressed = suppress_spikes(
        &mut mesh.positions,
        &normals,
        &adj,
        &classifier.class,
        params,
    );

    adaptive_smooth(
        &mut mesh.positions,
        &adj,
        &classifier.class,
        &classifier.edge_data,
        &mesh.quality,
        params,
    );

    normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
    let (snapped, snap_mean) = sharpen_edges(
        &mut mesh.positions,
        &normals,
        &adj,
        &classifier.class,
        &classifier.edge_data,
        params,
    );
    report.edge_snap_mean_mm = snap_mean;
    let _ = snapped;

    // Mean dihedral across remaining edges after repair.
    if report.edge_count > 0 {
        let mut sum = 0.0f64;
        let mut cnt = 0usize;
        for v in 0..mesh.positions.len() {
            if classifier.class[v] != RegionClass::Edge {
                continue;
            }
            // Re-derive dihedral from current neighbors.
            let ed = classifier.edge_data[v];
            let mut sum_a = [0.0f32; 3];
            let mut sum_b = [0.0f32; 3];
            for &f in &faces.vertex_faces[v] {
                let nu = faces.normals[f as usize];
                if dot(nu, ed.na) >= dot(nu, ed.nb) {
                    sum_a[0] += nu[0];
                    sum_a[1] += nu[1];
                    sum_a[2] += nu[2];
                } else {
                    sum_b[0] += nu[0];
                    sum_b[1] += nu[1];
                    sum_b[2] += nu[2];
                }
            }
            let a = normalize3(sum_a);
            let b = normalize3(sum_b);
            if len3(a) > 0.1 && len3(b) > 0.1 {
                sum += f64::from(angle_between_deg(a, b));
                cnt += 1;
            }
        }
        if cnt > 0 {
            report.edge_dihedral_deg = (sum / cnt as f64) as f32;
        }
    }
    report
}

/// Fill open boundary holes up to `max_perimeter_mm` (triangle fans appended; the
/// mesh then carries a mixed tri/quad topology).
pub fn fill_boundary_holes(mesh: &mut RepairMesh, max_perimeter_mm: f32) -> usize {
    if mesh.quad_faces.is_empty() {
        return crate::fill_holes(&mut mesh.positions, &mut mesh.tri_faces, max_perimeter_mm);
    }
    // Boundary detection needs a full face set: triangulate quads temporarily, fill,
    // then keep only the newly appended fan triangles.
    let mut tris = mesh.tri_faces.clone();
    for &[a, b, c, d] in &mesh.quad_faces {
        tris.push([a, b, c]);
        tris.push([a, c, d]);
    }
    let orig_len = tris.len();
    let mut positions = mesh.positions.clone();
    let added = crate::fill_holes(&mut positions, &mut tris, max_perimeter_mm);
    if added > 0 {
        mesh.positions = positions;
        mesh.tri_faces.extend_from_slice(&tris[orig_len..]);
    }
    added
}

/// Merge coplanar adjacent triangle pairs into quads (quad-dominant simplification
/// topology). Returns the number of quads created. For the same ordered input,
/// ties use canonical edge vertex IDs; greedy matching is not globally optimal.
/// Neighbour triangles are expected to have consistent winding.
pub fn tris_to_quads_coplanar(
    positions: &[[f32; 3]],
    tris: &mut Vec<[u32; 3]>,
    quads: &mut Vec<[u32; 4]>,
    max_dihedral_deg: f32,
) -> usize {
    use std::collections::HashMap;
    // Map undirected edges to the triangles using them.
    let mut edge_tris: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    let mut key = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
    for (t, &[a, b, c]) in tris.iter().enumerate() {
        edge_tris.entry(key(a, b)).or_default().push(t as u32);
        edge_tris.entry(key(b, c)).or_default().push(t as u32);
        edge_tris.entry(key(c, a)).or_default().push(t as u32);
    }
    let face_normal = |tri: [u32; 3]| -> [f32; 3] {
        let (a, b, c) = (
            positions[tri[0] as usize],
            positions[tri[1] as usize],
            positions[tri[2] as usize],
        );
        normalize3(cross(
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        ))
    };
    let mut used = vec![false; tris.len()];
    let mut created = 0usize;
    // Prefer interior edges of low curvature: process in order of flatness.
    let mut candidates: Vec<(f32, u32, u32)> = Vec::new();
    for ((a, b), users) in &edge_tris {
        if users.len() != 2 {
            continue;
        }
        let (t0, t1) = (users[0] as usize, users[1] as usize);
        let dihedral = angle_between_deg(face_normal(tris[t0]), face_normal(tris[t1]));
        if dihedral <= max_dihedral_deg {
            candidates.push((dihedral, *a, *b));
        }
    }
    // A total order makes equal-flatness greedy choices independent of HashMap
    // iteration: canonical undirected vertex IDs break ties, not geometry heuristics.
    candidates.sort_by(|x, y| {
        x.0.total_cmp(&y.0)
            .then_with(|| x.1.cmp(&y.1))
            .then_with(|| x.2.cmp(&y.2))
    });
    for (_, a, b) in candidates {
        let users = &edge_tris[&(a, b)];
        let (t0, t1) = (users[0] as usize, users[1] as usize);
        if used[t0] || used[t1] {
            continue;
        }
        // Keep the shared edge as the quad's 0-2 diagonal, so the standard
        // quad split recovers the original two triangles without changing support.
        let find_third = |tri: [u32; 3]| -> u32 {
            let is_ab = |v: u32| v == a || v == b;
            if is_ab(tri[0]) && is_ab(tri[1]) {
                tri[2]
            } else if is_ab(tri[1]) && is_ab(tri[2]) {
                tri[0]
            } else {
                tri[1]
            }
        };
        let tri0 = tris[t0];
        let tri1 = tris[t1];
        let x = find_third(tri0);
        let y = find_third(tri1);
        if x == y {
            continue;
        }
        // Canonical edge IDs do not encode orientation: follow tri0's actual
        // directed edge. For consistently wound neighbours tri1 follows opposite.
        let forward = (0..3).any(|i| tri0[i] == a && tri0[(i + 1) % 3] == b);
        quads.push(if forward { [b, x, a, y] } else { [a, x, b, y] });
        used[t0] = true;
        used[t1] = true;
        created += 1;
    }
    if created > 0 {
        let mut write = 0usize;
        for read in 0..tris.len() {
            if !used[read] {
                tris[write] = tris[read];
                write += 1;
            }
        }
        tris.truncate(write);
    }
    created
}

/// Balanced kd-tree over reference points for nearest-point deviation queries.
struct KdTree {
    points: Vec<[f32; 3]>,
    /// Flat node array: `left`/`right` are node indices; `u32::MAX` = absent.
    nodes: Vec<KdNode>,
    root: u32,
}

#[derive(Clone, Copy)]
struct KdNode {
    point_idx: u32,
    left: u32,
    right: u32,
    axis: u8,
}

impl KdTree {
    fn build(points: Vec<[f32; 3]>) -> Self {
        let n = points.len();
        if n == 0 {
            return Self {
                points,
                nodes: Vec::new(),
                root: u32::MAX,
            };
        }
        let mut indices: Vec<u32> = (0..n as u32).collect();
        let mut nodes: Vec<KdNode> = Vec::with_capacity(n);
        // Recursive median-split builder appending nodes depth-first.
        fn build_range(indices: &mut [u32], points: &[[f32; 3]], nodes: &mut Vec<KdNode>) -> u32 {
            let mid = indices.len() / 2;
            // Split along the widest axis of the slice.
            let mut min = [f32::MAX; 3];
            let mut max = [f32::MIN; 3];
            for &i in indices.iter() {
                for k in 0..3 {
                    min[k] = min[k].min(points[i as usize][k]);
                    max[k] = max[k].max(points[i as usize][k]);
                }
            }
            let axis = (0..3)
                .max_by(|a, b| {
                    (max[*a] - min[*a])
                        .partial_cmp(&(max[*b] - min[*b]))
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap_or(0) as u8;
            indices.sort_unstable_by(|a, b| {
                points[*a as usize][axis as usize]
                    .partial_cmp(&points[*b as usize][axis as usize])
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            let (left_idx, right_idx) = indices.split_at_mut(mid);
            let node = KdNode {
                point_idx: right_idx[0],
                left: u32::MAX,
                right: u32::MAX,
                axis,
            };
            let slot = nodes.len() as u32;
            nodes.push(node);
            let left = if left_idx.is_empty() {
                u32::MAX
            } else {
                build_range(left_idx, points, nodes)
            };
            let right = if right_idx.len() <= 1 {
                u32::MAX
            } else {
                build_range(&mut right_idx[1..], points, nodes)
            };
            nodes[slot as usize].left = left;
            nodes[slot as usize].right = right;
            slot
        }
        let root = build_range(&mut indices, &points, &mut nodes);
        Self {
            points,
            nodes,
            root,
        }
    }

    fn nearest(&self, query: [f32; 3]) -> Option<(f32, [f32; 3])> {
        if self.root == u32::MAX {
            return None;
        }
        let mut best_dist2 = f32::INFINITY;
        let mut best_point = self.points[0];
        fn visit(
            tree: &KdTree,
            node: u32,
            query: [f32; 3],
            best_dist2: &mut f32,
            best_point: &mut [f32; 3],
        ) {
            if node == u32::MAX {
                return;
            }
            let nd = tree.nodes[node as usize];
            let p = tree.points[nd.point_idx as usize];
            let d2 =
                (p[0] - query[0]).powi(2) + (p[1] - query[1]).powi(2) + (p[2] - query[2]).powi(2);
            if d2 < *best_dist2 {
                *best_dist2 = d2;
                *best_point = p;
            }
            let diff = query[nd.axis as usize] - p[nd.axis as usize];
            let (near, far) = if diff < 0.0 {
                (nd.left, nd.right)
            } else {
                (nd.right, nd.left)
            };
            visit(tree, near, query, best_dist2, best_point);
            if diff * diff < *best_dist2 {
                visit(tree, far, query, best_dist2, best_point);
            }
        }
        visit(self, self.root, query, &mut best_dist2, &mut best_point);
        Some((best_dist2.sqrt(), best_point))
    }
}

/// Signed per-vertex deviation (mm) of mesh vertices against a reference point
/// cloud (e.g. the original scan cloud). Sign follows the vertex normal: positive
/// along the normal, negative against it.
pub fn deviation_to_cloud(
    positions: &[[f32; 3]],
    normals: &[[f32; 3]],
    cloud: &[[f32; 3]],
) -> Vec<f32> {
    let tree = KdTree::build(cloud.to_vec());
    positions
        .iter()
        .zip(normals.iter().chain(std::iter::repeat(&[0.0, 1.0, 0.0])))
        .map(|(&p, &n)| match tree.nearest(p) {
            Some((dist, nearest)) => {
                let dir = [p[0] - nearest[0], p[1] - nearest[1], p[2] - nearest[2]];
                let l = len3(dir);
                if l < 1e-9 {
                    0.0
                } else {
                    let sign = dot(dir, n).signum();
                    dist * if sign == 0.0 { 1.0 } else { sign }
                }
            }
            None => 0.0,
        })
        .collect()
}

/// Re-export of the preset smoothing API for downstream recipe mapping.
pub fn taubin_from_preset(strength: SmoothStrength) -> (u32, f32, f32) {
    strength.params()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Welded cube shell with optional 45° edge chamfer: sharp-edge test geometry.
    /// Built from 6 face grids + 12 chamfer rectangles + 8 corner triangles with
    /// position-welded vertices, so edge rows genuinely connect both adjacent faces.
    fn build_chamfer_cube(half: f32, n: usize, chamfer: f32) -> RepairMesh {
        let mut positions: Vec<[f32; 3]> = Vec::new();
        let mut quads: Vec<[u32; 4]> = Vec::new();
        let mut tris: Vec<[u32; 3]> = Vec::new();
        let mut index_of: std::collections::HashMap<(i32, i32, i32), u32> =
            std::collections::HashMap::new();
        let q = 1000; // position quantization for welding (µm)
        let mut vid = |p: [f32; 3], positions: &mut Vec<[f32; 3]>| -> u32 {
            let key = (
                (p[0] * q as f32).round() as i32,
                (p[1] * q as f32).round() as i32,
                (p[2] * q as f32).round() as i32,
            );
            *index_of.entry(key).or_insert_with(|| {
                positions.push(p);
                (positions.len() - 1) as u32
            })
        };
        let h = half;
        let c = chamfer.max(0.0);
        let hf = h - c;
        let step = 2.0 * hf / n.max(1) as f32;

        // 6 faces: axis `a` fixed at ±h, the other two coords in [-hf, hf].
        for axis in 0..3usize {
            for &sign in &[h, -h] {
                let (ua, va) = ((axis + 1) % 3, (axis + 2) % 3);
                for iu in 0..n {
                    for iv in 0..n {
                        let corner = |iu: usize, iv: usize| -> [f32; 3] {
                            let u = -hf + iu as f32 * step;
                            let v = -hf + iv as f32 * step;
                            let mut p = [0.0f32; 3];
                            p[axis] = sign;
                            p[ua] = u;
                            p[va] = v;
                            p
                        };
                        let a = vid(corner(iu, iv), &mut positions);
                        let b = vid(corner(iu + 1, iv), &mut positions);
                        let c2 = vid(corner(iu + 1, iv + 1), &mut positions);
                        let d = vid(corner(iu, iv + 1), &mut positions);
                        quads.push([a, b, c2, d]);
                    }
                }
            }
        }

        if c > 1e-6 {
            // 12 chamfer rectangles between each pair of adjacent faces:
            // sp·p + sq·q = 2h - c, p = sp·(h - c·t), q = sq·(hf + c·t), r ∈ [-hf, hf].
            for p_axis in 0..3usize {
                for q_axis in (p_axis + 1)..3 {
                    let r_axis = 3 - p_axis - q_axis;
                    for &sp in &[1.0f32, -1.0] {
                        for &sq in &[1.0f32, -1.0] {
                            let band_step = c / n.max(1) as f32;
                            let r_step = 2.0 * hf / n.max(1) as f32;
                            let corner = |it: usize, ir: usize| -> [f32; 3] {
                                let t = it as f32 / n as f32;
                                let p = sp * (h - c * t);
                                let qq = sq * (hf + c * t);
                                let r = -hf + ir as f32 * r_step;
                                let mut pos = [0.0f32; 3];
                                pos[p_axis] = p;
                                pos[q_axis] = qq;
                                pos[r_axis] = r;
                                pos
                            };
                            let _ = band_step;
                            for it in 0..n {
                                for ir in 0..n {
                                    let a = vid(corner(it, ir), &mut positions);
                                    let b = vid(corner(it + 1, ir), &mut positions);
                                    let c2 = vid(corner(it + 1, ir + 1), &mut positions);
                                    let d = vid(corner(it, ir + 1), &mut positions);
                                    quads.push([a, b, c2, d]);
                                }
                            }
                        }
                    }
                }
            }
            // 8 corner triangles closing the three chamfer bands at each cube corner.
            for &sx in &[1.0f32, -1.0] {
                for &sy in &[1.0f32, -1.0] {
                    for &sz in &[1.0f32, -1.0] {
                        let v1 = vid([sx * h, sy * hf, sz * hf], &mut positions);
                        let v2 = vid([sx * hf, sy * h, sz * hf], &mut positions);
                        let v3 = vid([sx * hf, sy * hf, sz * h], &mut positions);
                        tris.push([v1, v2, v3]);
                    }
                }
            }
        }

        // Fix winding: every face normal must point away from the origin.
        let centroid = |ids: &[u32]| -> [f32; 3] {
            let mut c = [0.0f32; 3];
            for &i in ids {
                let p = positions[i as usize];
                c[0] += p[0];
                c[1] += p[1];
                c[2] += p[2];
            }
            let inv = 1.0 / ids.len() as f32;
            [c[0] * inv, c[1] * inv, c[2] * inv]
        };
        for quad in &mut quads {
            let a = positions[quad[0] as usize];
            let b = positions[quad[1] as usize];
            let c2 = positions[quad[2] as usize];
            let nrm = cross(
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c2[0] - a[0], c2[1] - a[1], c2[2] - a[2]],
            );
            let ctr = centroid(quad);
            if dot(nrm, ctr) < 0.0 {
                quad.swap(1, 3);
            }
        }
        for tri in &mut tris {
            let a = positions[tri[0] as usize];
            let b = positions[tri[1] as usize];
            let c2 = positions[tri[2] as usize];
            let nrm = cross(
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c2[0] - a[0], c2[1] - a[1], c2[2] - a[2]],
            );
            let ctr = centroid(tri);
            if dot(nrm, ctr) < 0.0 {
                tri.swap(1, 2);
            }
        }

        RepairMesh {
            positions,
            tri_faces: tris,
            quad_faces: quads,
            quality: Vec::new(),
        }
    }

    /// Open cylinder barrel (round test geometry) with optional radius noise.
    fn build_cylinder(
        radius: f32,
        height: f32,
        seg: usize,
        rings: usize,
        noise: f32,
    ) -> RepairMesh {
        let mut positions = Vec::new();
        let mut quads = Vec::new();
        let mut rng = 12345u64;
        let mut rand = || {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 33) as f32 / (u32::MAX as f32)) * 2.0 - 1.0
        };
        for r in 0..=rings {
            let z = -height / 2.0 + height * r as f32 / rings as f32;
            for s in 0..seg {
                let theta = 2.0 * std::f32::consts::PI * s as f32 / seg as f32;
                let nz = if noise > 0.0 { rand() * noise } else { 0.0 };
                let rad = radius + nz;
                positions.push([rad * theta.cos(), rad * theta.sin(), z]);
            }
        }
        for r in 0..rings {
            for s in 0..seg {
                let i = |rr: usize, ss: usize| -> u32 { (rr * seg + (ss % seg)) as u32 };
                quads.push([i(r, s), i(r, s + 1), i(r + 1, s + 1), i(r + 1, s)]);
            }
        }
        RepairMesh {
            positions,
            tri_faces: Vec::new(),
            quad_faces: quads,
            quality: Vec::new(),
        }
    }

    #[test]
    fn classifies_cube_faces_flat_edges_edge() {
        let mut mesh = build_chamfer_cube(10.0, 12, 0.0);
        let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
        let normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let params = RepairParams::default();
        let faces = FaceField::build(
            mesh.positions.len(),
            &mesh.positions,
            &mesh.tri_faces,
            &mesh.quad_faces,
        );
        let cl = classify_regions(&mesh.positions, &adj, &faces, &[], &params);
        let flat = cl.class.iter().filter(|c| **c == RegionClass::Flat).count();
        let edge = cl.class.iter().filter(|c| **c == RegionClass::Edge).count();
        let round = cl
            .class
            .iter()
            .filter(|c| **c == RegionClass::Round)
            .count();
        assert!(
            flat > mesh.positions.len() / 3,
            "flat={flat} of {}",
            mesh.positions.len()
        );
        assert!(edge > mesh.positions.len() / 50, "edge={edge}");
        // A perfect cube has no genuinely round regions.
        assert_eq!(round, 0, "cube must not classify round regions");
    }

    #[test]
    fn classifies_cylinder_barrel_as_round() {
        let mesh = build_cylinder(8.0, 20.0, 36, 12, 0.0);
        let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
        let normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let params = RepairParams::default();
        let faces = FaceField::build(
            mesh.positions.len(),
            &mesh.positions,
            &mesh.tri_faces,
            &mesh.quad_faces,
        );
        let cl = classify_regions(&mesh.positions, &adj, &faces, &[], &params);
        let round = cl
            .class
            .iter()
            .filter(|c| **c == RegionClass::Round)
            .count();
        let edge = cl.class.iter().filter(|c| **c == RegionClass::Edge).count();
        assert!(
            round > mesh.positions.len() / 2,
            "round={round} of {}",
            mesh.positions.len()
        );
        assert_eq!(edge, 0, "cylinder barrel must not contain hard edges");
    }

    #[test]
    fn spike_suppression_pulls_planted_burrs_back() {
        let mut mesh = build_chamfer_cube(10.0, 14, 0.0);
        let n = mesh.positions.len();
        let adj = Adjacency::build(n, &mesh.tri_faces, &mesh.quad_faces);
        let normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let params = RepairParams::default();
        let faces = FaceField::build(
            mesh.positions.len(),
            &mesh.positions,
            &mesh.tri_faces,
            &mesh.quad_faces,
        );
        let cl = classify_regions(&mesh.positions, &adj, &faces, &[], &params);
        // Plant three 2 mm burrs on face centers (avoid edge vertices).
        let mut planted = Vec::new();
        for (v, &c) in cl.class.iter().enumerate() {
            if c == RegionClass::Flat
                && planted.len() < 3
                && adj
                    .neighbors(v as u32)
                    .iter()
                    .all(|&nb| cl.class[nb as usize] == RegionClass::Flat)
            {
                let nz = normals[v];
                mesh.positions[v] = [
                    mesh.positions[v][0] + 2.0 * nz[0],
                    mesh.positions[v][1] + 2.0 * nz[1],
                    mesh.positions[v][2] + 2.0 * nz[2],
                ];
                planted.push(v);
            }
        }
        assert_eq!(planted.len(), 3);
        let originals: Vec<[f32; 3]> = planted.iter().map(|&v| mesh.positions[v]).collect();
        let suppressed = suppress_spikes(&mut mesh.positions, &normals, &adj, &cl.class, &params);
        assert!(suppressed >= 3, "suppressed={suppressed}");
        // The burr vertices must have been pulled back toward their pre-burr position
        // (i.e. toward the surface plane) by at least 0.3 mm.
        for (i, &v) in planted.iter().enumerate() {
            let dx = mesh.positions[v][0] - originals[i][0];
            let dy = mesh.positions[v][1] - originals[i][1];
            let dz = mesh.positions[v][2] - originals[i][2];
            let moved = (dx * dx + dy * dy + dz * dz).sqrt();
            assert!(
                moved >= 0.3,
                "burr vertex only moved {moved:.3} mm toward the surface"
            );
        }
    }

    #[test]
    fn flat_smoothing_trusts_measured_neighbors_and_protects_supported_center() {
        let adj = Adjacency::build(3, &[[0, 1, 2]], &[]);
        let run = |q: [f32; 3]| {
            let mut p = [[0., 0., 0.], [1., 0., 1.], [0., 1., -1.]];
            let quality = q.map(|quality| VertexQuality {
                quality,
                ..Default::default()
            });
            adaptive_smooth(
                &mut p,
                &adj,
                &[RegionClass::Flat, RegionClass::Edge, RegionClass::Edge],
                &[EdgeData::default(); 3],
                &quality,
                &RepairParams {
                    smooth_iterations_flat: 1,
                    ..Default::default()
                },
            );
            p[0][2]
        };
        assert!(run([0.01, 1., 0.01]) > 0.);
        assert!(run([0.01, 0.01, 1.]) < 0.);
        assert!(run([0.95, 1., 0.01]).abs() < run([0.01, 1., 0.01]).abs());
    }

    #[test]
    fn adaptive_smoothing_keeps_cube_dihedral_naive_taubin_rounds_it() {
        // Slightly noisy cube: region-aware smoothing must keep the 90° dihedral
        // while plain Taubin visibly rounds it.
        let mut mesh = build_chamfer_cube(10.0, 12, 0.0);
        let mut rng = 999u64;
        let mut rand = || {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 33) as f32 / (u32::MAX as f32)) * 2.0 - 1.0
        };
        for p in &mut mesh.positions {
            for k in 0..3 {
                p[k] += rand() * 0.05;
            }
        }
        let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
        let normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let params = RepairParams {
            sharpen_iterations: 0,
            ..Default::default()
        };
        let faces = FaceField::build(
            mesh.positions.len(),
            &mesh.positions,
            &mesh.tri_faces,
            &mesh.quad_faces,
        );
        let cl = classify_regions(&mesh.positions, &adj, &faces, &[], &params);
        adaptive_smooth(
            &mut mesh.positions,
            &adj,
            &cl.class,
            &cl.edge_data,
            &[],
            &params,
        );
        let post = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        // Measure mean edge dihedral after adaptive smoothing.
        let mut dihedral_sum = 0.0f64;
        let mut cnt = 0usize;
        for v in 0..mesh.positions.len() {
            if cl.class[v] != RegionClass::Edge {
                continue;
            }
            let ed = cl.edge_data[v];
            let mut sum_a = [0.0f32; 3];
            let mut sum_b = [0.0f32; 3];
            for &f in &faces.vertex_faces[v] {
                let nu = faces.normals[f as usize];
                if dot(nu, ed.na) >= dot(nu, ed.nb) {
                    sum_a[0] += nu[0];
                    sum_a[1] += nu[1];
                    sum_a[2] += nu[2];
                } else {
                    sum_b[0] += nu[0];
                    sum_b[1] += nu[1];
                    sum_b[2] += nu[2];
                }
            }
            let a = normalize3(sum_a);
            let b = normalize3(sum_b);
            if len3(a) > 0.1 && len3(b) > 0.1 {
                dihedral_sum += f64::from(angle_between_deg(a, b));
                cnt += 1;
            }
        }
        let adaptive_dihedral = dihedral_sum / cnt.max(1) as f64;
        assert!(
            adaptive_dihedral > 84.0,
            "adaptive smoothing rounded the cube edge to {adaptive_dihedral:.1}°"
        );

        // Naive Taubin on the same noisy cube for comparison.
        let mut naive = build_chamfer_cube(10.0, 12, 0.0);
        let mut rng2 = 999u64;
        let mut rand2 = || {
            rng2 = rng2
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng2 >> 33) as f32 / (u32::MAX as f32)) * 2.0 - 1.0
        };
        for p in &mut naive.positions {
            for k in 0..3 {
                p[k] += rand2() * 0.05;
            }
        }
        let mut tris: Vec<[u32; 3]> = Vec::new();
        for &[a, b, c, d] in &naive.quad_faces {
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }
        let mut positions = naive.positions.clone();
        crate::taubin_smooth(&mut positions, &tris, 5, 0.5, -0.53);
        naive.positions = positions;
        let post_naive = recompute_normals_mixed(&naive.positions, &[], &naive.quad_faces);
        // Same measurement on the naive mesh using the same edge vertex set.
        let faces_naive = FaceField::build(
            naive.positions.len(),
            &naive.positions,
            &[],
            &naive.quad_faces,
        );
        let mut dihedral_sum = 0.0f64;
        let mut cnt = 0usize;
        for v in 0..naive.positions.len() {
            if cl.class[v] != RegionClass::Edge {
                continue;
            }
            let ed = cl.edge_data[v];
            let mut sum_a = [0.0f32; 3];
            let mut sum_b = [0.0f32; 3];
            for &f in &faces_naive.vertex_faces[v] {
                let nu = faces_naive.normals[f as usize];
                if dot(nu, ed.na) >= dot(nu, ed.nb) {
                    sum_a[0] += nu[0];
                    sum_a[1] += nu[1];
                    sum_a[2] += nu[2];
                } else {
                    sum_b[0] += nu[0];
                    sum_b[1] += nu[1];
                    sum_b[2] += nu[2];
                }
            }
            let a = normalize3(sum_a);
            let b = normalize3(sum_b);
            if len3(a) > 0.1 && len3(b) > 0.1 {
                dihedral_sum += f64::from(angle_between_deg(a, b));
                cnt += 1;
            }
        }
        let naive_dihedral = dihedral_sum / cnt.max(1) as f64;
        assert!(
            naive_dihedral < adaptive_dihedral,
            "naive Taubin ({naive_dihedral:.1}°) should round edges more than adaptive ({adaptive_dihedral:.1}°)"
        );
    }

    #[test]
    fn sharpening_snaps_chamfer_band_toward_true_edge() {
        // A chamfered cube edge (45° band) emulates TSDF edge rounding; adding noise and
        // sharpening must pull band boundary vertices back toward the exact
        // face∩chamfer intersection lines.
        let mut mesh = build_chamfer_cube(10.0, 8, 2.0);
        let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
        let normals = recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let params = RepairParams::default();
        let faces = FaceField::build(
            mesh.positions.len(),
            &mesh.positions,
            &mesh.tri_faces,
            &mesh.quad_faces,
        );
        let cl = classify_regions(&mesh.positions, &adj, &faces, &[], &params);
        // Perturb every vertex along its normal (±0.1 mm scatter).
        let mut rng = 4242u64;
        let mut rand = || {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 33) as f32 / (u32::MAX as f32)) * 2.0 - 1.0
        };
        for (v, p) in mesh.positions.iter_mut().enumerate() {
            let n = normals[v];
            let amp = rand() * 0.1;
            for k in 0..3 {
                p[k] += amp * n[k];
            }
        }
        // Ideal feature lines: face∩chamfer lines at p = ±h & q = ±hf (and swapped).
        // Distance of an edge vertex to its nearest ideal line.
        let h = 10.0f32;
        let hf = 8.0f32;
        let dist_to_ideal = |p: [f32; 3]| -> f32 {
            let mut best = f32::INFINITY;
            for &a in &[h, -h] {
                for &b in &[hf, -hf] {
                    for (i, j) in [(0usize, 1usize), (0usize, 2usize), (1usize, 2usize)] {
                        let d1 = ((p[i] - a) * (p[i] - a) + (p[j] - b) * (p[j] - b)).sqrt();
                        let d2 = ((p[i] - b) * (p[i] - b) + (p[j] - a) * (p[j] - a)).sqrt();
                        best = best.min(d1).min(d2);
                    }
                }
            }
            best
        };
        let band: Vec<usize> = (0..mesh.positions.len())
            .filter(|&v| cl.class[v] == RegionClass::Edge)
            .collect();
        assert!(
            !band.is_empty(),
            "chamfer boundaries must classify as edges"
        );
        let before: f64 = band
            .iter()
            .map(|&v| f64::from(dist_to_ideal(mesh.positions[v])))
            .sum::<f64>()
            / band.len() as f64;
        let (snapped, _) = sharpen_edges(
            &mut mesh.positions,
            &normals,
            &adj,
            &cl.class,
            &cl.edge_data,
            &params,
        );
        assert!(snapped > 0, "sharpening must snap edge vertices");
        let after: f64 = band
            .iter()
            .map(|&v| f64::from(dist_to_ideal(mesh.positions[v])))
            .sum::<f64>()
            / band.len() as f64;
        assert!(
            after < before,
            "edge band must move toward the true edge: before={before:.4} after={after:.4}"
        );
    }

    #[test]
    fn cylinder_roundness_improves_with_round_smoothing() {
        let mut mesh = build_cylinder(8.0, 20.0, 48, 20, 0.15);
        let radial_std = |mesh: &RepairMesh| -> f32 {
            let rs: Vec<f32> = mesh
                .positions
                .iter()
                .map(|p| (p[0] * p[0] + p[1] * p[1]).sqrt())
                .collect();
            let mean = rs.iter().sum::<f32>() / rs.len() as f32;
            (rs.iter().map(|r| (r - mean).powi(2)).sum::<f32>() / rs.len() as f32).sqrt()
        };
        let before = radial_std(&mesh);
        let report = goal_repair(&mut mesh, &RepairParams::default());
        let after = radial_std(&mesh);
        assert!(report.round_count > mesh.positions.len() / 2);
        assert!(
            after < before,
            "round-region smoothing must even out the cylinder: {before:.4} -> {after:.4}"
        );
    }

    #[test]
    fn boundary_loops_counted_and_holes_filled() {
        // Plate with a hole: 8×8 grid minus the 2×2 center.
        let mut positions = Vec::new();
        let mut quads = Vec::new();
        let n = 8usize;
        let mut idx = |i: usize, j: usize, positions: &mut Vec<[f32; 3]>| -> u32 {
            positions.push([i as f32, j as f32, 0.0]);
            (positions.len() - 1) as u32
        };
        let mut grid = vec![vec![u32::MAX; n + 1]; n + 1];
        for i in 0..=n {
            for j in 0..=n {
                if (3..=4).contains(&i) && (3..=4).contains(&j) {
                    continue;
                }
                grid[i][j] = idx(i, j, &mut positions);
            }
        }
        for i in 0..n {
            for j in 0..n {
                if (3..=4).contains(&i) && (3..=4).contains(&j) {
                    continue;
                }
                let a = grid[i][j];
                let b = grid[i + 1][j];
                let c = grid[i + 1][j + 1];
                let d = grid[i][j + 1];
                if a != u32::MAX && b != u32::MAX && c != u32::MAX && d != u32::MAX {
                    quads.push([a, b, c, d]);
                }
            }
        }
        assert_eq!(boundary_loop_count(&[], &quads), 2, "outer rim + hole");
        let mut mesh = RepairMesh {
            positions,
            tri_faces: Vec::new(),
            quad_faces: quads,
            quality: Vec::new(),
        };
        // Inner hole perimeter is 8 mm; the outer rim is 28 mm: a 20 mm limit fills
        // only the hole.
        let added = fill_boundary_holes(&mut mesh, 20.0);
        assert!(added >= 4, "expected fan triangles, got {added}");
        assert_eq!(
            boundary_loop_count(&mesh.tri_faces, &mesh.quad_faces),
            1,
            "outer rim must remain open"
        );
    }

    /// Same ordered production input, with fresh HashMaps on every call.
    fn pairing_grid(offset: f32) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
        let n = 4usize;
        let positions = (0..=n)
            .flat_map(|i| (0..=n).map(move |j| [i as f32 + offset, j as f32 + offset, 0.0]))
            .collect();
        let at = |i, j| (i * (n + 1) + j) as u32;
        let mut tris = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                tris.extend([[a, b, c], [a, c, d]]);
            }
        }
        (positions, tris)
    }

    #[test]
    fn coplanar_pairing_repeated_input_has_identical_topology() {
        for offset in [0.0, -7.0] {
            let (positions, input) = pairing_grid(offset);
            let original_positions = positions.clone();
            let mut expected = None;
            for trial in 0..256 {
                let mut tris = input.clone();
                let mut quads = Vec::new();
                let created = tris_to_quads_coplanar(&positions, &mut tris, &mut quads, 10.0);
                assert_eq!(positions, original_positions);
                assert_eq!(2 * created + tris.len(), input.len());
                assert_pairing_support(&positions, &input, &tris, &quads);
                let actual = (created, tris, quads);
                if let Some(ref expected) = expected {
                    assert_eq!(&actual, expected, "offset={offset}, trial={trial}");
                } else {
                    expected = Some(actual);
                }
            }
        }
    }

    fn assert_pairing_support(
        positions: &[[f32; 3]],
        input: &[[u32; 3]],
        tris: &[[u32; 3]],
        quads: &[[u32; 4]],
    ) {
        // The production quad split is (a,b,c)/(a,c,d). Require exactly the
        // original oriented triangles, not just equal total area or vertex sets.
        let canonical = |t: [u32; 3]| {
            *[t, [t[1], t[2], t[0]], [t[2], t[0], t[1]]]
                .iter()
                .min()
                .unwrap()
        };
        let mut expanded = tris.to_vec();
        for &[a, b, c, d] in quads {
            let mut ids = [a, b, c, d];
            ids.sort_unstable();
            assert!(ids.windows(2).all(|w| w[0] != w[1]));
            expanded.extend([[a, b, c], [a, c, d]]);
        }
        for t in &expanded {
            assert!(t.iter().all(|&v| (v as usize) < positions.len()));
            let [a, b, c] = t.map(|v| positions[v as usize]);
            let normal = cross(
                [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
            );
            assert!(
                normal.iter().map(|n| n * n).sum::<f32>() > 0.0,
                "degenerate triangle {t:?}"
            );
        }
        let mut original: Vec<_> = input.iter().copied().map(canonical).collect();
        let mut output: Vec<_> = expanded.into_iter().map(canonical).collect();
        original.sort_unstable();
        output.sort_unstable();
        assert_eq!(output, original, "oriented input surface must be preserved");
    }

    #[test]
    fn coplanar_pairing_preserves_oriented_input_support() {
        let positions = [
            [-3.0, -2.0, 0.0],
            [-2.0, -2.0, 0.0],
            [-2.0, -1.0, 0.0],
            [-3.0, -1.0, 0.0],
        ];
        for input in [vec![[0, 1, 2], [0, 2, 3]], vec![[2, 1, 0], [3, 2, 0]]] {
            let mut tris = input.clone();
            let mut quads = Vec::new();
            assert_eq!(
                tris_to_quads_coplanar(&positions, &mut tris, &mut quads, 10.0),
                1
            );
            assert_pairing_support(&positions, &input, &tris, &quads);
        }
    }

    #[test]
    fn coplanar_pairing_keeps_curvature_priority_and_angle_limit() {
        // Edge (0,1) sorts before (0,2) by IDs, but is bent; the flat pair
        // must win even when both pass the angle limit and compete for tri0.
        let positions = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.25],
            [-1.0, 0.0, 0.0],
        ];
        let input = vec![[0, 1, 2], [1, 0, 3], [0, 2, 4]];
        for trial in 0..128 {
            let mut tris = input.clone();
            let mut quads = Vec::new();
            assert_eq!(
                tris_to_quads_coplanar(&positions, &mut tris, &mut quads, 30.0),
                1
            );
            assert_eq!(tris, vec![input[1]], "trial={trial}");
            assert_eq!(quads, vec![[0, 1, 2, 4]]);
            assert_pairing_support(&positions, &input, &tris, &quads);
        }
        // On the bent pair alone the angle gate still controls eligibility;
        // accepting it must retain the exact two noncoplanar oriented triangles.
        for (limit, expected) in [(5.0, 0), (30.0, 1)] {
            let mut tris = input[..2].to_vec();
            let mut quads = Vec::new();
            assert_eq!(
                tris_to_quads_coplanar(&positions, &mut tris, &mut quads, limit),
                expected
            );
            assert_pairing_support(&positions, &input[..2], &tris, &quads);
        }
    }

    #[test]
    fn coplanar_tri_pairs_merge_into_quads() {
        // Flat 4×4 grid triangulated: nearly all tris should merge into quads.
        let mut positions = Vec::new();
        let mut quads_out = Vec::new();
        let n = 4usize;
        for i in 0..=n {
            for j in 0..=n {
                positions.push([i as f32, j as f32, 0.0]);
            }
        }
        let at = |i: usize, j: usize| -> u32 { (i * (n + 1) + j) as u32 };
        let mut tris = Vec::new();
        for i in 0..n {
            for j in 0..n {
                let a = at(i, j);
                let b = at(i + 1, j);
                let c = at(i + 1, j + 1);
                let d = at(i, j + 1);
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            }
        }
        let created = tris_to_quads_coplanar(&positions, &mut tris, &mut quads_out, 10.0);
        // Most pairs merge; equal-flatness ties now use canonical edge IDs.
        // This is still greedy matching, not a maximum-matching guarantee.
        assert!(created >= 12, "created={created} quads");
        assert!(quads_out.len() >= 12);
        assert!(
            tris.len() <= 8,
            "at most a few triangles stay unpaired, got {}",
            tris.len()
        );
        // Quad vertices must be distinct.
        for q in &quads_out {
            assert_ne!(q[0], q[1]);
            assert_ne!(q[1], q[2]);
            assert_ne!(q[2], q[3]);
            assert_ne!(q[3], q[0]);
        }
    }

    #[test]
    fn kd_tree_deviation_recovers_known_offsets() {
        let cloud: Vec<[f32; 3]> = (0..16)
            .map(|i| [(i % 4) as f32, (i / 4) as f32, 0.0])
            .collect();
        // Query points sit directly above/below cloud points so the nearest-point
        // distance equals the known z offset.
        let positions: Vec<[f32; 3]> = vec![[0.0, 0.0, 0.3], [2.0, 3.0, -0.2]];
        let normals: Vec<[f32; 3]> = vec![[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]];
        let dev = deviation_to_cloud(&positions, &normals, &cloud);
        assert!((dev[0] - 0.3).abs() < 1e-4, "dev0={}", dev[0]);
        assert!((dev[1] + 0.2).abs() < 1e-4, "dev1={}", dev[1]);
    }

    #[test]
    fn adjacency_neighbors_symmetric() {
        let mesh = build_cylinder(5.0, 10.0, 8, 4, 0.0);
        let adj = Adjacency::build(mesh.positions.len(), &mesh.tri_faces, &mesh.quad_faces);
        for v in 0..mesh.positions.len() {
            for &nb in adj.neighbors(v as u32) {
                assert!(
                    adj.neighbors(nb).contains(&(v as u32)),
                    "adjacency must be symmetric"
                );
            }
        }
    }
}
