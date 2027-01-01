//! Sparse Voxel-Hash TSDF volume fusion and Surface Nets triangle mesh extraction.

use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
pub mod adaptive_topology;
mod cloud_support;
mod cold;
use cold::Chunk;
mod composite;
mod face_normals;
pub use composite::OverlapStats;
pub use face_normals::{area_face_normals, equal_face_normals};
pub mod live_adaptive;
#[cfg(test)]
#[path = "tsdf/live_adaptive_tests.rs"]
mod live_adaptive_tests;
mod metric_noise;
pub mod smoothing;
mod subset;
#[cfg(test)]
#[path = "tsdf/subset_tests.rs"]
mod subset_tests;
#[cfg(test)]
mod cow_tests;
mod persistence;

/// Counts voxel contributions, not rejected points or frames.
#[derive(Debug, Default, Clone)]
pub struct SplatReport {
    pub accepted: u64,
    pub correlated: u64,
    pub rejected: u64,
    pub rejected_by_voxel: HashMap<[i32; 3], u64>,
}

/// Recommended CPU worker count for background TSDF extraction.
/// Caps at half of available logical threads (approx. physical cores on SMT CPUs
/// such as AMD Ryzen APUs) while leaving at least 2 threads free for real-time
/// capture, tracking, UI, and iGPU driver work.
pub fn parallel_worker_count() -> usize {
    let avail = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    if avail <= 2 {
        1
    } else {
        (avail / 2).min(avail.saturating_sub(2)).max(2)
    }
}

/// Side length (in voxels) of a spatial chunk used for storage and dirty-chunk extraction.
pub const CHUNK_SIZE: i32 = 8;
const CHUNK_SHIFT: i32 = 3;
const CHUNK_MASK: i32 = CHUNK_SIZE - 1;
const CHUNK_VOXELS: usize = (CHUNK_SIZE * CHUNK_SIZE * CHUNK_SIZE) as usize;

type DualCell = ([i32; 3], [f32; 3], [f32; 3], [u8; 3], f32, VertexStats);

/// Output face type of a dual-surface extraction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MeshTopology {
    /// Standard triangle output (two triangles per sign-changing grid edge).
    #[default]
    Triangles,
    /// Direct quad output: one quad per sign-changing grid edge, no intermediate
    /// triangulation. Quad meshes preserve the natural dual-cell grid structure.
    Quads,
}

/// Dual-cell vertex placement strategy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SurfaceMethod {
    /// Surface Nets: mass point (centroid) of the edge crossings. Fast, very smooth.
    #[default]
    SurfaceNets,
    /// Dual Contouring: Hermite edge data (intersection points + gradient normals) fed into
    /// a per-cell QEF (quadric error minimization) with Tikhonov regularization and in-cell
    /// clamping. Reconstructs sharp edges and corners without burrs, at higher compute cost.
    DualContouring,
}

/// Immutable voxel-key set marking regions excluded from extraction (e.g. voxels whose
/// scan support was deleted by point cloud edits). The volume itself is never modified.
#[derive(Debug, Clone, Default)]
pub struct ExtractionMask {
    removed: HashSet<[i32; 3]>,
}

impl ExtractionMask {
    pub fn is_empty(&self) -> bool {
        self.removed.is_empty()
    }

    pub fn removed_count(&self) -> usize {
        self.removed.len()
    }

    #[inline]
    fn is_removed(&self, key: [i32; 3]) -> bool {
        !self.removed.is_empty() && self.removed.contains(&key)
    }
}

/// Full parameter set for offline mesh extraction from a [`TsdfVolume`].
#[derive(Debug, Clone)]
pub struct ExtractOptions<'a> {
    pub min_weight: f32,
    pub min_obs_frames: u16,
    pub min_component_faces: usize,
    pub topology: MeshTopology,
    pub method: SurfaceMethod,
    /// Optional edit mask: voxels dropped by point cloud editing are treated as absent.
    pub edit_mask: Option<&'a ExtractionMask>,
}

impl Default for ExtractOptions<'_> {
    fn default() -> Self {
        Self {
            min_weight: 1.0,
            min_obs_frames: 1,
            min_component_faces: 0,
            topology: MeshTopology::Triangles,
            method: SurfaceMethod::SurfaceNets,
            edit_mask: None,
        }
    }
}

#[inline]
fn chunk_and_index(key: [i32; 3]) -> ([i32; 3], usize) {
    let ck = [
        key[0] >> CHUNK_SHIFT,
        key[1] >> CHUNK_SHIFT,
        key[2] >> CHUNK_SHIFT,
    ];
    let lx = (key[0] & CHUNK_MASK) as usize;
    let ly = (key[1] & CHUNK_MASK) as usize;
    let lz = (key[2] & CHUNK_MASK) as usize;
    (ck, (lz << (2 * CHUNK_SHIFT)) | (ly << CHUNK_SHIFT) | lx)
}

use crate::math::{Pose3, add, cross, dot, norm, normalize, scale, solve_linear, sub};

/// World-space 3D marker footprint used to bridge masked retro-reflective marker holes
/// in a [`TsdfVolume`] without overwriting real scanned voxels.
#[derive(Debug, Clone, Copy)]
pub struct MarkerHole {
    /// Marker center in the same world coordinate frame as the [`TsdfVolume`] (mm).
    pub center_mm: [f64; 3],
    /// Approximate outward surface normal (unit vector) observed when viewing the marker.
    pub normal: [f64; 3],
    /// Inner retro-reflective dot diameter in mm (typically 3.0 or 6.0).
    pub inner_diameter_mm: f64,
}

/// Robust residual-weighting function applied to the metric SDF residual
/// `r_i = s_obs − s_current` (mm), normalized by its tuning constant
/// (research branch `research/precision-adaptive-tsdf`, Stage 1 estimator).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WeightingMode {
    /// Legacy behaviour: every accepted contribution gets the inverse-variance base
    /// weight `σ_ref² / (σ_i² + floor)` (1.0 when no sigmas are supplied) without any
    /// robust residual down-weighting. Only
    /// `FusionWeighting::UNIFORM` combined with `sigmas_mm = None` reproduces the
    /// historical unit-weight accumulation exactly.
    Uniform,
    /// Huber `w(u) = 1` for `|u| ≤ 1`, else `1/|u|` with `u = r / delta_mm` —
    /// bounds the influence of conflicting observations without discarding them.
    Huber { delta_mm: f32 },
    /// Tukey bisquare `w(u) = (1 − u²)²` for `|u| ≤ 1`, else 0 with `u = r / c_mm` —
    /// fully rejects observations beyond the tuning constant.
    Tukey { c_mm: f32 },
}

/// Weighting policy for [`TsdfVolume::integrate_points_world_weighted`].
///
/// The effective per-voxel contribution is
/// `w_i = robust(r_i / sqrt(σ_i² + floor)) · σ_ref² / (σ_i² + floor)`:
/// inverse-variance weighting (σ_ref-normalized so that `σ_i = σ_ref` contributes
/// weight 1.0) bounded by the robust residual factor. With
/// [`FusionWeighting::UNIFORM`] and no per-point sigmas this reduces to the legacy
/// unit-weight accumulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FusionWeighting {
    /// Robust residual weighting function.
    pub mode: WeightingMode,
    /// Reference standard uncertainty in mm; contributions with `σ_i = σ_ref_mm`
    /// receive base weight 1.0. Also used when no per-point sigma is supplied.
    pub sigma_ref_mm: f32,
    /// Robust scale floor in mm² added to every σ_i² (stand-in for the local-estimate
    /// variance, which is not yet tracked per voxel; documented as an open item in the
    /// research proposal). Also prevents division by zero for σ_i → 0.
    pub sigma_floor_mm2: f32,
}

/// A pre-mutation rejection of a world-space TSDF fusion request.
///
/// Normalized voxel SDF values are decoded with one metric truncation distance per
/// volume. A request may establish that distance only while the volume is empty;
/// changing it after observations exist would silently reinterpret persisted data.
#[derive(Debug, Clone, PartialEq)]
pub enum TsdfIntegrationError {
    InvalidTruncationVoxels(f32),
    TruncationPolicyMismatch {
        configured_mm: f32,
        requested_mm: f32,
    },
    LengthMismatch {
        field: &'static str,
        expected: usize,
        actual: usize,
    },
    InvalidPoint {
        index: usize,
    },
    InvalidNormal {
        index: usize,
    },
    InvalidSigma {
        index: usize,
    },
    InvalidWeighting(&'static str),
}

impl std::fmt::Display for TsdfIntegrationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidTruncationVoxels(value) => {
                write!(f, "invalid TSDF truncation in voxels: {value}")
            }
            Self::TruncationPolicyMismatch {
                configured_mm,
                requested_mm,
            } => write!(
                f,
                "TSDF truncation policy mismatch: volume is configured for {configured_mm} mm, request uses {requested_mm} mm"
            ),
            Self::LengthMismatch {
                field,
                expected,
                actual,
            } => write!(
                f,
                "TSDF {field} length mismatch: expected {expected}, got {actual}"
            ),
            Self::InvalidPoint { index } => {
                write!(f, "invalid non-finite TSDF point at index {index}")
            }
            Self::InvalidNormal { index } => write!(f, "invalid TSDF normal at index {index}"),
            Self::InvalidSigma { index } => write!(f, "invalid TSDF uncertainty at index {index}"),
            Self::InvalidWeighting(reason) => write!(f, "invalid TSDF weighting policy: {reason}"),
        }
    }
}

impl std::error::Error for TsdfIntegrationError {}

impl FusionWeighting {
    /// Validated inputs only. A missing prior is a bootstrap, not a zero SDF.
    pub fn bounded_weight(&self, sigma_mm: f64, residual_mm: Option<f64>) -> f64 {
        let r = f64::from(self.sigma_ref_mm);
        let base =
            (r * r / (sigma_mm.max(r * 0.001).powi(2) + f64::from(self.sigma_floor_mm2))).min(128.);
        let d = residual_mm.unwrap_or_default().abs();
        base * match self.mode {
            WeightingMode::Uniform => 1.,
            WeightingMode::Huber { delta_mm } => {
                let gate = f64::from(delta_mm.max(1e-6));
                gate / d.max(gate)
            }
            WeightingMode::Tukey { c_mm } => (1. - (d / f64::from(c_mm.max(1e-6))).powi(2))
                .max(0.)
                .powi(2),
        }
    }
    /// Exact legacy unit-weight behaviour (default integration path).
    pub const UNIFORM: Self = Self {
        mode: WeightingMode::Uniform,
        sigma_ref_mm: 1.0,
        sigma_floor_mm2: 0.0,
    };
}

impl Default for FusionWeighting {
    fn default() -> Self {
        Self::UNIFORM
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
#[repr(C)]
struct Voxel {
    sdf: f32,
    weight: f32,
    /// Exponential moving average of `|sdf_obs - sdf|` measuring surface consistency/accuracy.
    residual_ema: f32,
    rgb: [f32; 3],
    /// Integration frame counter when this voxel was last updated.
    last_seen: u32,
    /// Bitmask over 26 quantized view directions (3^3 sign buckets minus the zero vector).
    /// Bit i is set when a point observed from bucket i contributed to this voxel, so
    /// `view_mask.count_ones()` measures multi-view coverage (grazing single-view voxels
    /// stay near 1, well-covered voxels approach 8+).
    view_mask: u32,
    /// Number of distinct integration frames that have observed this voxel.
    obs_frames: u16,
    /// True when populated by synthetic marker-hole bridging rather than a real scan observation.
    synthetic: bool,
    // Explicit tail byte: cold storage writes the entire repr(C) object.
    reserved: u8,
}

/// Quantize a unit view direction into one of 26 buckets (`-`/`0`/`+` per axis, excluding
/// the near-zero vector). Bucket 13 (all components < 0.382 in magnitude) maps to `None`.
/// `0.382 ≈ tan(21°)` so each bucket spans a ~42° view cone.
#[inline]
fn view_bucket(v: [f64; 3]) -> Option<u32> {
    let q = |c: f64| {
        if c > 0.382 {
            1i32
        } else if c < -0.382 {
            -1i32
        } else {
            0i32
        }
    };
    let idx = (q(v[0]) + 1) * 9 + (q(v[1]) + 1) * 3 + (q(v[2]) + 1);
    if idx == 13 {
        return None;
    }
    let idx = if idx > 13 { idx - 1 } else { idx };
    Some(idx as u32)
}

/// Per-vertex aggregation of the TSDF quality fields backing quality-adaptive repair.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct VertexStats {
    /// Mean accumulated observation weight of the 8 cell corners.
    pub weight: f32,
    /// Mean number of distinct observation frames.
    pub obs_frames: f32,
    /// Mean TSDF consistency residual (0 = perfectly consistent, 1 = conflicting).
    pub residual_ema: f32,
    /// Mean number of distinct view-direction buckets that observed the cell (0..=26).
    pub view_diversity: f32,
}

impl VertexStats {
    /// Corner-mean aggregation over the 8 voxels of a dual cell.
    fn from_corners(corners: &[Voxel; 8]) -> Self {
        let mut acc = Self::default();
        for c in corners {
            if c.synthetic {
                continue;
            }
            acc.weight += c.weight;
            acc.obs_frames += f32::from(c.obs_frames);
            acc.residual_ema += c.residual_ema;
            acc.view_diversity += c.view_mask.count_ones() as f32;
        }
        acc.weight /= 8.0;
        acc.obs_frames /= 8.0;
        acc.residual_ema /= 8.0;
        acc.view_diversity /= 8.0;
        acc
    }
}

/// Extracted triangle/quad mesh from a [`TsdfVolume`].
#[derive(Debug, Clone, Default)]
pub struct TsdfMesh {
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    /// Per-vertex scan quality/confidence in `0.0..=1.0` derived from voxel observation count
    /// and SDF consistency residual (0.0 = sparse/noisy light blue, 1.0 = dense & accurate orange).
    pub quality: Vec<f32>,
    /// Per-vertex raw TSDF quality aggregation (weights, observation counts, residuals, view
    /// diversity). Populated by the full-volume extraction paths; chunk preview extraction
    /// leaves it empty.
    pub stats: Vec<VertexStats>,
    pub indices: Vec<[u32; 3]>,
    /// Quad faces emitted by `MeshTopology::Quads` extraction. A mesh carries either
    /// `indices` (Triangles), `quads` (Quads), or both (e.g. triangle-based hole fills
    /// appended to a quad mesh).
    pub quads: Vec<[u32; 4]>,
}

impl TsdfMesh {
    /// Total face count (triangles + quads).
    pub fn face_count(&self) -> usize {
        self.indices.len() + self.quads.len()
    }

    /// Remove disconnected face islands with fewer than `min_faces` faces (triangles +
    /// quads) whenever at least one component meets the threshold (preserving early small
    /// preview frames). Also compacts vertex attributes to drop orphaned vertices.
    pub fn remove_small_components(&mut self, min_faces: usize) {
        self.filter_components(min_faces, false);
    }

    /// Experimental minimum connected area 0.02 mm²; never modify positions.
    pub fn filter_metric_islands(&mut self) {
        self.filter_components(1, true);
    }

    fn filter_components(&mut self, min_faces: usize, metric: bool) {
        let n_verts = self.vertices.len();
        if min_faces == 0 || n_verts == 0 || (self.indices.is_empty() && self.quads.is_empty()) {
            return;
        }
        let mut parent: Vec<u32> = (0..n_verts as u32).collect();
        fn find(parent: &mut [u32], mut x: u32) -> u32 {
            while parent[x as usize] != x {
                let p = parent[x as usize];
                parent[x as usize] = parent[p as usize];
                x = p;
            }
            x
        }
        let mut union = |a: u32, b: u32| {
            let ra = find(&mut parent, a);
            let rb = find(&mut parent, b);
            if ra != rb {
                parent[rb as usize] = ra;
            }
        };
        for &[a, b, c] in &self.indices {
            if (a as usize) < n_verts && (b as usize) < n_verts && (c as usize) < n_verts {
                union(a, b);
                union(b, c);
            }
        }
        for &[a, b, c, d] in &self.quads {
            if (a as usize) < n_verts && (b as usize) < n_verts && (c as usize) < n_verts {
                union(a, b);
                union(b, c);
                union(c, d);
            }
        }
        let mut support = vec![0f64; n_verts];
        let threshold = if metric { 0.02 } else { min_faces as f64 };
        let area = |a: u32, b: u32, c: u32| {
            use crate::math::{cross, dot, sub};
            let p = |i: u32| self.vertices[i as usize].map(f64::from);
            let n = cross(sub(p(b), p(a)), sub(p(c), p(a)));
            dot(n, n).sqrt() * 0.5
        };
        for &[a, b, c] in &self.indices {
            if [a, b, c].iter().all(|&i| (i as usize) < n_verts) {
                support[find(&mut parent, a) as usize] += if metric { area(a, b, c) } else { 1. };
            }
        }
        for &[a, b, c, d] in &self.quads {
            if [a, b, c, d].iter().all(|&i| (i as usize) < n_verts) {
                support[find(&mut parent, a) as usize] += if metric {
                    area(a, b, c) + area(a, c, d)
                } else {
                    1.
                };
            }
        }
        if !metric && !support.iter().any(|&v| v >= threshold) {
            return;
        }
        // Build the keep-remap first, then compact each attribute array independently.
        let mut remap = vec![u32::MAX; n_verts];
        let mut next: u32 = 0;
        for (oi, slot) in remap.iter_mut().enumerate() {
            let root = find(&mut parent, oi as u32) as usize;
            if support[root] >= threshold {
                *slot = next;
                next += 1;
            }
        }
        let kept: Vec<usize> = remap
            .iter()
            .enumerate()
            .filter_map(|(i, &r)| (r != u32::MAX).then_some(i))
            .collect();
        fn compact_kept<T: Clone>(arr: &mut Vec<T>, kept: &[usize], n_verts: usize) {
            // Some extractors supply only geometry. Missing attributes must
            // stay absent, rather than panicking or synthesizing confidence.
            if arr.len() != n_verts {
                arr.clear();
                return;
            }
            let out: Vec<T> = kept.iter().map(|&i| arr[i].clone()).collect();
            *arr = out;
        }
        compact_kept(&mut self.vertices, &kept, n_verts);
        compact_kept(&mut self.normals, &kept, n_verts);
        compact_kept(&mut self.colors, &kept, n_verts);
        compact_kept(&mut self.quality, &kept, n_verts);
        compact_kept(&mut self.stats, &kept, n_verts);
        self.indices.retain_mut(|tri| {
            for v in tri.iter_mut() {
                match remap[*v as usize] {
                    u32::MAX => return false,
                    r => *v = r,
                }
            }
            true
        });
        self.quads.retain_mut(|quad| {
            for v in quad.iter_mut() {
                match remap[*v as usize] {
                    u32::MAX => return false,
                    r => *v = r,
                }
            }
            true
        });
    }
}

/// Extracted surface vertices (without triangle indices) for a single `CHUNK_SIZE^3` TSDF chunk.
#[derive(Debug, Clone, Default)]
pub struct TsdfChunkSurface {
    /// Per dual vertex: local cell index plus the three sign-changing outgoing
    /// edges. Lets display code recover supported faces without a second TSDF pass.
    pub preview_cells: Vec<u16>,
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub quality: Vec<f32>,
}

/// Sparse chunk-hashed Truncated Signed Distance Field for real-time 60 fps volumetric fusion.
#[derive(Clone)]
pub struct TsdfVolume {
    metric_noise: bool,
    pub voxel_size_mm: f32,
    pub trunc_dist_mm: f32,
    frame_counter: u32,
    // Continuations own their index and dirty set, but share untouched voxel arrays.
    chunks: HashMap<[i32; 3], Chunk>,
    voxel_count: usize,
    dirty_chunks: HashSet<[i32; 3]>,
}

#[derive(Clone, Copy)]
enum ReplayModifier<'a> {
    Frozen(&'a TsdfVolume),
    Soft { inverse_half_mm: f64 },
    Radial { inverse_half_squared: f64, support: Option<&'a [f32]> },
}

// Surface Nets requires all eight samples of the cell containing the hit.
// At fine spacing a stripe may have no adjacent sample to fill the far corner.
// Cover only that cell in addition to the normal tangent disc, never extend the SDF band.
#[inline]
fn covers_hit_cell(vs: f64, x: f64, y: f64, z: f64) -> bool {
    vs <= f64::from(0.2_f32) && [x, y, z].iter().all(|&d| d >= -vs && d < vs)
}

impl TsdfVolume {
    pub fn new(voxel_size_mm: f32) -> Self {
        let vs = voxel_size_mm.max(0.02);
        Self {
            metric_noise: false,
            voxel_size_mm: vs,
            trunc_dist_mm: vs * 2.0,
            frame_counter: 0,
            chunks: HashMap::default(),
            voxel_count: 0,
            dirty_chunks: HashSet::default(),
        }
    }

    pub fn voxel_count(&self) -> usize {
        self.voxel_count
    }

    /// Return a bounded, deterministic sample of measured near-surface voxels.
    /// Keys index the lower corner (the TSDF sample lies half a voxel inward).
    pub fn preview_voxel_origins(&self, limit: usize) -> Vec<[f32; 3]> {
        if limit == 0 {
            return Vec::new();
        }
        let mut chunks: Vec<_> = self.chunks.keys().copied().collect();
        chunks.sort_unstable();
        let stride = chunks.len().div_ceil(limit).max(1);
        let per_chunk = (limit / chunks.len().min(limit).max(1)).max(1);
        let mut out = Vec::new();
        for chunk in chunks.into_iter().step_by(stride) {
            let slots = self.chunks[&chunk]
                .iter()
                .enumerate()
                .filter(|(_, v)| v.weight > 0.0 && !v.synthetic && v.sdf.abs() <= 0.5);
            for (i, _) in slots.take(per_chunk) {
                out.push(std::array::from_fn(|axis| {
                    let local = (i >> (axis * CHUNK_SHIFT as usize)) & CHUNK_MASK as usize;
                    (chunk[axis] * CHUNK_SIZE + local as i32) as f32 * self.voxel_size_mm
                }));
            }
        }
        out
    }

    #[inline]
    fn get_voxel(&self, key: [i32; 3]) -> Option<Voxel> {
        let (ck, idx) = chunk_and_index(key);
        self.chunks
            .get(&ck)
            .map(|c| c[idx])
            .filter(|v| v.weight > 0.0)
    }

    #[inline]
    fn voxel_mut(&mut self, key: [i32; 3]) -> &mut Voxel {
        let (ck, idx) = chunk_and_index(key);
        let chunk = self
            .chunks
            .entry(ck)
            .or_insert_with(Chunk::empty);
        let slot = &mut chunk.write(self.frame_counter)[idx];
        if slot.weight == 0.0 {
            self.voxel_count += 1;
        }
        slot
    }

    #[inline]
    fn insert_voxel(&mut self, key: [i32; 3], voxel: Voxel) {
        let slot = self.voxel_mut(key);
        *slot = voxel;
    }

    /// Drain and return all chunk coordinates whose voxels were added, updated, or evicted
    /// since the previous call.
    pub fn take_dirty_chunks(&mut self) -> Vec<[i32; 3]> {
        self.dirty_chunks.drain().collect()
    }

    pub fn has_dirty_chunks(&self) -> bool {
        !self.dirty_chunks.is_empty()
    }

    /// Mark every currently allocated chunk dirty so callers re-extract the full live surface
    /// (e.g. after toggling noise-filter thresholds).
    pub fn mark_all_chunks_dirty(&mut self) {
        for &ck in self.chunks.keys() {
            self.dirty_chunks.insert(ck);
        }
    }

    /// Mark all `CHUNK_SIZE^3` chunks whose 2x2x2 dual cells read `key` as a corner.
    #[inline]
    fn mark_voxel_dirty(&mut self, key: [i32; 3]) {
        let pad = if self.metric_noise { 2 } else { 0 };
        let cx0 = (key[0] - 1 - pad) >> CHUNK_SHIFT;
        let cx1 = (key[0] + pad) >> CHUNK_SHIFT;
        let cy0 = (key[1] - 1 - pad) >> CHUNK_SHIFT;
        let cy1 = (key[1] + pad) >> CHUNK_SHIFT;
        let cz0 = (key[2] - 1 - pad) >> CHUNK_SHIFT;
        let cz1 = (key[2] + pad) >> CHUNK_SHIFT;
        for cz in cz0..=cz1 {
            for cy in cy0..=cy1 {
                for cx in cx0..=cx1 {
                    self.dirty_chunks.insert([cx, cy, cz]);
                }
            }
        }
    }

    /// Evict stale isolated low-weight or low-frame-count noise voxels (`weight < min_weight` or
    /// `obs_frames < min_weight.ceil()`) that have not been reinforced for at least
    /// `max_age_frames` integration calls and are not 6-connected to a confirmed surface voxel.
    ///
    /// Returns the number of pruned voxels.
    pub fn prune_noise_voxels(&mut self, min_weight: f32, max_age_frames: u32) -> usize {
        let now = self.frame_counter;
        let min_frames = min_weight.ceil().clamp(1.0, f32::from(u16::MAX)) as u16;
        let is_confirmed =
            |v: Voxel| !v.synthetic && v.weight >= min_weight && v.obs_frames >= min_frames;

        // First collect stale low-count candidates that are NOT adjacent to any confirmed
        // surface voxel, so denoising evicts floating confetti without eroding real scan regions.
        let mut evicted = Vec::new();
        for (&ck, chunk) in &self.chunks {
            let bx = ck[0] << CHUNK_SHIFT;
            let by = ck[1] << CHUNK_SHIFT;
            let bz = ck[2] << CHUNK_SHIFT;
            for (idx, &v) in chunk.iter().enumerate() {
                if v.weight == 0.0
                    || is_confirmed(v)
                    || now.wrapping_sub(v.last_seen) < max_age_frames
                {
                    continue;
                }
                let lx = (idx as i32) & CHUNK_MASK;
                let ly = ((idx as i32) >> CHUNK_SHIFT) & CHUNK_MASK;
                let lz = (idx as i32) >> (2 * CHUNK_SHIFT);
                let key = [bx + lx, by + ly, bz + lz];
                let touches_confirmed = [
                    [key[0] - 1, key[1], key[2]],
                    [key[0] + 1, key[1], key[2]],
                    [key[0], key[1] - 1, key[2]],
                    [key[0], key[1] + 1, key[2]],
                    [key[0], key[1], key[2] - 1],
                    [key[0], key[1], key[2] + 1],
                ]
                .into_iter()
                .any(|nb| self.get_voxel(nb).is_some_and(is_confirmed));
                if !touches_confirmed {
                    evicted.push(key);
                }
            }
        }

        if evicted.is_empty() {
            return 0;
        }
        let mut touched_chunks = HashSet::default();
        for &k in &evicted {
            let (ck, idx) = chunk_and_index(k);
            if let Some(chunk) = self.chunks.get_mut(&ck)
                && chunk[idx].weight > 0.0
            {
                chunk.write(self.frame_counter)[idx] = Voxel::default();
                touched_chunks.insert(ck);
            }
        }
        for ck in touched_chunks {
            if self
                .chunks
                .get(&ck)
                .is_some_and(|c| c.iter().all(|v| v.weight == 0.0))
            {
                self.chunks.remove(&ck);
            }
        }
        let removed = evicted.len();
        self.voxel_count -= removed;
        for k in evicted {
            self.mark_voxel_dirty(k);
        }
        removed
    }

    /// Integrate oriented surface points (with normals & RGB) into the sparse TSDF volume.
    ///
    /// Updates voxels along a `±trunc_dist_mm` band around each point along its surface normal.
    pub fn integrate_points(
        &mut self,
        points_local: &[[f64; 3]],
        normals_local: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        pose: &Pose3,
    ) {
        let _ = self.integrate_points_with_progress(
            points_local,
            normals_local,
            colors,
            pose,
            &mut |_| true,
        );
    }

    /// Cancellable [`integrate_points`](Self::integrate_points).
    ///
    /// `progress` is invoked with the index of the last processed point every 4096 points;
    /// returning `false` aborts the integration. Points already integrated stay integrated
    /// (the volume remains a valid partial fusion). Returns `true` when fully integrated,
    /// `false` when cancelled.
    pub fn integrate_points_with_progress(
        &mut self,
        points_local: &[[f64; 3]],
        normals_local: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        pose: &Pose3,
        progress: &mut dyn FnMut(usize) -> bool,
    ) -> bool {
        self.frame_counter = self.frame_counter.wrapping_add(1);
        let frame_id = self.frame_counter;
        let vs = self.voxel_size_mm as f64;
        let inv_vs = 1.0 / vs;
        let trunc = self.trunc_dist_mm as f64;
        let inv_trunc = 1.0 / trunc;
        let r_tan2 = (vs * 1.25) * (vs * 1.25);
        let band_steps = (trunc * inv_vs).ceil() as i32;

        for (idx, (p_loc, n_loc)) in points_local.iter().zip(normals_local.iter()).enumerate() {
            if idx > 0 && idx % 4096 == 0 && !progress(idx) {
                return false;
            }
            let pw = pose.transform_point(*p_loc);
            let nw = pose.transform_normal(*n_loc);
            let col = colors.map(|c| c[idx]).unwrap_or([200, 210, 220]);

            let cx = (pw[0] * inv_vs).floor() as i32;
            let cy = (pw[1] * inv_vs).floor() as i32;
            let cz = (pw[2] * inv_vs).floor() as i32;

            for dz in -band_steps..=band_steps {
                let vz = ((cz + dz) as f64 + 0.5) * vs - pw[2];
                for dy in -band_steps..=band_steps {
                    let vy = ((cy + dy) as f64 + 0.5) * vs - pw[1];
                    let dyz2 = vy * vy + vz * vz;
                    for dx in -band_steps..=band_steps {
                        let vx = ((cx + dx) as f64 + 0.5) * vs - pw[0];
                        let signed_d = vx * nw[0] + vy * nw[1] + vz * nw[2];
                        if signed_d.abs() > trunc {
                            continue;
                        }
                        let d_perp2 = vx * vx + dyz2 - signed_d * signed_d;
                        if d_perp2 > r_tan2 && !covers_hit_cell(vs, vx, vy, vz) {
                            continue;
                        }
                        let key = [cx + dx, cy + dy, cz + dz];
                        let tsdf = (signed_d * inv_trunc).clamp(-1.0, 1.0) as f32;
                        let entry = self.voxel_mut(key);
                        if entry.synthetic {
                            entry.synthetic = false;
                            entry.weight = 0.0;
                            entry.residual_ema = 0.0;
                            entry.obs_frames = 0;
                        }
                        let w_old = entry.weight.min(127.0);
                        if w_old >= 1.0 {
                            let err = (tsdf - entry.sdf).abs();
                            entry.residual_ema = entry.residual_ema * 0.8 + err * 0.2;
                        }
                        let w_new = w_old + 1.0;
                        entry.sdf = (entry.sdf * w_old + tsdf) / w_new;
                        for k in 0..3 {
                            entry.rgb[k] = (entry.rgb[k] * w_old + col[k] as f32) / w_new;
                        }
                        entry.weight = w_new;
                        if entry.last_seen != frame_id {
                            entry.obs_frames = entry.obs_frames.saturating_add(1);
                            entry.last_seen = frame_id;
                        }
                        self.mark_voxel_dirty(key);
                    }
                }
            }
        }
        self.spill_idle();
        true
    }

    /// Directly integrate world-space oriented points without intermediate 125× sample buffers.
    ///
    /// `view_dirs` optionally supplies the unit viewing ray direction per point (from the
    /// sensor toward the surface) so voxels accumulate a 26-bucket view-direction mask
    /// (`Voxel::view_mask`) for multi-view coverage quality. Pass `None` when unknown.
    pub fn integrate_points_world(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        view_dirs: Option<&[[f64; 3]]>,
        truncation_voxels: f32,
    ) -> Result<(), TsdfIntegrationError> {
        self.integrate_points_world_weighted(
            points,
            normals,
            colors,
            view_dirs,
            None,
            truncation_voxels,
            &FusionWeighting::UNIFORM,
        )
    }

    /// Integrate world-space oriented points with per-point uncertainty and robust
    /// residual weighting (research branch `research/precision-adaptive-tsdf`).
    ///
    /// This is the uncertainty-aware counterpart of [`Self::integrate_points_world`]:
    /// every accepted voxel contribution is weighted by
    /// `w_i = robust(r_i) · σ_ref² / scale_i²` with
    /// `scale_i² = max(σ_i², (0.001 σ_ref)²) + sigma_floor_mm2` and residual
    /// `r_i = s_obs − s_current` in millimetres, matching the estimator proposed in
    /// `docs/architecture/precision-reconstruction-research.md` (Stage 1). The running
    /// mean is evaluated in metric units and converted back to the normalized
    /// representation with explicit `± trunc_dist_mm` conversion.
    ///
    /// Semantics of `Voxel::weight` change under non-uniform weighting: it becomes a
    /// bounded confidence sum, **not** a sample count (saturated at 128.0 exactly like
    /// the unit-weight path). Quality overlays derived from `weight` assume count
    /// semantics and must be re-versioned before non-uniform modes reach the live path.
    ///
    /// Supplied sigmas must be finite and positive; never feed a storage sentinel.
    /// With `weighting = FusionWeighting::UNIFORM` and `sigmas_mm = None` this method is
    /// numerically identical (within float rounding) to [`Self::integrate_points_world`]
    /// (parity-tested).
    pub fn integrate_points_world_weighted(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        view_dirs: Option<&[[f64; 3]]>,
        sigmas_mm: Option<&[f32]>,
        truncation_voxels: f32,
        weighting: &FusionWeighting,
    ) -> Result<(), TsdfIntegrationError> {
        self.integrate_frame_reported(
            points,
            normals,
            colors,
            view_dirs,
            sigmas_mm,
            truncation_voxels,
            weighting,
            None,
        )
    }

    /// With a report, select the closest hit per voxel per frame, ties in input
    /// order. Without a report retain the original all-splat reference path.
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_frame_reported(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        view_dirs: Option<&[[f64; 3]]>,
        sigmas_mm: Option<&[f32]>,
        truncation_voxels: f32,
        weighting: &FusionWeighting,
        report: Option<&mut SplatReport>,
    ) -> Result<(), TsdfIntegrationError> {
        self.integrate_frame_inner(points, normals, colors, view_dirs, sigmas_mm,
            truncation_voxels, weighting, report, false, None, None, None)
    }

    /// V2 offline replay: integrate oriented measurements with a metric lateral
    /// footprint, independently of voxel pitch, view ray and signed-distance band.
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_frame_v2(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        rays: &[[f64; 3]],
        band_voxels: f32,
        radius_mm: f32,
        weighting: &FusionWeighting,
        report: Option<&mut SplatReport>,
    ) -> Result<(), TsdfIntegrationError> {
        self.integrate_frame_inner(points, normals, colors, Some(rays), None,
            band_voxels, weighting, report, false, Some(radius_mm), None, None)
    }

    /// Smooth normal-distance weighting inside an unchanged metric band. Use a
    /// positive minimum weight below the smallest contribution during extraction.
    pub fn integrate_frame_soft(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        rays: &[[f64; 3]],
        band_voxels: f32,
        radius_mm: f32,
        half_voxels: f32,
    ) -> Result<(), TsdfIntegrationError> {
        if !(1.0..=8.0).contains(&band_voxels) || !(0.5..=band_voxels).contains(&half_voxels) {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid soft band"));
        }
        let inverse_half_mm = 1. / (f64::from(self.voxel_size_mm) * f64::from(half_voxels));
        self.integrate_frame_inner(points, normals, None, Some(rays), None,
            band_voxels, &FusionWeighting::UNIFORM, None, false, Some(radius_mm), None,
            Some(ReplayModifier::Soft { inverse_half_mm }))
    }

    /// Experimental distance to the sample, not just its tangent plane.
    /// Keep the V2 footprint, observation counts and signed metric unchanged.
    pub fn integrate_frame_radial(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        rays: &[[f64; 3]],
        band_voxels: f32,
        radius_mm: f32,
        half_voxels: f32,
    ) -> Result<(), TsdfIntegrationError> {
        self.radial_pass(points, normals, rays, band_voxels, radius_mm, half_voxels, None,
            None, &FusionWeighting::UNIFORM, None)
    }

    /// Blend from radial weighting at unsupported hits to uniform at full plane support.
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_frame_supported(
        &mut self, points: &[[f64; 3]], normals: &[[f64; 3]], rays: &[[f64; 3]],
        band_voxels: f32, radius_mm: f32, half_voxels: f32, support: &[f32],
    ) -> Result<(), TsdfIntegrationError> {
        self.radial_pass(points, normals, rays, band_voxels, radius_mm, half_voxels, Some(support),
            None, &FusionWeighting::UNIFORM, None)
    }

    /// Final replay: one-voxel radial half width, preserving RGB and user weighting.
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_frame_v2_supported(
        &mut self, points: &[[f64; 3]], normals: &[[f64; 3]], colors: Option<&[[u8; 3]]>,
        rays: &[[f64; 3]], band_voxels: f32, radius_mm: f32, weighting: &FusionWeighting,
        report: Option<&mut SplatReport>, support: &[f32],
    ) -> Result<(), TsdfIntegrationError> {
        self.radial_pass(points, normals, rays, band_voxels, radius_mm, 1., Some(support),
            colors, weighting, report)
    }

    #[allow(clippy::too_many_arguments)]
    fn radial_pass(
        &mut self, points: &[[f64; 3]], normals: &[[f64; 3]], rays: &[[f64; 3]],
        band_voxels: f32, radius_mm: f32, half_voxels: f32, support: Option<&[f32]>,
        colors: Option<&[[u8; 3]]>, weighting: &FusionWeighting, report: Option<&mut SplatReport>,
    ) -> Result<(), TsdfIntegrationError> {
        if support.is_some_and(|s| s.len() != points.len() || s.iter().any(|v| !(0.0..=1.0).contains(v))) {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid plane support"));
        }
        if !(0.5..=8.0).contains(&band_voxels) || !(0.5..=band_voxels.max(1.)).contains(&half_voxels) {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid radial band"));
        }
        let half_mm = f64::from(self.voxel_size_mm) * f64::from(half_voxels);
        let inverse_half_squared = 1. / half_mm.powi(2);
        self.integrate_frame_inner(points, normals, colors, Some(rays), None,
            band_voxels, weighting, report, false, Some(radius_mm), None,
            Some(ReplayModifier::Radial { inverse_half_squared, support }))
    }

    /// Experimental second pass over identical samples and footprints (three-cell band).
    /// The reference affects residuals only, never observation counts or voxel support.
    pub fn integrate_frame_frozen(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        rays: &[[f64; 3]],
        prior: &Self,
        radius_mm: f32,
        delta_mm: f32,
    ) -> Result<(), TsdfIntegrationError> {
        if prior.voxel_count == 0 || prior.voxel_size_mm != self.voxel_size_mm
            || prior.trunc_dist_mm != 3. * self.voxel_size_mm || delta_mm < 1e-6
        {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid frozen pass grid or delta"));
        }
        let weighting = FusionWeighting {
            mode: WeightingMode::Huber { delta_mm },
            ..FusionWeighting::UNIFORM
        };
        self.integrate_frame_inner(points, normals, None, Some(rays), None,
            3., &weighting, None, false, Some(radius_mm), None, Some(ReplayModifier::Frozen(prior)))
    }

    /// Experimental offline tangent footprints in mm. One frame, one contribution
    /// stream: no interpolation points are inserted or counted as observations.
    pub fn integrate_frame_local(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        rays: &[[f64; 3]],
        band_voxels: f32,
        radii_mm: &[f32],
        weighting: &FusionWeighting,
    ) -> Result<(), TsdfIntegrationError> {
        if radii_mm.len() != points.len() {
            return Err(TsdfIntegrationError::LengthMismatch {
                field: "radii_mm",
                expected: points.len(),
                actual: radii_mm.len(),
            });
        }
        self.integrate_frame_inner(points, normals, None, Some(rays), None,
            band_voxels, weighting, None, false, None, Some((radii_mm, None)), None)
    }

    /// Offline uniform replay. Major axis follows the view projected into the
    /// tangent plane. A frontal view has no such axis: use the smaller disc.
    pub fn integrate_frame_elliptic(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        rays: &[[f64; 3]],
        band_voxels: f32,
        major: &[f32],
        minor: &[f32],
    ) -> Result<(), TsdfIntegrationError> {
        for (field, axes) in [("major", major), ("minor", minor)] {
            if axes.len() != points.len() {
                return Err(TsdfIntegrationError::LengthMismatch {
                    field, expected: points.len(), actual: axes.len(),
                });
            }
        }
        if minor.iter().zip(major).any(|(&b, &a)| !(0.05..=a).contains(&b)) {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid minor radius"));
        }
        self.integrate_frame_inner(points, normals, None, Some(rays), None,
            band_voxels, &FusionWeighting::UNIFORM, None, false, None, Some((major, Some(minor))), None)
    }

    /// One offline surface, not a series of independent observations. Vary
    /// only the footprint in the tangent plane, never the metric SDF band.
    pub fn integrate_oriented_cloud(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        truncation_voxels: f32,
    ) -> Result<(), TsdfIntegrationError> {
        self.integrate_frame_inner(points, normals, colors, None, None,
            truncation_voxels, &FusionWeighting::UNIFORM, None, true, None, None, None)
    }

    #[allow(clippy::too_many_arguments)]
    fn integrate_frame_inner(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        view_dirs: Option<&[[f64; 3]]>,
        sigmas_mm: Option<&[f32]>,
        truncation_voxels: f32,
        weighting: &FusionWeighting,
        mut report: Option<&mut SplatReport>,
        oriented_cloud: bool,
        radius_mm: Option<f32>,
        axes: Option<(&[f32], Option<&[f32]>)>,
        modifier: Option<ReplayModifier<'_>>,
    ) -> Result<(), TsdfIntegrationError> {
        let frozen = match modifier {
            Some(ReplayModifier::Frozen(prior)) => Some(prior),
            _ => None,
        };
        let local_mm = axes.map(|(major, _)| major);
        let minor = axes.and_then(|(_, minor)| minor);
        if radius_mm.iter().chain(local_mm.unwrap_or_default()).any(|&r| {
            !(0.05..=1.).contains(&r) || r > self.voxel_size_mm * 8.
        }) {
            return Err(TsdfIntegrationError::InvalidWeighting("invalid V2 tangent radius"));
        }
        let trunc = self.validate_world_integration(
            points,
            normals,
            colors,
            view_dirs,
            sigmas_mm,
            truncation_voxels,
            weighting,
        )?;
        if !points.is_empty() && self.voxel_count == 0 {
            // The first actual world observation establishes the immutable metric
            // normalization for this volume. Local/sample/marker paths always use
            // this field, so no normalized voxel is ever decoded at another scale.
            self.trunc_dist_mm = trunc as f32;
        }
        self.frame_counter = self.frame_counter.wrapping_add(1);
        let frame_id = self.frame_counter;
        let vs = self.voxel_size_mm as f64;
        let inv_vs = 1.0 / vs;
        let trunc = f64::from(self.trunc_dist_mm);
        let inv_trunc = 1.0 / trunc;
        let footprints = oriented_cloud.then(|| cloud_support::footprints(points, normals, vs));
        let sigma_ref2 = f64::from(weighting.sigma_ref_mm) * f64::from(weighting.sigma_ref_mm);
        let sigma_min2 = (f64::from(weighting.sigma_ref_mm) * 1e-3).powi(2);
        let robust = weighting.mode;

        let mut nearest = HashMap::<[i32; 3], (f64, usize)>::default();
        let grouped = report.is_some();
        let hits = points.iter().zip(normals).enumerate();
        for (select, (idx, (pw, nw))) in (0..=usize::from(grouped))
            .flat_map(|pass| hits.clone().map(move |hit| (grouped && pass == 0, hit)))
        {
            if !pw[0].is_finite()
                || !pw[1].is_finite()
                || !pw[2].is_finite()
                || !nw[0].is_finite()
                || !nw[1].is_finite()
                || !nw[2].is_finite()
            {
                continue;
            }
            let mut footprint = footprints.as_ref().map_or_else(
                || cloud_support::Footprint::round(local_mm.map(|r| r[idx]).or(radius_mm).map_or(vs * 1.25, f64::from)),
                |r| r[idx],
            );
            if let (Some(short), Some(rays)) = (minor, view_dirs) {
                let b = f64::from(short[idx]);
                if b < footprint.radius {
                    let axis = cross(*nw, rays[idx]);
                    let len = norm(axis);
                    if len > 1e-10 {
                        let factor = ((footprint.radius / b).powi(2) - 1.).sqrt();
                        footprint.along = scale(axis, factor / len);
                    } else {
                        footprint.radius = b;
                    }
                }
            }
            let radius = footprint.radius;
            let r_tan2 = radius * radius;
            let reach = if radius > vs * 1.25 { trunc.hypot(radius) } else { trunc };
            let band_steps = (reach * inv_vs).ceil() as i32;
            let sigma_i = sigmas_mm
                .and_then(|s| s.get(idx))
                .copied()
                .unwrap_or(weighting.sigma_ref_mm);
            let scale2 = f64::from(sigma_i).powi(2).max(sigma_min2)
                + f64::from(weighting.sigma_floor_mm2).max(0.0);
            let col = colors
                .and_then(|c| c.get(idx))
                .copied()
                .unwrap_or([200, 210, 220]);
            let view_bit = view_dirs
                .and_then(|vd| vd.get(idx).copied())
                .and_then(view_bucket)
                .map(|b| 1u32 << b)
                .unwrap_or(0);

            let cx = (pw[0] * inv_vs).floor() as i32;
            let cy = (pw[1] * inv_vs).floor() as i32;
            let cz = (pw[2] * inv_vs).floor() as i32;

            for dz in -band_steps..=band_steps {
                let vz = ((cz + dz) as f64 + 0.5) * vs - pw[2];
                for dy in -band_steps..=band_steps {
                    let vy = ((cy + dy) as f64 + 0.5) * vs - pw[1];
                    let dyz2 = vy * vy + vz * vz;
                    for dx in -band_steps..=band_steps {
                        let vx = ((cx + dx) as f64 + 0.5) * vs - pw[0];
                        let signed_d = vx * nw[0] + vy * nw[1] + vz * nw[2];
                        if signed_d.abs() > trunc {
                            continue;
                        }
                        let mut d_perp2 = vx * vx + dyz2 - signed_d * signed_d;
                        if oriented_cloud || minor.is_some() {
                            d_perp2 += dot(footprint.along, [vx, vy, vz]).powi(2);
                        }
                        if d_perp2 > r_tan2 && !covers_hit_cell(vs, vx, vy, vz) {
                            continue;
                        }
                        let key = [cx + dx, cy + dy, cz + dz];
                        if let Some(stats) = report.as_deref_mut() {
                            if select {
                                let candidate = (vx * vx + dyz2, idx);
                                let best = nearest.entry(key).or_insert(candidate);
                                if candidate < *best {
                                    *best = candidate;
                                }
                                continue;
                            }
                            if nearest[&key].1 != idx {
                                stats.correlated += 1;
                                continue;
                            }
                        }
                        let tsdf = (signed_d * inv_trunc).clamp(-1.0, 1.0);
                        // A robust residual is meaningful only relative to an existing
                        // estimate.  Treating an unallocated voxel as an observed SDF=0
                        // rejects the first valid observation of a precise surface (small
                        // σ → small Huber/Tukey scale) and can leave no extractable
                        // surface at all. Bootstrap with full weight; subsequent samples
                        // are compared to the persisted local estimate in metric units.
                        // Synthetic marker-hole fills never count as a prior
                        // measurement and must not veto an actual observation.
                        let previous = frozen.unwrap_or(self).get_voxel(key).filter(|v| !v.synthetic);
                        let w_robust = match (robust, previous) {
                            (_, None) | (WeightingMode::Uniform, _) => 1.0,
                            (WeightingMode::Huber { delta_mm }, Some(previous)) => {
                                let residual = tsdf * trunc - f64::from(previous.sdf) * trunc;
                                let u = residual.abs() / f64::from(delta_mm.max(1e-6));
                                if u <= 1.0 { 1.0 } else { 1.0 / u }
                            }
                            (WeightingMode::Tukey { c_mm }, Some(previous)) => {
                                let residual = tsdf * trunc - f64::from(previous.sdf) * trunc;
                                let u = residual.abs() / f64::from(c_mm.max(1e-6));
                                if u <= 1.0 {
                                    let t = 1.0 - u * u;
                                    t * t
                                } else {
                                    0.0
                                }
                            }
                        };
                        let w_i = if grouped {
                            weighting.bounded_weight(
                                sigma_i.into(),
                                previous.map(|v| (tsdf - f64::from(v.sdf)) * trunc),
                            )
                        } else {
                            w_robust * sigma_ref2 / scale2
                        };
                        let w_i = match modifier {
                            Some(ReplayModifier::Radial { inverse_half_squared, support }) => {
                                let s = support.map_or(0., |values| f64::from(values[idx]));
                                let divisor = 1. + ((vx * vx + dyz2) * inverse_half_squared).powi(2);
                                w_i * s + w_i * (1. - s) / divisor
                            }
                            Some(ReplayModifier::Soft { inverse_half_mm }) => {
                                w_i / (1. + (signed_d * inverse_half_mm).powi(4))
                            }
                            _ => w_i,
                        };
                        if w_i <= f64::EPSILON {
                            if let Some(stats) = report.as_deref_mut() {
                                stats.rejected += 1;
                                *stats.rejected_by_voxel.entry(key).or_default() += 1;
                            }
                            // Fully rejected by the robust factor (e.g. Tukey beyond c):
                            // an explicit zero-weight observation must not touch the estimate.
                            continue;
                        }
                        if let Some(stats) = report.as_deref_mut() {
                            stats.accepted += 1;
                        }
                        let entry = self.voxel_mut(key);
                        if entry.synthetic {
                            entry.synthetic = false;
                            entry.weight = 0.0;
                            entry.residual_ema = 0.0;
                            entry.obs_frames = 0;
                        }
                        let w_old = entry.weight.min(127.0);
                        if w_old >= 1.0 {
                            // Residual EMA is a *magnitude* measure (surface consistency);
                            // the persistence reader and quality formulas require ≥ 0.
                            let err = (tsdf - f64::from(entry.sdf)).abs() as f32;
                            entry.residual_ema = entry.residual_ema * 0.8 + err * 0.2;
                        }
                        // Cap stored confidence, not the averaging denominator.
                        // A high-confidence observation can alone exceed the cap;
                        // dividing by that cap would move even an exact first sample.
                        let w_sum = f64::from(w_old) + w_i;
                        let w_new = w_sum.min(128.0) as f32;
                        let sdf_mm_new =
                            (entry.sdf as f64 * trunc * w_old as f64 + tsdf * trunc * w_i) / w_sum;
                        // Clamp to the normalized ±1 band: the metric-space mean of
                        // band-clamped observations is mathematically within range, but
                        // float rounding can exceed it by epsilon — the persistence
                        // reader (and downstream consumers) reject |sdf| > 1.
                        entry.sdf = (sdf_mm_new * inv_trunc).clamp(-1.0, 1.0) as f32;
                        let blend_old = (f64::from(w_old) / w_sum) as f32;
                        let blend_new = (w_i / w_sum) as f32;
                        for k in 0..3 {
                            entry.rgb[k] = entry.rgb[k] * blend_old + col[k] as f32 * blend_new;
                        }
                        entry.weight = w_new;
                        if view_bit != 0 {
                            entry.view_mask |= view_bit;
                        }
                        if entry.last_seen != frame_id {
                            entry.obs_frames = entry.obs_frames.saturating_add(1);
                            entry.last_seen = frame_id;
                        }
                        self.mark_voxel_dirty(key);
                    }
                }
            }
        }
        self.spill_idle();
        Ok(())
    }

    fn validate_world_integration(
        &self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        view_dirs: Option<&[[f64; 3]]>,
        sigmas_mm: Option<&[f32]>,
        truncation_voxels: f32,
        weighting: &FusionWeighting,
    ) -> Result<f64, TsdfIntegrationError> {
        if !truncation_voxels.is_finite() || truncation_voxels < 0.5 {
            return Err(TsdfIntegrationError::InvalidTruncationVoxels(
                truncation_voxels,
            ));
        }
        let expected = points.len();
        for (field, actual) in [
            ("normals", normals.len()),
            ("colors", colors.map_or(expected, <[[u8; 3]]>::len)),
            (
                "view directions",
                view_dirs.map_or(expected, <[[f64; 3]]>::len),
            ),
            ("uncertainties", sigmas_mm.map_or(expected, <[f32]>::len)),
        ] {
            if actual != expected {
                return Err(TsdfIntegrationError::LengthMismatch {
                    field,
                    expected,
                    actual,
                });
            }
        }
        if !weighting.sigma_ref_mm.is_finite() || weighting.sigma_ref_mm <= 0.0 {
            return Err(TsdfIntegrationError::InvalidWeighting(
                "sigma_ref_mm must be finite and positive",
            ));
        }
        if !weighting.sigma_floor_mm2.is_finite() || weighting.sigma_floor_mm2 < 0.0 {
            return Err(TsdfIntegrationError::InvalidWeighting(
                "sigma_floor_mm2 must be finite and non-negative",
            ));
        }
        match weighting.mode {
            WeightingMode::Uniform => {}
            WeightingMode::Huber { delta_mm } if delta_mm.is_finite() && delta_mm > 0.0 => {}
            WeightingMode::Tukey { c_mm } if c_mm.is_finite() && c_mm > 0.0 => {}
            WeightingMode::Huber { .. } => {
                return Err(TsdfIntegrationError::InvalidWeighting(
                    "Huber delta_mm must be finite and positive",
                ));
            }
            WeightingMode::Tukey { .. } => {
                return Err(TsdfIntegrationError::InvalidWeighting(
                    "Tukey c_mm must be finite and positive",
                ));
            }
        }
        for (index, (point, normal)) in points.iter().zip(normals).enumerate() {
            if !point.iter().all(|v| v.is_finite()) {
                return Err(TsdfIntegrationError::InvalidPoint { index });
            }
            let normal_sq = normal.iter().map(|v| v * v).sum::<f64>();
            if !normal.iter().all(|v| v.is_finite()) || normal_sq <= 1e-12 {
                return Err(TsdfIntegrationError::InvalidNormal { index });
            }
        }
        if let Some(sigmas) = sigmas_mm {
            for (index, sigma) in sigmas.iter().enumerate() {
                if !sigma.is_finite() || *sigma <= 0.0 {
                    return Err(TsdfIntegrationError::InvalidSigma { index });
                }
            }
        }
        let requested_mm = f64::from(self.voxel_size_mm) * f64::from(truncation_voxels);
        if self.voxel_count > 0 && (f64::from(self.trunc_dist_mm) - requested_mm).abs() > 1e-6 {
            return Err(TsdfIntegrationError::TruncationPolicyMismatch {
                configured_mm: self.trunc_dist_mm,
                requested_mm: requested_mm as f32,
            });
        }
        Ok(requested_mm)
    }

    /// Merge Vulkan-computed signed-distance samples into sparse voxel ownership.
    pub fn integrate_samples(&mut self, samples: &[[f32; 4]]) {
        self.integrate_colored_samples(samples, None);
    }

    /// Each point owns 125 (`5×5×5`) consecutive Vulkan samples, including invalid sentinel samples.
    pub fn integrate_colored_samples(&mut self, samples: &[[f32; 4]], colors: Option<&[[u8; 3]]>) {
        self.frame_counter = self.frame_counter.wrapping_add(1);
        let frame_id = self.frame_counter;
        for (i, &[x, y, z, sdf]) in samples.iter().enumerate() {
            if !(-1.0..=1.0).contains(&sdf) {
                continue;
            }
            let key = [x as i32, y as i32, z as i32];
            let entry = self.voxel_mut(key);
            if entry.synthetic {
                entry.synthetic = false;
                entry.weight = 0.0;
                entry.residual_ema = 0.0;
                entry.obs_frames = 0;
            }
            let old = entry.weight.min(127.0);
            if old >= 1.0 {
                let err = (sdf - entry.sdf).abs();
                entry.residual_ema = entry.residual_ema * 0.8 + err * 0.2;
            }
            let weight = old + 1.0;
            entry.sdf = (entry.sdf * old + sdf) / weight;
            let color = colors
                .and_then(|c| c.get(i / 125))
                .copied()
                .unwrap_or([200, 210, 220]);
            for (c, v) in entry.rgb.iter_mut().zip(color) {
                *c = (*c * old + v as f32) / weight;
            }
            entry.weight = weight;
            if entry.last_seen != frame_id {
                entry.obs_frames = entry.obs_frames.saturating_add(1);
                entry.last_seen = frame_id;
            }
            self.mark_voxel_dirty(key);
        }
        self.spill_idle();
    }

    /// Extract a clean triangle mesh from the zero-crossing iso-surface using Surface Nets.
    pub fn extract_mesh(&self, min_weight: f32) -> TsdfMesh {
        self.extract_mesh_filtered(min_weight, 1, 0)
    }

    /// Extract a Surface Nets triangle mesh requiring both minimum accumulated weight and
    /// minimum distinct observation frames per voxel, then removing small disconnected
    /// floating islands (`< min_component_tris` triangles) when a larger surface exists.
    pub fn extract_mesh_filtered(
        &self,
        min_weight: f32,
        min_obs_frames: u16,
        min_component_tris: usize,
    ) -> TsdfMesh {
        self.extract_mesh_opts(&ExtractOptions {
            min_weight,
            min_obs_frames,
            min_component_faces: min_component_tris,
            topology: MeshTopology::Triangles,
            method: SurfaceMethod::SurfaceNets,
            edit_mask: None,
        })
    }

    /// Count default Surface Nets vertices before allocating the global mesh.
    /// Reuse a single chunk buffer; includes sign changes across chunk boundaries.
    pub fn surface_net_cell_count(&self) -> usize {
        self.mesh_cell_count(&ExtractOptions::default(), || false)
            .expect("non-cancellable count")
    }

    /// Count before extraction with identical support and edit settings.
    pub fn mesh_cell_count(
        &self,
        opts: &ExtractOptions<'_>,
        mut cancelled: impl FnMut() -> bool,
    ) -> Option<usize> {
        let mut scratch = Vec::new();
        let mut count = 0usize;
        for &key in self.chunks.keys() {
            scratch.clear();
            if cancelled() {
                return None;
            }
            self.extract_chunk_dual_cells(key, opts, &mut scratch);
            count = count.saturating_add(scratch.len());
        }
        Some(count)
    }

    /// Full offline extraction: Surface Nets or Dual Contouring (QEF) vertex placement,
    /// triangle or direct quad faces, edit masking, and per-vertex quality stats.
    ///
    /// Both methods share the dual-cell topology (one vertex per sign-changing 2x2x2 cell,
    /// one face per sign-changing grid edge); only the vertex placement differs:
    /// - Surface Nets places each vertex at the centroid of the edge crossings.
    /// - Dual Contouring solves a per-cell QEF over the Hermite edge data (intersection
    ///   point + gradient normal per crossing) with Tikhonov regularization toward the
    ///   mass point and a strict in-cell clamp, so sharp edges/corners form where the
    ///   implied planes intersect while degenerate cells stay inside the cell (no burrs).
    pub fn extract_mesh_opts(&self, opts: &ExtractOptions<'_>) -> TsdfMesh {
        let chunk_keys: Vec<[i32; 3]> = self.chunks.keys().copied().collect();
        let workers = parallel_worker_count();

        // 1. Place one dual vertex per sign-changing 2x2x2 voxel cell (parallel across chunks).
        let mut dual_cells: Vec<DualCell> = if chunk_keys.len() >= 8 && workers > 1 {
            let num_threads = workers.min(chunk_keys.len());
            let cursor = AtomicUsize::new(0);
            let buckets: Vec<Vec<DualCell>> = std::thread::scope(|s| {
                let handles: Vec<_> = (0..num_threads)
                    .map(|_| {
                        let cursor = &cursor;
                        let chunk_keys = &chunk_keys;
                        s.spawn(move || {
                            let mut local = Vec::new();
                            loop {
                                let idx = cursor.fetch_add(1, Ordering::Relaxed);
                                let Some(&ck) = chunk_keys.get(idx) else {
                                    break;
                                };
                                self.extract_chunk_dual_cells(ck, opts, &mut local);
                            }
                            local
                        })
                    })
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().unwrap_or_default())
                    .collect()
            });
            let total: usize = buckets.iter().map(Vec::len).sum();
            let mut merged = Vec::with_capacity(total);
            for b in buckets {
                merged.extend(b);
            }
            merged
        } else {
            let mut local = Vec::new();
            for &ck in &chunk_keys {
                self.extract_chunk_dual_cells(ck, opts, &mut local);
            }
            local
        };

        dual_cells.sort_unstable_by_key(|(key, ..)| *key);

        let mut cell_vertex: HashMap<[i32; 3], u32> =
            HashMap::with_capacity_and_hasher(dual_cells.len(), Default::default());
        let mut mesh = TsdfMesh {
            vertices: Vec::with_capacity(dual_cells.len()),
            normals: Vec::with_capacity(dual_cells.len()),
            colors: Vec::with_capacity(dual_cells.len()),
            quality: Vec::with_capacity(dual_cells.len()),
            stats: Vec::with_capacity(dual_cells.len()),
            indices: Vec::new(),
            quads: Vec::new(),
        };
        let mut cells: Vec<([i32; 3], u32)> = Vec::with_capacity(dual_cells.len());
        for (key, pos, nrm, col, quality, stats) in dual_cells {
            let vid = mesh.vertices.len() as u32;
            cell_vertex.insert(key, vid);
            cells.push((key, vid));
            mesh.vertices.push(pos);
            mesh.normals.push(nrm);
            mesh.colors.push(col);
            mesh.quality.push(quality);
            mesh.stats.push(stats);
        }

        // 2. Emit faces for every sign-changing interior grid edge shared by 4 dual cells:
        //    one quad (direct quad output) or two triangles per edge.
        let emit_slice = |slice: &[([i32; 3], u32)]| -> (Vec<[u32; 3]>, Vec<[u32; 4]>) {
            let sample = |k: [i32; 3]| -> Option<Voxel> {
                if opts.edit_mask.is_some_and(|m| m.is_removed(k)) {
                    return None;
                }
                self.get_voxel(k)
                    .filter(|&v| self.supported(k, v, opts.min_weight, opts.min_obs_frames))
            };
            let mut tris: Vec<[u32; 3]> = Vec::with_capacity(
                slice.len()
                    * if opts.topology == MeshTopology::Quads {
                        0
                    } else {
                        2
                    },
            );
            let mut quads: Vec<[u32; 4]> = Vec::with_capacity(
                slice.len()
                    * if opts.topology == MeshTopology::Quads {
                        3
                    } else {
                        0
                    },
            );
            let mut emit = |s0_neg: bool, v0: u32, v1: u32, v2: u32, v3: u32| {
                if opts.topology == MeshTopology::Quads {
                    // Cyclic ring (v0, v1, v2, v3) around the edge; flip for winding.
                    if s0_neg {
                        quads.push([v0, v1, v2, v3]);
                    } else {
                        quads.push([v0, v3, v2, v1]);
                    }
                } else if s0_neg {
                    tris.push([v0, v1, v2]);
                    tris.push([v0, v2, v3]);
                } else {
                    tris.push([v0, v2, v1]);
                    tris.push([v0, v3, v2]);
                }
            };
            for &([x, y, z], v0) in slice {
                let Some(s0) = sample([x, y, z]).map(|v| v.sdf) else {
                    continue;
                };
                // X-edge: (x,y,z) -> (x+1,y,z) surrounded by cells (x, y-1..y, z-1..z)
                if let Some(sx) = sample([x + 1, y, z]).map(|v| v.sdf)
                    && (s0 < 0.0) != (sx < 0.0)
                    && let (Some(&v1), Some(&v2), Some(&v3)) = (
                        cell_vertex.get(&[x, y - 1, z]),
                        cell_vertex.get(&[x, y - 1, z - 1]),
                        cell_vertex.get(&[x, y, z - 1]),
                    )
                {
                    emit(s0 < 0.0, v0, v1, v2, v3);
                }
                // Y-edge
                if let Some(sy) = sample([x, y + 1, z]).map(|v| v.sdf)
                    && (s0 < 0.0) != (sy < 0.0)
                    && let (Some(&v1), Some(&v2), Some(&v3)) = (
                        cell_vertex.get(&[x, y, z - 1]),
                        cell_vertex.get(&[x - 1, y, z - 1]),
                        cell_vertex.get(&[x - 1, y, z]),
                    )
                {
                    emit(s0 < 0.0, v0, v1, v2, v3);
                }
                // Z-edge
                if let Some(sz) = sample([x, y, z + 1]).map(|v| v.sdf)
                    && (s0 < 0.0) != (sz < 0.0)
                    && let (Some(&v1), Some(&v2), Some(&v3)) = (
                        cell_vertex.get(&[x - 1, y, z]),
                        cell_vertex.get(&[x - 1, y - 1, z]),
                        cell_vertex.get(&[x, y - 1, z]),
                    )
                {
                    emit(s0 < 0.0, v0, v1, v2, v3);
                }
            }
            (tris, quads)
        };

        if cells.len() >= 1024 && workers > 1 {
            let chunk_len = cells.len().div_ceil(workers);
            let parts: Vec<(Vec<[u32; 3]>, Vec<[u32; 4]>)> = std::thread::scope(|s| {
                let handles: Vec<_> = cells
                    .chunks(chunk_len)
                    .map(|slice| s.spawn(|| emit_slice(slice)))
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().unwrap_or_default())
                    .collect()
            });
            let total_tris: usize = parts.iter().map(|p| p.0.len()).sum();
            let total_quads: usize = parts.iter().map(|p| p.1.len()).sum();
            mesh.indices.reserve(total_tris);
            mesh.quads.reserve(total_quads);
            for part in parts {
                mesh.indices.extend(part.0);
                mesh.quads.extend(part.1);
            }
        } else {
            (mesh.indices, mesh.quads) = emit_slice(&cells);
        }

        if opts.min_component_faces > 0 {
            mesh.remove_small_components(opts.min_component_faces);
        }
        mesh
    }

    fn extract_chunk_dual_cells(
        &self,
        chunk: [i32; 3],
        opts: &ExtractOptions<'_>,
        out: &mut Vec<DualCell>,
    ) {
        let Some(c0) = self.chunks.get(&chunk) else {
            return;
        };
        let nbrs: [Option<&[Voxel; CHUNK_VOXELS]>; 8] = [
            Some(c0.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1], chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1] + 1, chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1] + 1, chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1], chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1], chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1] + 1, chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1] + 1, chunk[2] + 1])
                .map(|c| c.as_ref()),
        ];

        let bx = chunk[0] << CHUNK_SHIFT;
        let by = chunk[1] << CHUNK_SHIFT;
        let bz = chunk[2] << CHUNK_SHIFT;
        let vs = self.voxel_size_mm;
        let side = CHUNK_SIZE as usize;
        let mask = CHUNK_MASK as usize;
        let shift = CHUNK_SHIFT as usize;

        for lz in 0..side {
            for ly in 0..side {
                for lx in 0..side {
                    let mut corners = [Voxel::default(); 8];
                    let mut all_present = true;
                    let mut pos_count = 0usize;
                    for (ci, slot) in corners.iter_mut().enumerate() {
                        let gx = lx + (ci & 1);
                        let gy = ly + ((ci >> 1) & 1);
                        let gz = lz + ((ci >> 2) & 1);
                        let nc = ((gz >> shift) << 2) | ((gy >> shift) << 1) | (gx >> shift);
                        let Some(ch) = nbrs[nc] else {
                            all_present = false;
                            break;
                        };
                        let ni =
                            ((gz & mask) << (2 * shift)) | ((gy & mask) << shift) | (gx & mask);
                        let v = ch[ni];
                        if !self.supported(
                            [bx + gx as i32, by + gy as i32, bz + gz as i32],
                            v,
                            opts.min_weight,
                            opts.min_obs_frames,
                        ) {
                            all_present = false;
                            break;
                        }
                        if opts.edit_mask.is_some_and(|m| {
                            m.is_removed([bx + gx as i32, by + gy as i32, bz + gz as i32])
                        }) {
                            all_present = false;
                            break;
                        }
                        *slot = v;
                        if v.sdf >= 0.0 {
                            pos_count += 1;
                        }
                    }
                    if !all_present || pos_count == 0 || pos_count == 8 {
                        continue;
                    }
                    let cell_key = [bx + lx as i32, by + ly as i32, bz + lz as i32];
                    let placement = match opts.method {
                        SurfaceMethod::SurfaceNets => extract_cell_vertex(
                            cell_key[0],
                            cell_key[1],
                            cell_key[2],
                            &corners,
                            vs,
                            self.trunc_dist_mm,
                        ),
                        SurfaceMethod::DualContouring => self.extract_cell_vertex_dc(
                            cell_key[0],
                            cell_key[1],
                            cell_key[2],
                            &corners,
                            vs,
                        ),
                    };
                    if let Some((pos, nrm, col, quality)) = placement {
                        let stats = VertexStats::from_corners(&corners);
                        out.push((cell_key, pos, nrm, col, quality, stats));
                    }
                }
            }
        }
    }

    /// Extract Surface Nets dual vertices for a batch of chunks, fanning out across a capped
    /// CPU worker pool when the batch is large enough to amortize threading overhead.
    pub fn extract_chunks_surface(
        &self,
        chunks: &[[i32; 3]],
        min_weight: f32,
        min_obs_frames: u16,
    ) -> Vec<([i32; 3], TsdfChunkSurface)> {
        let workers = parallel_worker_count();
        if chunks.len() < 8 || workers <= 1 {
            return chunks
                .iter()
                .map(|&ck| {
                    (
                        ck,
                        self.extract_chunk_surface(ck, min_weight, min_obs_frames),
                    )
                })
                .collect();
        }
        let num_threads = workers.min(chunks.len());
        let cursor = AtomicUsize::new(0);
        let buckets: Vec<Vec<([i32; 3], TsdfChunkSurface)>> = std::thread::scope(|s| {
            let handles: Vec<_> = (0..num_threads)
                .map(|_| {
                    let cursor = &cursor;
                    s.spawn(move || {
                        let mut local = Vec::new();
                        loop {
                            let idx = cursor.fetch_add(1, Ordering::Relaxed);
                            let Some(&ck) = chunks.get(idx) else {
                                break;
                            };
                            local.push((
                                ck,
                                self.extract_chunk_surface(ck, min_weight, min_obs_frames),
                            ));
                        }
                        local
                    })
                })
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().unwrap_or_default())
                .collect()
        });
        let total: usize = buckets.iter().map(Vec::len).sum();
        let mut out = Vec::with_capacity(total);
        for b in buckets {
            out.extend(b);
        }
        out
    }

    /// Extract Surface Nets dual vertices for a single `CHUNK_SIZE^3` chunk using at most
    /// 8 chunk HashMap lookups (zero volume clone, key sort, or triangle index build).
    pub fn extract_chunk_surface(
        &self,
        chunk: [i32; 3],
        min_weight: f32,
        min_obs_frames: u16,
    ) -> TsdfChunkSurface {
        let mut out = TsdfChunkSurface::default();
        let Some(c0) = self.chunks.get(&chunk) else {
            return out;
        };
        let nbrs: [Option<&[Voxel; CHUNK_VOXELS]>; 8] = [
            Some(c0.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1], chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1] + 1, chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1] + 1, chunk[2]])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1], chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1], chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0], chunk[1] + 1, chunk[2] + 1])
                .map(|c| c.as_ref()),
            self.chunks
                .get(&[chunk[0] + 1, chunk[1] + 1, chunk[2] + 1])
                .map(|c| c.as_ref()),
        ];

        let bx = chunk[0] << CHUNK_SHIFT;
        let by = chunk[1] << CHUNK_SHIFT;
        let bz = chunk[2] << CHUNK_SHIFT;
        let vs = self.voxel_size_mm;
        let side = CHUNK_SIZE as usize;
        let mask = CHUNK_MASK as usize;
        let shift = CHUNK_SHIFT as usize;

        for lz in 0..side {
            for ly in 0..side {
                for lx in 0..side {
                    let mut corners = [Voxel::default(); 8];
                    let mut all_present = true;
                    let mut pos_count = 0usize;
                    for (ci, slot) in corners.iter_mut().enumerate() {
                        let gx = lx + (ci & 1);
                        let gy = ly + ((ci >> 1) & 1);
                        let gz = lz + ((ci >> 2) & 1);
                        let nc = ((gz >> shift) << 2) | ((gy >> shift) << 1) | (gx >> shift);
                        let Some(ch) = nbrs[nc] else {
                            all_present = false;
                            break;
                        };
                        let ni =
                            ((gz & mask) << (2 * shift)) | ((gy & mask) << shift) | (gx & mask);
                        let v = ch[ni];
                        if !self.supported(
                            [bx + gx as i32, by + gy as i32, bz + gz as i32],
                            v,
                            min_weight,
                            min_obs_frames,
                        ) {
                            all_present = false;
                            break;
                        }
                        *slot = v;
                        if v.sdf >= 0.0 {
                            pos_count += 1;
                        }
                    }
                    if !all_present || pos_count == 0 || pos_count == 8 {
                        continue;
                    }
                    if let Some((pos, nrm, col, quality)) = extract_cell_vertex(
                        bx + lx as i32,
                        by + ly as i32,
                        bz + lz as i32,
                        &corners,
                        vs,
                        self.trunc_dist_mm,
                    ) {
                        const { assert!(CHUNK_SIZE == 8) };
                        let mut cell = lx | (ly << 3) | (lz << 6);
                        for axis in 0..3 {
                            if (corners[0].sdf < 0.) != (corners[1 << axis].sdf < 0.) {
                                cell |= 1 << (9 + axis);
                            }
                        }
                        out.preview_cells.push(cell as u16);
                        out.vertices.push(pos);
                        out.normals.push(nrm);
                        out.colors.push(col);
                        out.quality.push(quality);
                    }
                }
            }
        }
        out
    }

    /// Bridge circular holes left by masked retro-reflective markers by fitting a local
    /// signed-distance plane to the surrounding scanned surface ring and filling only
    /// empty or previously synthetic voxels. `min_weight` selects ring support, not
    /// permission to overwrite weaker measurements inside the marker footprint.
    ///
    /// Returns the number of voxels filled across all markers. Floating markers without
    /// sufficient surrounding surface coverage are left untouched.
    pub fn fill_marker_holes(&mut self, markers: &[MarkerHole], min_weight: f32) -> usize {
        self.fill_marker_holes_inner(markers, min_weight, false)
    }

    /// Incremental variant of [`Self::fill_marker_holes`] for live scanning: only evaluates
    /// markers whose surrounding sampling ring overlaps at least one currently dirty chunk.
    pub fn fill_marker_holes_dirty(&mut self, markers: &[MarkerHole], min_weight: f32) -> usize {
        if self.dirty_chunks.is_empty() {
            return 0;
        }
        self.fill_marker_holes_inner(markers, min_weight, true)
    }

    /// Clear synthetic voxels inside a sphere around `center` that do not belong to `keep_disc`
    /// `(p0, normal, hole_r, trunc)`. Real scanned voxels (`!synthetic`) are never modified.
    fn clear_stale_synthetic_voxels(
        &mut self,
        center: [f64; 3],
        radius: f64,
        keep_disc: Option<([f64; 3], [f64; 3], f64, f64)>,
    ) {
        let vs = f64::from(self.voxel_size_mm);
        let r2 = radius * radius;
        let smin = [
            ((center[0] - radius) / vs).floor() as i32,
            ((center[1] - radius) / vs).floor() as i32,
            ((center[2] - radius) / vs).floor() as i32,
        ];
        let smax = [
            ((center[0] + radius) / vs).ceil() as i32,
            ((center[1] + radius) / vs).ceil() as i32,
            ((center[2] + radius) / vs).ceil() as i32,
        ];
        let cmin = [
            smin[0] >> CHUNK_SHIFT,
            smin[1] >> CHUNK_SHIFT,
            smin[2] >> CHUNK_SHIFT,
        ];
        let cmax = [
            smax[0] >> CHUNK_SHIFT,
            smax[1] >> CHUNK_SHIFT,
            smax[2] >> CHUNK_SHIFT,
        ];
        let mut cleared_keys: Vec<[i32; 3]> = Vec::new();
        let mut cleared_positive = 0usize;
        for cz in cmin[2]..=cmax[2] {
            let bz = cz << CHUNK_SHIFT;
            for cy in cmin[1]..=cmax[1] {
                let by = cy << CHUNK_SHIFT;
                for cx in cmin[0]..=cmax[0] {
                    let Some(chunk) = self.chunks.get_mut(&[cx, cy, cz]) else {
                        continue;
                    };
                    let bx = cx << CHUNK_SHIFT;
                    let lz0 = (smin[2] - bz).clamp(0, CHUNK_SIZE - 1) as usize;
                    let lz1 = (smax[2] - bz).clamp(0, CHUNK_SIZE - 1) as usize;
                    let ly0 = (smin[1] - by).clamp(0, CHUNK_SIZE - 1) as usize;
                    let ly1 = (smax[1] - by).clamp(0, CHUNK_SIZE - 1) as usize;
                    let lx0 = (smin[0] - bx).clamp(0, CHUNK_SIZE - 1) as usize;
                    let lx1 = (smax[0] - bx).clamp(0, CHUNK_SIZE - 1) as usize;
                    for lz in lz0..=lz1 {
                        let iz = bz + lz as i32;
                        let z_off = lz << (2 * CHUNK_SHIFT);
                        for ly in ly0..=ly1 {
                            let iy = by + ly as i32;
                            let yz_off = z_off | (ly << CHUNK_SHIFT);
                            for lx in lx0..=lx1 {
                                let vox = &chunk[yz_off | lx];
                                if !vox.synthetic {
                                    continue;
                                }
                                let ix = bx + lx as i32;
                                let vc = [
                                    (ix as f64 + 0.5) * vs,
                                    (iy as f64 + 0.5) * vs,
                                    (iz as f64 + 0.5) * vs,
                                ];
                                let dc = sub(vc, center);
                                if dot(dc, dc) > r2 {
                                    continue;
                                }
                                if let Some((p0, n_fit, hole_r, trunc)) = keep_disc {
                                    let rel = sub(vc, p0);
                                    let signed_d = dot(rel, n_fit);
                                    let d_tan2 = dot(rel, rel) - signed_d * signed_d;
                                    if signed_d.abs() <= trunc && d_tan2 <= hole_r * hole_r {
                                        continue;
                                    }
                                }
                                if vox.weight > 0.0 {
                                    cleared_positive += 1;
                                }
                                chunk.write(self.frame_counter)[yz_off | lx] = Voxel::default();
                                cleared_keys.push([ix, iy, iz]);
                            }
                        }
                    }
                }
            }
        }
        self.voxel_count -= cleared_positive;
        for key in cleared_keys {
            self.mark_voxel_dirty(key);
        }
    }

    fn fill_marker_holes_inner(
        &mut self,
        markers: &[MarkerHole],
        min_weight: f32,
        only_dirty: bool,
    ) -> usize {
        let vs = f64::from(self.voxel_size_mm);
        let trunc = f64::from(self.trunc_dist_mm);
        let mut total_filled = 0usize;

        for marker in markers {
            if !marker.center_mm.iter().all(|v| v.is_finite()) {
                continue;
            }
            let inner_r = (marker.inner_diameter_mm * 0.5).clamp(1.0, 6.0);
            let outer_r = inner_r * (5.0 / 3.0);
            let hole_r = (outer_r + 1.5 * vs).max(inner_r + 2.0 * vs);
            // The reflective dot and its printed border can both have real returns.
            // Never use the sticker itself as evidence for the surface beneath it.
            let sample_r_min = outer_r;
            let sample_r_max = hole_r + (3.0 * vs).max(2.5);
            let search_h = (trunc * 1.5 + 1.5).max(3.5);
            let clear_r = hole_r + trunc + vs;

            let has_hint = norm(marker.normal) > 1e-6;
            let n_hint = if has_hint {
                normalize(marker.normal)
            } else {
                [0.0, 0.0, 1.0]
            };
            let (t1, t2) = tangent_basis(n_hint);
            let (smin, smax) =
                disc_voxel_bounds(marker.center_mm, n_hint, sample_r_max, search_h, vs);
            let cmin = [
                smin[0] >> CHUNK_SHIFT,
                smin[1] >> CHUNK_SHIFT,
                smin[2] >> CHUNK_SHIFT,
            ];
            let cmax = [
                smax[0] >> CHUNK_SHIFT,
                smax[1] >> CHUNK_SHIFT,
                smax[2] >> CHUNK_SHIFT,
            ];

            if only_dirty {
                let mut any_dirty = false;
                'dirty_check: for cz in cmin[2]..=cmax[2] {
                    for cy in cmin[1]..=cmax[1] {
                        for cx in cmin[0]..=cmax[0] {
                            if self.dirty_chunks.contains(&[cx, cy, cz]) {
                                any_dirty = true;
                                break 'dirty_check;
                            }
                        }
                    }
                }
                if !any_dirty {
                    continue;
                }
            }

            struct RingSample {
                d: [f64; 3],
                sdf_mm: f64,
                base_w: f64,
                rgb: [f32; 3],
                res: f32,
                bit: u8,
            }
            let mut ring_pts: Vec<RingSample> = Vec::new();
            let mut sector_mask: u8 = 0;

            for cz in cmin[2]..=cmax[2] {
                let bz = cz << CHUNK_SHIFT;
                for cy in cmin[1]..=cmax[1] {
                    let by = cy << CHUNK_SHIFT;
                    for cx in cmin[0]..=cmax[0] {
                        let Some(chunk) = self.chunks.get(&[cx, cy, cz]) else {
                            continue;
                        };
                        let bx = cx << CHUNK_SHIFT;
                        let lz0 = (smin[2] - bz).clamp(0, CHUNK_SIZE - 1) as usize;
                        let lz1 = (smax[2] - bz).clamp(0, CHUNK_SIZE - 1) as usize;
                        let ly0 = (smin[1] - by).clamp(0, CHUNK_SIZE - 1) as usize;
                        let ly1 = (smax[1] - by).clamp(0, CHUNK_SIZE - 1) as usize;
                        let lx0 = (smin[0] - bx).clamp(0, CHUNK_SIZE - 1) as usize;
                        let lx1 = (smax[0] - bx).clamp(0, CHUNK_SIZE - 1) as usize;
                        for lz in lz0..=lz1 {
                            let iz = bz + lz as i32;
                            let z_off = lz << (2 * CHUNK_SHIFT);
                            for ly in ly0..=ly1 {
                                let iy = by + ly as i32;
                                let yz_off = z_off | (ly << CHUNK_SHIFT);
                                for lx in lx0..=lx1 {
                                    let vox = chunk[yz_off | lx];
                                    if vox.synthetic
                                        || vox.weight < min_weight
                                        || vox.sdf.abs() >= 0.85
                                    {
                                        continue;
                                    }
                                    let ix = bx + lx as i32;
                                    let vc = [
                                        (ix as f64 + 0.5) * vs,
                                        (iy as f64 + 0.5) * vs,
                                        (iz as f64 + 0.5) * vs,
                                    ];
                                    let d = sub(vc, marker.center_mm);
                                    let dn = dot(d, n_hint);
                                    if dn.abs() > search_h {
                                        continue;
                                    }
                                    let du = dot(d, t1);
                                    let dv = dot(d, t2);
                                    let r2 = du * du + dv * dv;
                                    if r2 < sample_r_min * sample_r_min
                                        || r2 > sample_r_max * sample_r_max
                                    {
                                        continue;
                                    }
                                    let sdf_mm = f64::from(vox.sdf) * trunc;
                                    let w = f64::from(vox.weight.min(16.0))
                                        * (1.0 - f64::from(vox.sdf.abs()));
                                    if w <= 1e-6 {
                                        continue;
                                    }
                                    let angle = dv.atan2(du) + std::f64::consts::PI;
                                    let sector = ((angle / (2.0 * std::f64::consts::PI)) * 8.0)
                                        .floor()
                                        as usize
                                        & 7;
                                    let bit = 1u8 << sector;
                                    sector_mask |= bit;
                                    ring_pts.push(RingSample {
                                        d,
                                        sdf_mm,
                                        base_w: w,
                                        rgb: vox.rgb,
                                        res: vox.residual_ema,
                                        bit,
                                    });
                                }
                            }
                        }
                    }
                }
            }

            let has_balanced_coverage = |mask: u8| -> bool {
                let count = mask.count_ones();
                let opposite_pairs = (mask & (mask >> 4)).count_ones();
                count >= 5 || (count >= 4 && opposite_pairs >= 2)
            };

            if ring_pts.len() < 12 || !has_balanced_coverage(sector_mask) {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            }

            // Robust 2-pass IRLS linear fit of `g · d + c = sdf_mm`.
            // In laser mode SDF is projected along the viewing ray, so `|g| = 1 / cos(theta) >= 1`;
            // perpendicular plane distance is `(g · d + c) / |g| = n_fit · d + d_fit`.
            let fit_plane = |weights: &[f64]| -> Option<([f64; 3], f64, f64)> {
                let mut ata = [[0.0f64; 4]; 4];
                let mut atb = [0.0f64; 4];
                for (s, &w) in ring_pts.iter().zip(weights.iter()) {
                    if w <= 1e-9 {
                        continue;
                    }
                    let row = [s.d[0], s.d[1], s.d[2], 1.0];
                    for r in 0..4 {
                        for c in 0..4 {
                            ata[r][c] += w * row[r] * row[c];
                        }
                        atb[r] += w * row[r] * s.sdf_mm;
                    }
                }
                let sol = solve_linear(ata, atb)?;
                let n_raw = [sol[0], sol[1], sol[2]];
                let n_len = norm(n_raw);
                if !(0.35..=3.2).contains(&n_len) {
                    return None;
                }
                let n_fit = scale(n_raw, 1.0 / n_len);
                let d_fit = sol[3] / n_len;
                Some((n_fit, d_fit, n_len))
            };

            let mut weights: Vec<f64> = ring_pts.iter().map(|s| s.base_w).collect();
            let Some((mut n_fit, mut d_fit, mut n_len)) = fit_plane(&weights) else {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            };

            let huber_scale = (0.6 * vs).max(0.35);
            let outlier_cutoff = (trunc * 0.75).max(1.2);
            for _ in 0..2 {
                for (w_slot, s) in weights.iter_mut().zip(ring_pts.iter()) {
                    let err_mm = (dot(n_fit, s.d) + d_fit - s.sdf_mm / n_len).abs();
                    if err_mm > outlier_cutoff {
                        *w_slot = 0.0;
                    } else {
                        let r = err_mm / huber_scale;
                        *w_slot = s.base_w / (1.0 + r * r);
                    }
                }
                let Some((nf, df, nl)) = fit_plane(&weights) else {
                    n_len = 0.0;
                    break;
                };
                n_fit = nf;
                d_fit = df;
                n_len = nl;
            }

            if n_len <= 0.0 {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            }

            // Verify fitted normal agrees with the marker's outward normal / viewing hint.
            if has_hint && dot(n_fit, n_hint) < 0.5 {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            }
            if d_fit.abs() > (trunc * 1.2).max(2.0) {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            }

            // Recompute inlier coverage, RMSE, and color strictly from plane inliers.
            let mut inlier_count = 0usize;
            let mut inlier_sector_mask = 0u8;
            let mut w_sum = 0.0f64;
            let mut err2_sum = 0.0f64;
            let mut rgb_sum = [0.0f64; 3];
            let mut res_sum = 0.0f64;
            for (s, &rob_w) in ring_pts.iter().zip(weights.iter()) {
                let err_mm = dot(n_fit, s.d) + d_fit - s.sdf_mm / n_len;
                if err_mm.abs() > outlier_cutoff || rob_w <= 1e-9 {
                    continue;
                }
                inlier_count += 1;
                inlier_sector_mask |= s.bit;
                w_sum += s.base_w;
                err2_sum += s.base_w * err_mm * err_mm;
                for ch in 0..3 {
                    rgb_sum[ch] += s.base_w * f64::from(s.rgb[ch]);
                }
                res_sum += s.base_w * f64::from(s.res);
            }

            let inlier_ratio = inlier_count as f64 / ring_pts.len() as f64;
            let rmse_mm = if w_sum > 1e-6 {
                (err2_sum / w_sum).sqrt()
            } else {
                f64::INFINITY
            };
            let max_rmse = (trunc * 0.5).clamp(0.4, 0.9);
            if inlier_count < 12
                || inlier_ratio < 0.6
                || !has_balanced_coverage(inlier_sector_mask)
                || rmse_mm > max_rmse
            {
                self.clear_stale_synthetic_voxels(marker.center_mm, clear_r, None);
                continue;
            }

            let avg_rgb = [
                (rgb_sum[0] / w_sum).clamp(0.0, 255.0) as f32,
                (rgb_sum[1] / w_sum).clamp(0.0, 255.0) as f32,
                (rgb_sum[2] / w_sum).clamp(0.0, 255.0) as f32,
            ];
            let avg_res = (res_sum / w_sum).clamp(0.0, 1.0) as f32;
            let fill_weight = min_weight.max(2.0);
            let p0 = sub(marker.center_mm, scale(n_fit, d_fit));

            // Remove any previously written synthetic voxels from an older orientation/position.
            self.clear_stale_synthetic_voxels(
                marker.center_mm,
                clear_r,
                Some((p0, n_fit, hole_r, trunc)),
            );

            let (fmin, fmax) = disc_voxel_bounds(p0, n_fit, hole_r + vs, trunc + vs, vs);

            for iz in fmin[2]..=fmax[2] {
                for iy in fmin[1]..=fmax[1] {
                    for ix in fmin[0]..=fmax[0] {
                        let key = [ix, iy, iz];
                        let existing = self.get_voxel(key);
                        if existing.is_some_and(|v| !v.synthetic && v.weight > 0.0) {
                            continue;
                        }
                        let vc = [
                            (ix as f64 + 0.5) * vs,
                            (iy as f64 + 0.5) * vs,
                            (iz as f64 + 0.5) * vs,
                        ];
                        let rel = sub(vc, p0);
                        let signed_d = dot(rel, n_fit);
                        if signed_d.abs() > trunc {
                            continue;
                        }
                        let d_tan2 = dot(rel, rel) - signed_d * signed_d;
                        if d_tan2 > hole_r * hole_r {
                            continue;
                        }
                        let new_sdf = (signed_d / trunc).clamp(-1.0, 1.0) as f32;
                        // Only the incremental preview may retain an older plane fit.
                        if only_dirty && existing.is_some_and(|v| {
                            v.synthetic && (v.sdf - new_sdf).abs() < 0.02 && v.weight >= fill_weight
                        }) {
                            continue;
                        }
                        self.insert_voxel(
                            key,
                            Voxel {
                                sdf: new_sdf,
                                weight: fill_weight,
                                residual_ema: avg_res,
                                rgb: avg_rgb,
                                last_seen: self.frame_counter,
                                obs_frames: 0,
                                view_mask: 0,
                                synthetic: true,
                                reserved: 0,
                            },
                        );
                        self.mark_voxel_dirty(key);
                        total_filled += 1;
                    }
                }
            }
        }

        total_filled
    }

    /// Trilinearly interpolate the signed distance (in mm) of the fused surface at a
    /// world-space position. Missing corner voxels fall back to the mean of the present
    /// corners; returns `None` where the volume holds no observation at all.
    ///
    /// This samples the *original* (unedited, pre-repair) scan surface and is the reference
    /// for colored deviation analysis of processed meshes.
    pub fn sample_world_signed_mm(&self, world: [f64; 3]) -> Option<f32> {
        let vs = f64::from(self.voxel_size_mm);
        let inv = 1.0 / vs;
        let fx = world[0] * inv - 0.5;
        let fy = world[1] * inv - 0.5;
        let fz = world[2] * inv - 0.5;
        let x0 = fx.floor() as i32;
        let y0 = fy.floor() as i32;
        let z0 = fz.floor() as i32;
        let tx = fx - x0 as f64;
        let ty = fy - y0 as f64;
        let tz = fz - z0 as f64;

        let mut vals: [Option<f32>; 8] = [None; 8];
        let mut present_sum = 0.0f32;
        let mut present_n = 0usize;
        for ci in 0..8 {
            let key = [
                x0 + (ci & 1) as i32,
                y0 + ((ci >> 1) & 1) as i32,
                z0 + ((ci >> 2) & 1) as i32,
            ];
            if let Some(v) = self.get_voxel(key).filter(|v| !v.synthetic) {
                vals[ci] = Some(v.sdf);
                present_sum += v.sdf;
                present_n += 1;
            }
        }
        if present_n == 0 {
            return None;
        }
        let fallback = present_sum / present_n as f32;
        let at = |ci: usize| -> f64 { f64::from(vals[ci].unwrap_or(fallback)) };
        let c00 = at(0) * (1.0 - tz) + at(4) * tz;
        let c10 = at(1) * (1.0 - tz) + at(5) * tz;
        let c01 = at(2) * (1.0 - tz) + at(6) * tz;
        let c11 = at(3) * (1.0 - tz) + at(7) * tz;
        let c0 = c00 * (1.0 - ty) + c01 * ty;
        let c1 = c10 * (1.0 - ty) + c11 * ty;
        let sdf = c0 * (1.0 - tx) + c1 * tx;
        Some((sdf * f64::from(self.trunc_dist_mm)) as f32)
    }

    /// Build an [`ExtractionMask`] of occupied voxels NOT supported by any point of the
    /// given (possibly edited) cloud within `support_radius_mm`.
    ///
    /// This is how point cloud edits are taken into account consistently during meshing:
    /// deleted regions stop supporting their voxels, so extraction treats them as absent
    /// while the volume itself (the unchanged original scan data) is never modified.
    /// Marker bridges have surface points too: once cropped, an unsupported
    /// synthetic patch must not reappear as a disconnected piece of mesh.
    pub fn build_edit_mask(
        &self,
        cloud_positions: &[[f32; 3]],
        support_radius_mm: f32,
    ) -> ExtractionMask {
        let mut removed = HashSet::default();
        if cloud_positions.is_empty() {
            return ExtractionMask { removed };
        }
        let vs = f64::from(self.voxel_size_mm);
        let radius = f64::from(support_radius_mm.max(0.01));
        let r2 = radius * radius;
        // Spatial hash over cloud points with cubic cells of the support radius.
        let cell = radius;
        let mut hash: HashMap<[i32; 3], Vec<[f32; 3]>> = HashMap::default();
        for &p in cloud_positions {
            let key = [
                (f64::from(p[0]) / cell).floor() as i32,
                (f64::from(p[1]) / cell).floor() as i32,
                (f64::from(p[2]) / cell).floor() as i32,
            ];
            hash.entry(key).or_default().push(p);
        }
        let supported = |cx: f64, cy: f64, cz: f64| -> bool {
            let base = [
                (cx / cell).floor() as i32,
                (cy / cell).floor() as i32,
                (cz / cell).floor() as i32,
            ];
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if let Some(pts) = hash.get(&[base[0] + dx, base[1] + dy, base[2] + dz]) {
                            for p in pts {
                                let ddx = f64::from(p[0]) - cx;
                                let ddy = f64::from(p[1]) - cy;
                                let ddz = f64::from(p[2]) - cz;
                                if ddx * ddx + ddy * ddy + ddz * ddz <= r2 {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }
            false
        };

        for (&ck, chunk) in &self.chunks {
            let bx = f64::from(ck[0] << CHUNK_SHIFT);
            let by = f64::from(ck[1] << CHUNK_SHIFT);
            let bz = f64::from(ck[2] << CHUNK_SHIFT);
            for (idx, v) in chunk.iter().enumerate() {
                if v.weight <= 0.0 {
                    continue;
                }
                let lx = (idx as i32 & CHUNK_MASK) as f64;
                let ly = ((idx as i32 >> CHUNK_SHIFT) & CHUNK_MASK) as f64;
                let lz = (idx as i32 >> (2 * CHUNK_SHIFT)) as f64;
                let cx = (bx + lx + 0.5) * vs;
                let cy = (by + ly + 0.5) * vs;
                let cz = (bz + lz + 0.5) * vs;
                if !supported(cx, cy, cz) {
                    removed.insert([(bx + lx) as i32, (by + ly) as i32, (bz + lz) as i32]);
                }
            }
        }
        ExtractionMask { removed }
    }

    /// Dual Contouring vertex placement: solve the per-cell QEF
    /// `min_x Σ (n_i · (x - p_i))² + λ‖x - mass‖²` over the Hermite edge data
    /// (intersection point `p_i` + gradient normal `n_i` per sign-changing edge),
    /// then clamp into the cell. Falls back to the Surface Nets mass point when the
    /// regularized system is singular.
    fn extract_cell_vertex_dc(
        &self,
        x: i32,
        y: i32,
        z: i32,
        corners: &[Voxel; 8],
        vs: f32,
    ) -> Option<([f32; 3], [f32; 3], [u8; 3], f32)> {
        const EDGES: [(usize, usize); 12] = [
            (0, 1),
            (2, 3),
            (4, 5),
            (6, 7),
            (0, 2),
            (1, 3),
            (4, 6),
            (5, 7),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ];
        // Per-corner gradient from in-cell differences (both endpoints are guaranteed
        // present here — the caller only invokes this for fully observed cells).
        let mut grad = [[0.0f64; 3]; 8];
        for ci in 0..8 {
            let dx = f64::from(corners[ci | 1].sdf - corners[ci & !1].sdf);
            let dy = f64::from(corners[ci | 2].sdf - corners[ci & !2].sdf);
            let dz = f64::from(corners[ci | 4].sdf - corners[ci & !4].sdf);
            grad[ci] = [dx, dy, dz];
        }

        let corner_pos = |ci: usize| -> [f64; 3] {
            [
                f64::from(x) + (ci & 1) as f64 + 0.5,
                f64::from(y) + ((ci >> 1) & 1) as f64 + 0.5,
                f64::from(z) + ((ci >> 2) & 1) as f64 + 0.5,
            ]
        };

        let mut sum_n = [0.0f64; 3];
        let mut mass = [0.0f64; 3];
        let mut crossings = 0usize;
        let mut ata = [[0.0f64; 3]; 3];
        let mut atb = [0.0f64; 3];
        for (a, b) in EDGES {
            let sa = corners[a].sdf;
            let sb = corners[b].sdf;
            if (sa < 0.0) == (sb < 0.0) {
                continue;
            }
            let t = (sa / (sa - sb)).clamp(0.0, 1.0) as f64;
            let pa = corner_pos(a);
            let pb = corner_pos(b);
            let p = [
                pa[0] + (pb[0] - pa[0]) * t,
                pa[1] + (pb[1] - pa[1]) * t,
                pa[2] + (pb[2] - pa[2]) * t,
            ];
            let mut n = [
                grad[a][0] * (1.0 - t) + grad[b][0] * t,
                grad[a][1] * (1.0 - t) + grad[b][1] * t,
                grad[a][2] * (1.0 - t) + grad[b][2] * t,
            ];
            let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if nlen < 1e-9 {
                continue;
            }
            n = [n[0] / nlen, n[1] / nlen, n[2] / nlen];
            for r in 0..3 {
                sum_n[r] += n[r];
                mass[r] += p[r];
                for c in 0..3 {
                    ata[r][c] += n[r] * n[c];
                }
                atb[r] += n[r] * (n[0] * p[0] + n[1] * p[1] + n[2] * p[2]);
            }
            crossings += 1;
        }
        if crossings == 0 {
            return None;
        }
        let inv_c = 1.0 / crossings as f64;
        let mass = [mass[0] * inv_c, mass[1] * inv_c, mass[2] * inv_c];

        // Tikhonov regularization toward the mass point keeps degenerate systems finite.
        let trace = ata[0][0] + ata[1][1] + ata[2][2];
        let lambda = 1e-3 * (trace / 3.0 + 1.0);
        for r in 0..3 {
            ata[r][r] += lambda;
            atb[r] += lambda * mass[r];
        }
        let mut sol = solve_linear(ata, atb).unwrap_or(mass);

        // Hard in-cell clamp: the QEF optimum may lie far outside on noisy cells; pulling
        // it back inside the dual cell guarantees burr-free, spike-free vertex placement.
        let lo = [
            f64::from(x) + 0.55,
            f64::from(y) + 0.55,
            f64::from(z) + 0.55,
        ];
        let hi = [
            f64::from(x) + 1.45,
            f64::from(y) + 1.45,
            f64::from(z) + 1.45,
        ];
        for k in 0..3 {
            sol[k] = sol[k].clamp(lo[k], hi[k]);
        }

        let nrm = normalize(sum_n);
        let (col, quality) = corner_color_quality(corners, self.trunc_dist_mm);
        Some((
            [
                (sol[0] * f64::from(vs)) as f32,
                (sol[1] * f64::from(vs)) as f32,
                (sol[2] * f64::from(vs)) as f32,
            ],
            [nrm[0] as f32, nrm[1] as f32, nrm[2] as f32],
            col,
            quality,
        ))
    }
}

/// Relative reliability, never a metric sigma. Repeated splats cannot buy frame support.
pub fn geometric_quality(weight: f32, frames: f32, residual_mm: f32) -> f32 {
    let coverage = (frames / 12.).clamp(0., 1.);
    let confidence = weight / (weight + 2.);
    coverage * confidence * (0.30 + 0.70 * (1. - residual_mm / 0.5).clamp(0., 1.))
}

fn corner_quality(corners: &[Voxel; 8], trunc: f32) -> f32 {
    corners
        .iter()
        .filter(|v| !v.synthetic)
        .map(|v| geometric_quality(v.weight, v.obs_frames.into(), v.residual_ema * trunc))
        .sum::<f32>()
        / 8.
}

/// Shared corner-mean color + observation-quality computation for dual-cell vertices.
fn corner_color_quality(corners: &[Voxel; 8], trunc_dist_mm: f32) -> ([u8; 3], f32) {
    let mut sum_c = [0.0f32; 3];
    for c in corners {
        for ch in 0..3 {
            sum_c[ch] += c.rgb[ch];
        }
    }
    let quality = corner_quality(corners, trunc_dist_mm);
    (
        [
            (sum_c[0] / 8.0).clamp(0.0, 255.0) as u8,
            (sum_c[1] / 8.0).clamp(0.0, 255.0) as u8,
            (sum_c[2] / 8.0).clamp(0.0, 255.0) as u8,
        ],
        quality,
    )
}

#[allow(clippy::type_complexity)]
fn extract_cell_vertex(
    x: i32,
    y: i32,
    z: i32,
    corners: &[Voxel; 8],
    vs: f32,
    trunc_dist_mm: f32,
) -> Option<([f32; 3], [f32; 3], [u8; 3], f32)> {
    const EDGES: [(usize, usize); 12] = [
        (0, 1),
        (2, 3),
        (4, 5),
        (6, 7),
        (0, 2),
        (1, 3),
        (4, 6),
        (5, 7),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut sum_p = [0.0f64; 3];
    let mut sum_c = [0.0f32; 3];
    let mut crossings = 0usize;
    for (a, b) in EDGES {
        let sa = corners[a].sdf;
        let sb = corners[b].sdf;
        if (sa < 0.0) == (sb < 0.0) {
            continue;
        }
        let t = (sa / (sa - sb)).clamp(0.0, 1.0) as f64;
        let pa = [
            (x + (a & 1) as i32) as f64 + 0.5,
            (y + ((a >> 1) & 1) as i32) as f64 + 0.5,
            (z + ((a >> 2) & 1) as i32) as f64 + 0.5,
        ];
        let pb = [
            (x + (b & 1) as i32) as f64 + 0.5,
            (y + ((b >> 1) & 1) as i32) as f64 + 0.5,
            (z + ((b >> 2) & 1) as i32) as f64 + 0.5,
        ];
        let p = add(scale(pa, 1.0 - t), scale(pb, t));
        sum_p = add(sum_p, p);
        for ch in 0..3 {
            sum_c[ch] += corners[a].rgb[ch] * (1.0 - t as f32) + corners[b].rgb[ch] * t as f32;
        }
        crossings += 1;
    }
    if crossings == 0 {
        return None;
    }
    let avg_p = scale(sum_p, vs as f64 / crossings as f64);
    let gx = (corners[1].sdf - corners[0].sdf)
        + (corners[3].sdf - corners[2].sdf)
        + (corners[5].sdf - corners[4].sdf)
        + (corners[7].sdf - corners[6].sdf);
    let gy = (corners[2].sdf - corners[0].sdf)
        + (corners[3].sdf - corners[1].sdf)
        + (corners[6].sdf - corners[4].sdf)
        + (corners[7].sdf - corners[5].sdf);
    let gz = (corners[4].sdf - corners[0].sdf)
        + (corners[5].sdf - corners[1].sdf)
        + (corners[6].sdf - corners[2].sdf)
        + (corners[7].sdf - corners[3].sdf);
    let nrm = normalize([gx as f64, gy as f64, gz as f64]);

    let quality = corner_quality(corners, trunc_dist_mm);

    Some((
        [avg_p[0] as f32, avg_p[1] as f32, avg_p[2] as f32],
        [nrm[0] as f32, nrm[1] as f32, nrm[2] as f32],
        [
            (sum_c[0] / crossings as f32).clamp(0.0, 255.0) as u8,
            (sum_c[1] / crossings as f32).clamp(0.0, 255.0) as u8,
            (sum_c[2] / crossings as f32).clamp(0.0, 255.0) as u8,
        ],
        quality,
    ))
}

#[test]
#[ignore = "diagnostic: measure live surface row spacing without camera noise"]
fn audit_tilted_cell_rows() {
    let pitch = 0.5_f32;
    for slope in [0_f32, 0.05, 0.1, 0.2] {
        let mut row = Vec::new();
        let mut max_err = 0_f32;
        for x in 0..100 {
            for y in -2..24 {
                let corners = std::array::from_fn(|i| {
                    let px = (x as f32 + (i & 1) as f32 + 0.5) * pitch;
                    let py = (y as f32 + ((i >> 1) & 1) as f32 + 0.5) * pitch;
                    Voxel {
                        sdf: (py - 0.017 - slope * px) / (1. + slope * slope).sqrt(),
                        ..Default::default()
                    }
                });
                if let Some((p, _, _, _)) = extract_cell_vertex(x, y, 0, &corners, pitch, 1.) {
                    row.push(p[0]);
                    max_err = max_err.max((p[1] - 0.017 - slope * p[0]).abs());
                }
            }
        }
        row.sort_by(f32::total_cmp);
        let narrow: Vec<_> = row
            .windows(2)
            .filter(|w| w[1] - w[0] < 0.3)
            .map(|w| 0.5 * (w[0] + w[1]))
            .collect();
        eprintln!(
            "slope={slope} rows={} narrow={} first={:?} max_height_error={max_err}",
            row.len(),
            narrow.len(),
            &narrow[..narrow.len().min(5)]
        );
        assert!(!row.is_empty() && max_err < 0.00001);
    }
}

fn tangent_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_axis = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let t1 = normalize(cross(n, ref_axis));
    let t2 = cross(n, t1);
    (t1, t2)
}

fn disc_voxel_bounds(
    center: [f64; 3],
    normal: [f64; 3],
    radius: f64,
    half_height: f64,
    vs: f64,
) -> ([i32; 3], [i32; 3]) {
    let mut min_k = [0i32; 3];
    let mut max_k = [0i32; 3];
    for k in 0..3 {
        let ext =
            radius * (1.0 - normal[k] * normal[k]).max(0.0).sqrt() + half_height * normal[k].abs();
        min_k[k] = ((center[k] - ext) / vs).floor() as i32;
        max_k[k] = ((center[k] + ext) / vs).ceil() as i32;
    }
    (min_k, max_k)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_sigma_must_not_receive_maximal_inverse_variance() {
        let mut volume = TsdfVolume::new(1.0);
        let result = volume.integrate_points_world_weighted(
            &[[0., 0., 0.25]],
            &[[0., 0., 1.]],
            None,
            None,
            Some(&[0.]),
            2.0,
            &FusionWeighting {
                mode: WeightingMode::Huber { delta_mm: 0.1 },
                ..FusionWeighting::UNIFORM
            },
        );
        assert!(matches!(
            result,
            Err(TsdfIntegrationError::InvalidSigma { index: 0 })
        ));
        assert_eq!(volume.voxel_count(), 0);
    }

    #[test]
    fn soft_band_preserves_voxels_and_metric_distance() {
        let p = [[0.05, 0.05, 0.05]];
        let n = [[0., 0., 1.]];
        let mut plain = TsdfVolume::new(0.1);
        plain.integrate_frame_v2(&p, &n, None, &n, 3., 0.15, &FusionWeighting::UNIFORM, None).unwrap();
        let mut soft = TsdfVolume::new(0.1);
        for half in [0., f32::NAN, 4.] {
            assert!(soft.integrate_frame_soft(&p, &n, &n, 3., 0.15, half).is_err());
        }
        assert_eq!(soft.voxel_count(), 0);
        soft.integrate_frame_soft(&p, &n, &n, 3., 0.15, 1.).unwrap();
        assert_eq!(soft.voxel_count(), plain.voxel_count());
        let mut radial = TsdfVolume::new(0.1);
        radial.integrate_frame_radial(&p, &n, &n, 3., 0.15, 1.).unwrap();
        assert_eq!(radial.voxel_count(), plain.voxel_count());
        let mut adaptive = TsdfVolume::new(0.1);
        for invalid in [&[][..], &[f32::NAN], &[-0.1], &[1.1]] {
            assert!(adaptive.integrate_frame_supported(&p, &n, &n, 3., 0.15, 1., invalid).is_err());
        }
        assert_eq!(adaptive.voxel_count(), 0);
        for (support, expected) in [(0., 0.2), (0.5, 0.6), (1., 1.)] {
            let mut mixed = TsdfVolume::new(0.1);
            mixed.integrate_frame_supported(&p, &n, &n, 3., 0.15, 1., &[support]).unwrap();
            assert_eq!(mixed.voxel_count(), plain.voxel_count());
            assert!((mixed.get_voxel([1, 0, 1]).unwrap().weight - expected).abs() < 1e-5);
            let mut final_pass = TsdfVolume::new(0.1);
            let mut stats = SplatReport::default();
            final_pass.integrate_frame_v2_supported(
                &p, &n, Some(&[[31, 52, 73]]), &n, 3., 0.15,
                &FusionWeighting::UNIFORM, Some(&mut stats), &[support],
            ).unwrap();
            let hit = final_pass.get_voxel([1, 0, 1]).unwrap();
            assert_eq!(hit.weight, mixed.get_voxel([1, 0, 1]).unwrap().weight);
            assert_eq!(hit.obs_frames, 1);
            assert_eq!(hit.rgb, [31., 52., 73.]);
            assert_eq!(stats.accepted as usize, plain.voxel_count());
            assert_eq!(stats.rejected, 0);
        }
        for (key, weight) in [([1, 0, 0], 0.5), ([0, 0, 1], 0.5), ([1, 0, 1], 0.2)] {
            let v = radial.get_voxel(key).unwrap();
            assert!((v.weight - weight).abs() < 1e-5);
            assert_eq!(v.sdf, plain.get_voxel(key).unwrap().sdf);
        }
        for (z, weight) in [(0, 1.), (1, 0.5), (-1, 0.5), (2, 1. / 17.)] {
            let v = soft.get_voxel([0, 0, z]).unwrap();
            assert!((v.weight - weight).abs() < 1e-5);
            assert_eq!(v.sdf, plain.get_voxel([0, 0, z]).unwrap().sdf);
            assert_eq!(v.obs_frames, 1);
        }
    }

    #[test]
    fn frozen_huber_uses_the_same_reference_for_every_hit() {
        let mut prior = TsdfVolume::new(0.1);
        let n = [[0., 0., 1.]];
        let p = [[0.05, 0.05, 0.05]];
        prior.integrate_frame_v2(&p, &n, None, &n, 3., 0.15, &FusionWeighting::UNIFORM, None).unwrap();
        for zs in [[0.25, 0.05], [0.05, 0.25]] {
            let mut out = TsdfVolume::new(0.1);
            for z in zs {
                out.integrate_frame_frozen(&[[0.05, 0.05, z]], &n, &n, &prior, 0.15, 0.05).unwrap();
            }
            let v = out.get_voxel([0; 3]).unwrap();
            assert!((v.weight - 1.25).abs() < 1e-5);
            assert!((v.sdf * 0.3 + 0.04).abs() < 1e-5);
            assert_eq!(v.obs_frames, 2);
        }
        let mut bad = TsdfVolume::new(0.2);
        assert!(bad.integrate_frame_frozen(&p, &n, &n, &prior, 0.15, 0.05).is_err());
        assert_eq!(bad.voxel_count(), 0);
    }

    #[test]
    fn evidence_excludes_fill_and_caps_frame_coverage() {
        let real = Voxel {
            weight: 20.,
            obs_frames: 1,
            sdf: 0.1,
            ..Default::default()
        };
        let fill = Voxel {
            synthetic: true,
            obs_frames: 12,
            sdf: -0.5,
            ..real
        };
        assert_eq!(
            VertexStats::from_corners(&[fill; 8]),
            VertexStats::default()
        );
        let q = |v| corner_color_quality(&[v; 8], 2.5).1;
        assert_eq!(q(fill), 0.);
        assert!(
            q(real)
                < q(Voxel {
                    obs_frames: 12,
                    ..real
                })
        );
        let mut corners = [real; 8];
        corners[0].sdf = -0.1;
        assert_eq!(
            extract_cell_vertex(0, 0, 0, &corners, 1., 2.5).unwrap().3,
            q(real)
        );
        let mut a = TsdfVolume::new(1.);
        let mut b = TsdfVolume::new(1.);
        a.insert_voxel([0; 3], fill);
        assert_eq!(a.sample_world_signed_mm([0.5; 3]), None);
        b.insert_voxel([0; 3], real);
        let c = TsdfVolume::resample_sources(
            &[(&a, Pose3::identity(), None), (&b, Pose3::identity(), None)],
            1.,
        );
        assert_eq!(c.get_voxel([0; 3]).unwrap().obs_frames, 1);
        assert_eq!(
            c.sample_world_signed_mm([0.5; 3]),
            b.sample_world_signed_mm([0.5; 3])
        );
    }

    #[test]
    fn robust_first_measured_observation_overrides_conflicting_synthetic_sample() {
        let mut volume = TsdfVolume::new(1.0);
        volume.insert_voxel(
            [0, 0, 0],
            Voxel {
                sdf: -0.5,
                weight: 20.0,
                obs_frames: 8,
                synthetic: true,
                ..Default::default()
            },
        );
        volume
            .integrate_points_world_weighted(
                &[[0.0, 0.0, 0.25]],
                &[[0.0, 0.0, 1.0]],
                None,
                None,
                Some(&[0.01]),
                2.0,
                &FusionWeighting {
                    mode: WeightingMode::Tukey { c_mm: 0.01 },
                    ..FusionWeighting::UNIFORM
                },
            )
            .unwrap();
        let voxel = volume.get_voxel([0, 0, 0]).unwrap();
        assert!(
            !voxel.synthetic,
            "a repair is not prior evidence against the first measurement"
        );
        assert_eq!(voxel.obs_frames, 1);
        assert_eq!(volume.sample_world_signed_mm([0.5; 3]), Some(0.25));
    }

    #[test]
    fn high_confidence_world_observation_preserves_distance_and_color_at_weight_cap() {
        let mut volume = TsdfVolume::new(1.0);
        volume
            .integrate_points_world_weighted(
                &[[0.0, 0.0, 0.2]],
                &[[0.0, 0.0, 1.0]],
                Some(&[[20, 80, 120]]),
                None,
                Some(&[0.01]),
                2.5,
                &FusionWeighting {
                    sigma_ref_mm: 0.2,
                    ..FusionWeighting::UNIFORM
                },
            )
            .unwrap();
        let distance = volume.sample_world_signed_mm([0.5, 0.5, 0.5]).unwrap();
        assert!(
            (distance - 0.3).abs() < 1e-6,
            "one observation must stay at its measured distance despite weight saturation: {distance}"
        );
        let voxel = volume.get_voxel([0, 0, 0]).unwrap();
        assert_eq!(voxel.weight, 128.0);
        for (actual, expected) in voxel.rgb.iter().zip([20.0, 80.0, 120.0]) {
            assert!((actual - expected).abs() < 1e-4);
        }
    }

    #[test]
    fn world_fusion_nondefault_truncation_samples_metric_distance() {
        let mut volume = TsdfVolume::new(1.0);
        volume
            .integrate_points_world(&[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]], None, None, 2.5)
            .unwrap();

        let sampled = volume
            .sample_world_signed_mm([0.5, 0.5, 0.5])
            .expect("occupied centre must sample");
        assert!(
            (sampled - 0.5).abs() < 1e-6,
            "expected +0.5 mm at the occupied centre, got {sampled} mm"
        );
    }

    #[test]
    fn canonical_world_normalization_survives_repeat_snapshot_and_resample() {
        let mut volume = TsdfVolume::new(1.0);
        let point = [[10.0, -3.0, 20.0]];
        let normal = [[0.0, 0.0, -1.0]];
        volume
            .integrate_points_world(&point, &normal, None, None, 4.0)
            .unwrap();
        volume
            .integrate_points_world(&point, &normal, None, None, 4.0)
            .unwrap();
        assert_eq!(volume.trunc_dist_mm, 4.0);
        let world = [10.5, -2.5, 20.5];
        assert!((volume.sample_world_signed_mm(world).unwrap() + 0.5).abs() < 1e-6);

        let mut bytes = Vec::new();
        volume.write_snapshot(&mut bytes).unwrap();
        let restored = TsdfVolume::read_snapshot(bytes.as_slice()).unwrap();
        assert_eq!(restored.trunc_dist_mm, 4.0);
        assert!((restored.sample_world_signed_mm(world).unwrap() + 0.5).abs() < 1e-6);

        let resampled = TsdfVolume::resample_sources(&[(&restored, Pose3::identity(), None)], 1.0);
        assert!((resampled.sample_world_signed_mm(world).unwrap() + 0.5).abs() < 1e-6);
    }

    #[test]
    fn world_normalization_policy_rejects_mismatch_and_invalid_input_before_mutation() {
        let mut volume = TsdfVolume::new(1.0);
        volume
            .integrate_points_world(&[[0.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]], None, None, 2.5)
            .unwrap();
        let before_count = volume.voxel_count();
        let before_frame = volume.frame_counter;
        assert!(matches!(
            volume.integrate_points_world(&[[1.0, 0.0, 0.0]], &[[0.0, 0.0, 1.0]], None, None, 4.0),
            Err(TsdfIntegrationError::TruncationPolicyMismatch { .. })
        ));
        assert_eq!(volume.voxel_count(), before_count);
        assert_eq!(volume.frame_counter, before_frame);
        assert!(matches!(
            volume.integrate_points_world(
                &[[1.0, 0.0, 0.0]],
                &[[0.0, 0.0, 1.0]],
                None,
                None,
                f32::NAN
            ),
            Err(TsdfIntegrationError::InvalidTruncationVoxels(_))
        ));
        assert_eq!(volume.voxel_count(), before_count);
        assert_eq!(volume.frame_counter, before_frame);
        assert!(matches!(
            volume.integrate_points_world(&[[1.0, 0.0, 0.0]], &[[0.0, 0.0, 0.0]], None, None, 2.5),
            Err(TsdfIntegrationError::InvalidNormal { .. })
        ));
        assert_eq!(volume.voxel_count(), before_count);
        assert_eq!(volume.frame_counter, before_frame);
    }

    #[test]
    fn fine_grid_does_not_drop_hits_near_voxel_centers() {
        for mm in [0.02_f32, 0.05, 0.1, 0.2] {
            for offset in [-0.51, -0.49, 0.0, 0.49, 0.51] {
                let mut vol = TsdfVolume::new(mm);
                let x = offset * f64::from(mm);
                vol.integrate_points_world(&[[x, x, 0.]], &[[0., 0., 1.]], None, None, 2.)
                    .unwrap();
                let mesh = vol.extract_mesh(1.);
                assert!(!mesh.vertices.is_empty(), "mm={mm} offset={offset}");
                assert!(mesh.vertices.iter().all(|v| v[2].abs() < 1e-6));
            }
        }
    }

    #[test]
    fn tsdf_fuses_flat_surface_and_extracts_mesh() {
        let mut vol = TsdfVolume::new(2.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for x in -5..=5 {
            for y in -5..=5 {
                pts.push([x as f64 * 2.0, y as f64 * 2.0, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        let mesh = vol.extract_mesh(1.0);
        assert!(mesh.vertices.len() > 20, "verts={}", mesh.vertices.len());
        assert!(mesh.indices.len() > 20, "tris={}", mesh.indices.len());
    }
}

#[cfg(test)]
mod saturation_tests {
    use super::*;
    #[test]
    fn saturated_weights_preserve_signed_distance_and_color() {
        let mut volume = TsdfVolume::new(1.0);
        let mut samples = vec![[0., 0., 0., 2.]; 125];
        samples[0] = [0., 0., 0., 0.5];
        for _ in 0..300 {
            volume.integrate_colored_samples(&samples, Some(&[[10, 20, 30]]));
        }
        let voxel = volume.get_voxel([0, 0, 0]).unwrap();
        assert_eq!(voxel.weight, 128.);
        assert!((voxel.sdf - 0.5).abs() < 1e-6);
        assert_eq!(voxel.rgb, [10., 20., 30.]);
    }

    #[test]
    fn tsdf_quality_grows_with_consistent_passes_and_min_weight_suppresses_outliers() {
        let mut vol = TsdfVolume::new(1.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for x in -3..=3 {
            for y in -3..=3 {
                pts.push([x as f64, y as f64, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        // Single-frame outlier far from plane
        vol.integrate_points(
            &[[50.0, 50.0, 50.0]],
            &[[0.0, 0.0, 1.0]],
            None,
            &Pose3::identity(),
        );
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        let mesh_pass1 = vol.extract_mesh(1.0);
        let q1 = mesh_pass1.quality.iter().copied().sum::<f32>()
            / mesh_pass1.quality.len().max(1) as f32;

        // 11 more consistent passes on the plane (not on the outlier)
        for _ in 0..11 {
            vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        }
        let mesh_pass12 = vol.extract_mesh(2.0);
        assert!(!mesh_pass12.vertices.is_empty());
        // Single-frame outlier at (50, 50, 50) must be suppressed by min_weight = 2.0
        assert!(mesh_pass12.vertices.iter().all(|v| v[0] < 20.0));
        let q12 =
            mesh_pass12.quality.iter().copied().sum::<f32>() / mesh_pass12.quality.len() as f32;
        assert!(
            q12 > q1 + 0.5,
            "expected quality growth: q1={q1}, q12={q12}"
        );
    }

    #[test]
    fn marker_fill_requires_external_support_and_preserves_weak_measurements() {
        let marker = MarkerHole {
            center_mm: [0.; 3],
            normal: [0., 0., 1.],
            inner_diameter_mm: 6.,
        };
        for external in [false, true] {
            let mut vol = TsdfVolume::new(0.25);
            for x in -30..30 {
                for y in -30..30 {
                    let r = (x as f64 + 0.5).hypot(y as f64 + 0.5) * 0.25;
                    if !(if external { 5.5..7.0 } else { 3.0..4.5 }).contains(&r) {
                        continue;
                    }
                    for z in -2..2 {
                        vol.insert_voxel(
                            [x, y, z],
                            Voxel {
                                sdf: (z as f32 + 0.5) * 0.25 / vol.trunc_dist_mm,
                                weight: 3.,
                                obs_frames: 3,
                                ..Default::default()
                            },
                        );
                    }
                }
            }
            vol.insert_voxel(
                [0; 3],
                Voxel {
                    sdf: -0.25,
                    weight: 0.5,
                    obs_frames: 1,
                    ..Default::default()
                },
            );
            assert_eq!(
                vol.fill_marker_holes(std::slice::from_ref(&marker), 2.) > 0,
                external
            );
            let weak = vol.get_voxel([0; 3]).unwrap();
            assert!(!weak.synthetic);
            assert_eq!((weak.sdf, weak.weight, weak.obs_frames), (-0.25, 0.5, 1));
        }
    }

    #[test]
    fn fill_marker_holes_bridges_masked_marker_without_overwriting_real_voxels() {
        let mut vol = TsdfVolume::new(1.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        let mut cols = Vec::new();
        // Flat surface at z = 0 with a 6 mm radius circular hole at the origin (masked marker).
        for ix in -16..=16 {
            for iy in -16..=16 {
                let x = ix as f64;
                let y = iy as f64;
                if x * x + y * y <= 6.0 * 6.0 {
                    continue;
                }
                pts.push([x, y, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
                cols.push([40u8, 120, 200]);
            }
        }
        // Two passes so observed voxels have weight >= 2.0
        vol.integrate_points(&pts, &nrms, Some(&cols), &Pose3::identity());
        vol.integrate_points(&pts, &nrms, Some(&cols), &Pose3::identity());

        let before = vol.extract_mesh(2.0);
        assert!(
            before
                .vertices
                .iter()
                .all(|v| v[0] * v[0] + v[1] * v[1] > 16.0),
            "expected open hole around origin before fill"
        );

        let sentinel_key = [10, 0, 0];
        let sentinel_before = vol.get_voxel(sentinel_key).unwrap();

        let filled = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.0, 0.0, 0.15], // slight sticker-thickness offset
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert!(filled > 50, "expected filled voxels, got {filled}");

        // Existing real voxel must be untouched
        let sentinel_after = vol.get_voxel(sentinel_key).unwrap();
        assert_eq!(sentinel_before.sdf, sentinel_after.sdf);
        assert_eq!(sentinel_before.weight, sentinel_after.weight);

        let after = vol.extract_mesh(2.0);
        let center_verts: Vec<_> = after
            .vertices
            .iter()
            .zip(&after.colors)
            .filter(|(v, _)| v[0] * v[0] + v[1] * v[1] <= 9.0)
            .collect();
        assert!(
            !center_verts.is_empty(),
            "marker hole at origin should now be bridged with surface vertices"
        );
        // A retained marker bridge follows the same edit mask as the scan.
        // It must survive on the part but not reappear after cropping it away.
        let extract = |support: &[[f32; 3]]| {
            let mask = vol.build_edit_mask(support, 1.6);
            vol.extract_mesh_opts(&ExtractOptions {
                min_weight: 2.,
                min_obs_frames: 1,
                min_component_faces: 0,
                edit_mask: Some(&mask),
                ..Default::default()
            })
        };
        assert!(
            extract(&after.vertices)
                .vertices
                .iter()
                .any(|v| v[0].abs() < 1. && v[1].abs() < 1.)
        );
        let cut: Vec<_> = after
            .vertices
            .iter()
            .copied()
            .filter(|v| v[0] >= 8.)
            .collect();
        let cropped = extract(&cut);
        assert!(!cropped.vertices.is_empty());
        assert!(
            cropped.vertices.iter().all(|v| v[0] >= 6.),
            "detached marker fill after cut"
        );
        assert_eq!(vol.extract_mesh(2.).vertices, after.vertices);
        for (v, c) in center_verts {
            assert!(
                v[2].abs() < 0.25,
                "filled vertex z={} should lie on z=0 plane",
                v[2]
            );
            assert_eq!(
                *c,
                [40, 120, 200],
                "filled color should match surrounding ring"
            );
        }
    }

    #[test]
    fn marker_normal_rejection_clears_synthetic_voxels_without_counter_drift() {
        let mut vol = TsdfVolume::new(1.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for ix in -16..=16 {
            for iy in -16..=16 {
                let x = ix as f64;
                let y = iy as f64;
                if x * x + y * y <= 6.0 * 6.0 {
                    continue;
                }
                pts.push([x, y, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        for _ in 0..2 {
            vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        }

        let marker = |normal| MarkerHole {
            center_mm: [0.0, 0.0, 0.0],
            normal,
            inner_diameter_mm: 6.0,
        };
        let filled = vol.fill_marker_holes(&[marker([0.0, 0.0, 1.0])], 2.0);
        assert!(filled > 0, "fixture must create synthetic marker fill");
        assert_eq!(
            vol.voxel_count,
            vol.chunks
                .values()
                .flat_map(|chunk| chunk.iter())
                .filter(|voxel| voxel.weight > 0.0)
                .count()
        );
        let real_before: Vec<_> = vol
            .chunks
            .iter()
            .flat_map(|(chunk_key, chunk)| {
                chunk.iter().enumerate().filter_map(move |(index, voxel)| {
                    (!voxel.synthetic && voxel.weight > 0.0).then_some((
                        *chunk_key,
                        index,
                        voxel.sdf.to_bits(),
                        voxel.weight.to_bits(),
                        voxel.residual_ema.to_bits(),
                        voxel.rgb.map(f32::to_bits),
                        voxel.last_seen,
                        voxel.obs_frames,
                        voxel.view_mask,
                    ))
                })
            })
            .collect();
        let mut before = Vec::new();
        vol.write_snapshot(&mut before).unwrap();
        TsdfVolume::read_snapshot(before.as_slice()).unwrap();

        assert_eq!(
            vol.fill_marker_holes(&[marker([0.0, 0.0, -1.0])], 2.0),
            0,
            "opposed normal hint must reject the plane and clear stale fill"
        );
        let real_after: Vec<_> = vol
            .chunks
            .iter()
            .flat_map(|(chunk_key, chunk)| {
                chunk.iter().enumerate().filter_map(move |(index, voxel)| {
                    (!voxel.synthetic && voxel.weight > 0.0).then_some((
                        *chunk_key,
                        index,
                        voxel.sdf.to_bits(),
                        voxel.weight.to_bits(),
                        voxel.residual_ema.to_bits(),
                        voxel.rgb.map(f32::to_bits),
                        voxel.last_seen,
                        voxel.obs_frames,
                        voxel.view_mask,
                    ))
                })
            })
            .collect();
        assert_eq!(
            real_after, real_before,
            "cleanup must not modify real voxels"
        );
        let positive = vol
            .chunks
            .values()
            .flat_map(|chunk| chunk.iter())
            .filter(|voxel| voxel.weight > 0.0)
            .count();
        assert_eq!(vol.voxel_count, positive);
        let mut after = Vec::new();
        vol.write_snapshot(&mut after).unwrap();
        TsdfVolume::read_snapshot(after.as_slice()).unwrap();

        // A second rejected evaluation has no synthetic slots left to remove, then a
        // fresh accepted fill may recreate them and be cleared again without drift.
        let count_after_clear = vol.voxel_count;
        assert_eq!(vol.fill_marker_holes(&[marker([0.0, 0.0, -1.0])], 2.0), 0);
        assert_eq!(vol.voxel_count, count_after_clear);
        assert!(vol.fill_marker_holes(&[marker([0.0, 0.0, 1.0])], 2.0) > 0);
        assert_eq!(vol.fill_marker_holes(&[marker([0.0, 0.0, -1.0])], 2.0), 0);
        assert_eq!(
            vol.voxel_count,
            vol.chunks
                .values()
                .flat_map(|chunk| chunk.iter())
                .filter(|voxel| voxel.weight > 0.0)
                .count()
        );
        let mut cycled = Vec::new();
        vol.write_snapshot(&mut cycled).unwrap();
        TsdfVolume::read_snapshot(cycled.as_slice()).unwrap();
    }

    #[test]
    fn fill_marker_holes_recovers_tilted_plane_and_ignores_floating_markers() {
        let mut vol = TsdfVolume::new(1.0);
        let n_true = normalize([0.3, -0.2, 1.0]);
        let (t1, t2) = tangent_basis(n_true);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for iu in -16..=16 {
            for iv in -16..=16 {
                let u = iu as f64;
                let v = iv as f64;
                if u * u + v * v <= 5.0 * 5.0 {
                    continue;
                }
                pts.push(add(scale(t1, u), scale(t2, v)));
                nrms.push(n_true);
            }
        }
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());

        // Floating marker far away in empty space must NOT create voxels
        let floating = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [200.0, 200.0, 200.0],
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert_eq!(floating, 0);

        // Tilted surface marker with an imprecise normal hint still bridges accurately
        let filled = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert!(filled > 50);
        let mesh = vol.extract_mesh(2.0);
        let near_origin: Vec<_> = mesh
            .vertices
            .iter()
            .filter(|v| v[0] * v[0] + v[1] * v[1] + v[2] * v[2] <= 9.0)
            .collect();
        assert!(!near_origin.is_empty());
        for v in near_origin {
            let plane_err = dot(n_true, [f64::from(v[0]), f64::from(v[1]), f64::from(v[2])]).abs();
            assert!(
                plane_err < 0.35,
                "tilted filled vertex {v:?} deviated by {plane_err} mm"
            );
        }
    }

    #[test]
    fn metric_noise_rejects_isolated_or_same_frame_but_accepts_supported_fine_hits() {
        let mut v = TsdfVolume::new(0.1);
        let hit = Voxel {
            weight: 1.,
            obs_frames: 1,
            last_seen: 7,
            ..Default::default()
        };
        v.set_metric_noise(true);
        assert!(!v.supported([0; 3], hit, 2., 2));
        for k in [[1, 0, 0], [0, 1, 0]] {
            v.insert_voxel(k, hit);
        }
        assert!(!v.supported([0; 3], hit, 2., 2));
        for k in [[1, 0, 0], [0, 1, 0]] {
            v.insert_voxel(
                k,
                Voxel {
                    last_seen: 8,
                    ..hit
                },
            );
        }
        assert!(v.supported([0; 3], hit, 2., 2));
        for k in [[1, 0, 0], [0, 1, 0]] {
            v.insert_voxel(
                k,
                Voxel {
                    last_seen: 8,
                    weight: 0.001,
                    ..hit
                },
            );
        }
        assert!(!v.supported([0; 3], hit, 2., 2));
        v.set_metric_noise(false);
        assert!(!v.supported([0; 3], hit, 2., 2));
    }

    #[test]
    fn metric_noise_area_not_triangle_count() {
        let mut mesh = TsdfMesh::default();
        mesh.vertices = vec![
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [2., 0., 0.],
            [2.01, 0., 0.],
            [2., 0.01, 0.],
        ];
        mesh.indices = vec![[0, 1, 2], [3, 4, 5]];
        mesh.filter_metric_islands();
        assert_eq!(mesh.indices.len(), 1);
    }

    #[test]
    fn prune_noise_voxels_evicts_stale_single_hit_but_keeps_recent_and_confirmed() {
        let mut vol = TsdfVolume::new(1.0);
        // Frame 1: outlier at (10, 0, 0) + real surface at (0, 0, 0)
        vol.integrate_samples(&[[10.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]]);
        // Frame 2: reinforce (0, 0, 0) so weight == 2.0
        vol.integrate_samples(&[[0.0, 0.0, 0.0, 0.0]]);
        // Frame 3: fresh single-hit voxel at (5, 0, 0)
        vol.integrate_samples(&[[5.0, 0.0, 0.0, 0.0]]);

        // Age of (10,0,0) is 2, age of (5,0,0) is 0, weight of (0,0,0) is 2.0
        let pruned = vol.prune_noise_voxels(2.0, 2);
        assert_eq!(pruned, 1);
        assert!(vol.get_voxel([10, 0, 0]).is_none());
        assert!(vol.get_voxel([0, 0, 0]).is_some());
        assert!(vol.get_voxel([5, 0, 0]).is_some());
    }

    #[test]
    fn projected_disc_expands_only_along_view_tangent() {
        let p = [[0.05; 3]];
        let n = [[0., 0., 1.]];
        let mut vol = TsdfVolume::new(0.1);
        let ray = [[0.8, 0., 0.6]];
        for bad in [&[][..], &[0.5], &[f32::NAN]] {
            assert!(vol.integrate_frame_elliptic(&p, &n, &ray, 3., &[0.4], bad).is_err());
            assert_eq!(vol.voxel_count(), 0);
        }
        vol.integrate_frame_elliptic(&p, &n, &ray, 3., &[0.4], &[0.24]).unwrap();
        assert!(vol.get_voxel([3, 0, 0]).is_some());
        assert!(vol.get_voxel([0, 3, 0]).is_none());
        assert!(vol.get_voxel([0, 2, 0]).is_some());
        assert!(vol.get_voxel([0, 0, 4]).is_none());
        assert!(vol.get_voxel([3, 2, 0]).is_none());
    }

    #[test]
    fn single_frame_multi_splat_is_rejected_by_distinct_frame_gate_and_small_islands_removed() {
        let mut vol = TsdfVolume::new(1.0);
        // Real 10x10 surface observed across 3 distinct frames
        let mut plane_pts = Vec::new();
        let mut plane_nrms = Vec::new();
        for x in -5..=5 {
            for y in -5..=5 {
                plane_pts.push([x as f64, y as f64, 0.0]);
                plane_nrms.push([0.0, 0.0, 1.0]);
            }
        }
        for _ in 0..3 {
            vol.integrate_points(&plane_pts, &plane_nrms, None, &Pose3::identity());
        }
        // Single-frame dense noise cluster at (60, 60, 60): 4 nearby points hit the same
        // voxels in ONE frame (weight >= 4.0, but obs_frames == 1).
        let burst = [
            [60.0, 60.0, 60.0],
            [60.2, 60.0, 60.0],
            [60.0, 60.2, 60.0],
            [60.2, 60.2, 60.0],
        ];
        let burst_n = [[0.0, 0.0, 1.0]; 4];
        vol.integrate_points(&burst, &burst_n, None, &Pose3::identity());

        // Tiny 1-point island observed across 3 distinct frames at (90, 90, 90)
        for _ in 0..3 {
            vol.integrate_points(
                &[[90.0, 90.0, 90.0]],
                &[[0.0, 0.0, 1.0]],
                None,
                &Pose3::identity(),
            );
        }

        let mesh = vol.extract_mesh_filtered(3.0, 3, 24);
        assert!(
            mesh.indices.len() >= 24,
            "expected real surface, got {} tris",
            mesh.indices.len()
        );
        // Both the single-frame multi-splat burst (60,60,60) and the tiny 3-frame island (90,90,90)
        // must be eliminated.
        assert!(
            mesh.vertices.iter().all(|v| v[0] < 20.0),
            "unexpected noise vertex in filtered mesh"
        );
    }

    #[test]
    fn dirty_chunk_extraction_matches_full_surface_across_boundaries() {
        let mut vol = TsdfVolume::new(1.0);
        // Span negative and positive coordinates across multiple CHUNK_SIZE=8 boundaries.
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for x in -10..=10 {
            for y in -10..=10 {
                pts.push([x as f64, y as f64, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        assert!(vol.has_dirty_chunks());

        let dirty = vol.take_dirty_chunks();
        assert!(!dirty.is_empty());
        assert!(!vol.has_dirty_chunks());

        let mut chunk_verts: Vec<[f32; 3]> = Vec::new();
        for c in dirty {
            let s = vol.extract_chunk_surface(c, 1.0, 1);
            chunk_verts.extend(s.vertices);
        }
        let full = vol.extract_mesh(1.0);
        assert_eq!(chunk_verts.len(), full.vertices.len());

        // Sort both vertex sets by bit representation to verify exact equality.
        let key = |p: &[f32; 3]| (p[0].to_bits(), p[1].to_bits(), p[2].to_bits());
        chunk_verts.sort_unstable_by_key(key);
        let mut full_verts = full.vertices;
        full_verts.sort_unstable_by_key(key);
        assert_eq!(chunk_verts, full_verts);
    }

    #[test]
    fn prune_marks_evicted_chunks_dirty() {
        let mut vol = TsdfVolume::new(1.0);
        vol.integrate_samples(&[[0.0, 0.0, 0.0, 0.1]]);
        let _ = vol.take_dirty_chunks();
        assert!(!vol.has_dirty_chunks());

        // Advance frame counter without touching (0, 0, 0)
        for _ in 0..3 {
            vol.integrate_samples(&[[40.0, 40.0, 40.0, 0.1]]);
        }
        let _ = vol.take_dirty_chunks();

        let pruned = vol.prune_noise_voxels(2.0, 2);
        assert_eq!(pruned, 1);
        let dirty = vol.take_dirty_chunks();
        assert!(dirty.contains(&[0, 0, 0]));
    }

    #[test]
    fn prune_preserves_surface_adjacent_voxels_while_evicting_floating_confetti() {
        let mut vol = TsdfVolume::new(1.0);
        // Frame 1: confirmed surface core (0,0,0), adjacent edge voxel (1,0,0), and floating confetti (25,0,0)
        vol.integrate_samples(&[
            [0.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [25.0, 0.0, 0.0, 0.0],
        ]);
        // Frame 2 & 3: reinforce only (0,0,0) so (1,0,0) and (25,0,0) become stale single-hit voxels
        vol.integrate_samples(&[[0.0, 0.0, 0.0, 0.0]]);
        vol.integrate_samples(&[[0.0, 0.0, 0.0, 0.0]]);

        let pruned = vol.prune_noise_voxels(2.0, 2);
        assert_eq!(
            pruned, 1,
            "only isolated floating confetti should be evicted"
        );
        assert!(vol.get_voxel([25, 0, 0]).is_none());
        assert!(vol.get_voxel([0, 0, 0]).is_some());
        assert!(
            vol.get_voxel([1, 0, 0]).is_some(),
            "surface-adjacent edge voxel must not be eroded by denoising"
        );
    }

    #[test]
    fn fill_marker_holes_dirty_updates_live_and_real_scans_override_synthetic() {
        // 36 bytes = 32-byte core (sdf/weight/residual/rgb/last_seen/obs_frames/synthetic)
        // + 4-byte view-direction mask. Pinned so accidental quality-field regressions
        // that bloat the hot-path integration memory surface in tests.
        assert_eq!(std::mem::size_of::<Voxel>(), 36);

        let mut vol = TsdfVolume::new(1.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for x in -14..=14 {
            for y in -14..=14 {
                let r = ((x * x + y * y) as f64).sqrt();
                if r >= 6.0 {
                    pts.push([x as f64, y as f64, 0.0]);
                    nrms.push([0.0, 0.0, 1.0]);
                }
            }
        }
        for _ in 0..2 {
            vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        }

        let marker = [MarkerHole {
            center_mm: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            inner_diameter_mm: 6.0,
        }];

        // Ring chunks are dirty, so incremental dirty fill bridges the hole immediately.
        let filled = vol.fill_marker_holes_dirty(&marker, 2.0);
        assert!(
            filled > 20,
            "expected live dirty marker hole fill, got {filled}"
        );
        let center_vox = vol
            .get_voxel([0, 0, 0])
            .expect("center voxel should be filled");
        assert!(center_vox.synthetic);
        assert_eq!(
            center_vox.obs_frames, 0,
            "fill is renderable but unmeasured"
        );

        // Drain dirty chunks; repeated dirty fill with no new scans is a no-op.
        let dirty = vol.take_dirty_chunks();
        assert!(dirty.contains(&[0, 0, 0]));
        assert_eq!(vol.fill_marker_holes_dirty(&marker, 2.0), 0);

        // Final reconstruction must not depend on a slightly older preview fit.
        let expected = vol.get_voxel([0, 0, 0]).unwrap().sdf;
        vol.voxel_mut([0, 0, 0]).sdf += 0.01;
        vol.fill_marker_holes(&marker, 2.0);
        assert_eq!(vol.get_voxel([0, 0, 0]).unwrap().sdf, expected);

        // A real observation at the center cleanly replaces the synthetic voxel (weight = 1.0, not blended).
        vol.integrate_colored_samples(&[[0.0, 0.0, 0.0, 0.25]], Some(&[[10, 20, 30]]));
        let replaced = vol.get_voxel([0, 0, 0]).unwrap();
        assert!(!replaced.synthetic);
        assert_eq!(replaced.weight, 1.0);
        assert_eq!(replaced.obs_frames, 1);
        assert!((replaced.sdf - 0.25).abs() < 1e-6);
    }

    #[test]
    fn fill_marker_holes_handles_angled_laser_view_ray_sdf() {
        let mut vol = TsdfVolume::new(1.0);
        // Simulate 7-line laser mode integrating a flat z=0 surface along a 58 deg viewing ray.
        // SDF gradient magnitude is 1 / cos(58 deg) ~= 1.89, which previously failed the 1.8 gate.
        let view_ray = normalize([0.848, 0.0, 0.530]);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for ix in -14..=14 {
            for iy in -14..=14 {
                let x = ix as f64;
                let y = iy as f64;
                if x * x + y * y <= 5.0 * 5.0 {
                    continue;
                }
                pts.push([x, y, 0.0]);
                nrms.push(view_ray);
            }
        }
        for _ in 0..2 {
            vol.integrate_points_world(&pts, &nrms, None, None, 2.5)
                .unwrap();
        }

        let filled = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert!(filled > 30, "expected angled laser hole fill, got {filled}");

        let mesh = vol.extract_mesh(2.0);
        let center_verts: Vec<_> = mesh
            .vertices
            .iter()
            .filter(|v| v[0] * v[0] + v[1] * v[1] <= 9.0)
            .collect();
        assert!(!center_verts.is_empty());
        for v in center_verts {
            assert!(
                v[2].abs() < 0.35,
                "angled laser filled vertex z={} should lie on z=0",
                v[2]
            );
        }
    }

    #[test]
    fn fill_marker_holes_rejects_one_sided_coverage_and_clears_stale_synthetic() {
        let mut vol = TsdfVolume::new(1.0);
        // Populate only one half-plane (x > 5.0): 4 adjacent sectors on one side, nothing on x < 0.
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for ix in 5..=14 {
            for iy in -14..=14 {
                pts.push([ix as f64, iy as f64, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        for _ in 0..2 {
            vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        }

        // Plant a stale synthetic voxel at a bogus perpendicular location near the marker.
        let stale_key = [0, 0, 3];
        vol.insert_voxel(
            stale_key,
            Voxel {
                sdf: 0.0,
                weight: 2.0,
                residual_ema: 0.0,
                rgb: [128.0; 3],
                last_seen: 1,
                obs_frames: 2,
                view_mask: 0,
                synthetic: true,
                reserved: 0,
            },
        );

        let filled = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert_eq!(filled, 0, "one-sided coverage must not hallucinate a plate");
        assert!(
            vol.get_voxel(stale_key).is_none(),
            "stale synthetic voxel must be cleared"
        );
    }

    #[test]
    fn fill_marker_holes_resists_adjacent_perpendicular_wall() {
        let mut vol = TsdfVolume::new(1.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        // Flat face z = 0 around origin with 5 mm hole, plus a perpendicular wall at x = 8.
        for ix in -12..=8 {
            for iy in -12..=12 {
                let x = ix as f64;
                let y = iy as f64;
                if x * x + y * y <= 5.0 * 5.0 {
                    continue;
                }
                pts.push([x, y, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        for iz in 1..=6 {
            for iy in -8..=8 {
                pts.push([8.0, iy as f64, iz as f64]);
                nrms.push([-1.0, 0.0, 0.0]);
            }
        }
        for _ in 0..2 {
            vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        }

        let filled = vol.fill_marker_holes(
            &[MarkerHole {
                center_mm: [0.0, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                inner_diameter_mm: 6.0,
            }],
            2.0,
        );
        assert!(filled > 30);
        let mesh = vol.extract_mesh(2.0);
        let center_verts: Vec<_> = mesh
            .vertices
            .iter()
            .filter(|v| v[0] * v[0] + v[1] * v[1] <= 9.0)
            .collect();
        assert!(!center_verts.is_empty());
        for v in center_verts {
            assert!(
                v[2].abs() < 0.35,
                "wall outlier tilted filled vertex to z={}",
                v[2]
            );
        }
    }
}
