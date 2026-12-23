//! Sparse Voxel-Hash TSDF volume fusion and Surface Nets triangle mesh extraction.

use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::sync::atomic::{AtomicUsize, Ordering};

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

type DualCell = ([i32; 3], [f32; 3], [f32; 3], [u8; 3], f32);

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

#[derive(Debug, Clone, Copy, Default)]
struct Voxel {
    sdf: f32,
    weight: f32,
    /// Exponential moving average of `|sdf_obs - sdf|` measuring surface consistency/accuracy.
    residual_ema: f32,
    rgb: [f32; 3],
    /// Integration frame counter when this voxel was last updated.
    last_seen: u32,
    /// Number of distinct integration frames that have observed this voxel.
    obs_frames: u16,
    /// True when populated by synthetic marker-hole bridging rather than a real scan observation.
    /// Fits cleanly in existing alignment padding (struct stays 32 bytes).
    synthetic: bool,
}

/// Extracted triangle mesh from a [`TsdfVolume`].
#[derive(Debug, Clone, Default)]
pub struct TsdfMesh {
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    /// Per-vertex scan quality/confidence in `0.0..=1.0` derived from voxel observation count
    /// and SDF consistency residual (0.0 = sparse/noisy light blue, 1.0 = dense & accurate orange).
    pub quality: Vec<f32>,
    pub indices: Vec<[u32; 3]>,
}

impl TsdfMesh {
    /// Remove disconnected triangle islands with fewer than `min_tris` triangles whenever
    /// at least one component meets the threshold (preserving early small preview frames).
    /// Also compacts vertex attributes to drop orphaned vertices.
    pub fn remove_small_components(&mut self, min_tris: usize) {
        let n_verts = self.vertices.len();
        if min_tris == 0 || n_verts == 0 || self.indices.is_empty() {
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
        let mut comp_tris = vec![0usize; n_verts];
        let mut has_large = false;
        for &[a, _, _] in &self.indices {
            if (a as usize) < n_verts {
                let r = find(&mut parent, a) as usize;
                comp_tris[r] += 1;
                if comp_tris[r] >= min_tris {
                    has_large = true;
                }
            }
        }
        if !has_large {
            return;
        }
        let mut remap = vec![u32::MAX; n_verts];
        let mut new_verts = Vec::with_capacity(n_verts);
        let mut new_norms = Vec::with_capacity(self.normals.len());
        let mut new_cols = Vec::with_capacity(self.colors.len());
        let mut new_qual = Vec::with_capacity(self.quality.len());
        let mut new_indices = Vec::with_capacity(self.indices.len());
        for &[a, b, c] in &self.indices {
            if (a as usize) >= n_verts || (b as usize) >= n_verts || (c as usize) >= n_verts {
                continue;
            }
            let r = find(&mut parent, a) as usize;
            if comp_tris[r] < min_tris {
                continue;
            }
            let mut tri = [0u32; 3];
            for (slot, old) in tri.iter_mut().zip([a, b, c]) {
                let oi = old as usize;
                if remap[oi] == u32::MAX {
                    let ni = new_verts.len() as u32;
                    remap[oi] = ni;
                    new_verts.push(self.vertices[oi]);
                    if oi < self.normals.len() {
                        new_norms.push(self.normals[oi]);
                    }
                    if oi < self.colors.len() {
                        new_cols.push(self.colors[oi]);
                    }
                    if oi < self.quality.len() {
                        new_qual.push(self.quality[oi]);
                    }
                }
                *slot = remap[oi];
            }
            new_indices.push(tri);
        }
        self.vertices = new_verts;
        self.normals = new_norms;
        self.colors = new_cols;
        self.quality = new_qual;
        self.indices = new_indices;
    }
}

/// Extracted surface vertices (without triangle indices) for a single `CHUNK_SIZE^3` TSDF chunk.
#[derive(Debug, Clone, Default)]
pub struct TsdfChunkSurface {
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub quality: Vec<f32>,
}

/// Sparse chunk-hashed Truncated Signed Distance Field for real-time 60 fps volumetric fusion.
#[derive(Clone)]
pub struct TsdfVolume {
    pub voxel_size_mm: f32,
    pub trunc_dist_mm: f32,
    frame_counter: u32,
    chunks: HashMap<[i32; 3], Box<[Voxel; CHUNK_VOXELS]>>,
    voxel_count: usize,
    dirty_chunks: HashSet<[i32; 3]>,
}

impl TsdfVolume {
    pub fn new(voxel_size_mm: f32) -> Self {
        let vs = voxel_size_mm.max(0.02);
        Self {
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
            .or_insert_with(|| Box::new([Voxel::default(); CHUNK_VOXELS]));
        let slot = &mut chunk[idx];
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
        let cx0 = (key[0] - 1) >> CHUNK_SHIFT;
        let cx1 = key[0] >> CHUNK_SHIFT;
        let cy0 = (key[1] - 1) >> CHUNK_SHIFT;
        let cy1 = key[1] >> CHUNK_SHIFT;
        let cz0 = (key[2] - 1) >> CHUNK_SHIFT;
        let cz1 = key[2] >> CHUNK_SHIFT;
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
        let is_confirmed = |v: Voxel| v.weight >= min_weight && v.obs_frames >= min_frames;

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
                chunk[idx] = Voxel::default();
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
                        if d_perp2 > r_tan2 {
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
        true
    }

    /// Directly integrate world-space oriented points without intermediate 125× sample buffers.
    pub fn integrate_points_world(
        &mut self,
        points: &[[f64; 3]],
        normals: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        truncation_voxels: f32,
    ) {
        self.frame_counter = self.frame_counter.wrapping_add(1);
        let frame_id = self.frame_counter;
        let vs = self.voxel_size_mm as f64;
        let inv_vs = 1.0 / vs;
        let trunc = (vs * f64::from(truncation_voxels.max(0.5))).max(vs * 0.5);
        let inv_trunc = 1.0 / trunc;
        let r_tan2 = (vs * 1.25) * (vs * 1.25);
        let band_steps = (trunc * inv_vs).ceil() as i32;

        for (idx, (pw, nw)) in points.iter().zip(normals.iter()).enumerate() {
            if !pw[0].is_finite()
                || !pw[1].is_finite()
                || !pw[2].is_finite()
                || !nw[0].is_finite()
                || !nw[1].is_finite()
                || !nw[2].is_finite()
            {
                continue;
            }
            let col = colors
                .and_then(|c| c.get(idx))
                .copied()
                .unwrap_or([200, 210, 220]);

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
                        if d_perp2 > r_tan2 {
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
                                self.extract_chunk_dual_cells(
                                    ck,
                                    min_weight,
                                    min_obs_frames,
                                    &mut local,
                                );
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
                self.extract_chunk_dual_cells(ck, min_weight, min_obs_frames, &mut local);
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
            indices: Vec::new(),
        };
        let mut cells: Vec<([i32; 3], u32)> = Vec::with_capacity(dual_cells.len());
        for (key, pos, nrm, col, quality) in dual_cells {
            let vid = mesh.vertices.len() as u32;
            cell_vertex.insert(key, vid);
            cells.push((key, vid));
            mesh.vertices.push(pos);
            mesh.normals.push(nrm);
            mesh.colors.push(col);
            mesh.quality.push(quality);
        }

        // 2. Emit two triangles for every sign-changing interior grid edge shared by 4 dual cells.
        let emit_slice = |slice: &[([i32; 3], u32)]| -> Vec<[u32; 3]> {
            let sample = |k: [i32; 3]| -> Option<Voxel> {
                self.get_voxel(k)
                    .filter(|v| v.weight >= min_weight && v.obs_frames >= min_obs_frames)
            };
            let mut out = Vec::with_capacity(slice.len() * 2);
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
                    if s0 < 0.0 {
                        out.push([v0, v1, v2]);
                        out.push([v0, v2, v3]);
                    } else {
                        out.push([v0, v2, v1]);
                        out.push([v0, v3, v2]);
                    }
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
                    if s0 < 0.0 {
                        out.push([v0, v1, v2]);
                        out.push([v0, v2, v3]);
                    } else {
                        out.push([v0, v2, v1]);
                        out.push([v0, v3, v2]);
                    }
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
                    if s0 < 0.0 {
                        out.push([v0, v1, v2]);
                        out.push([v0, v2, v3]);
                    } else {
                        out.push([v0, v2, v1]);
                        out.push([v0, v3, v2]);
                    }
                }
            }
            out
        };

        if cells.len() >= 1024 && workers > 1 {
            let chunk_len = cells.len().div_ceil(workers);
            let parts: Vec<Vec<[u32; 3]>> = std::thread::scope(|s| {
                let handles: Vec<_> = cells
                    .chunks(chunk_len)
                    .map(|slice| s.spawn(|| emit_slice(slice)))
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().unwrap_or_default())
                    .collect()
            });
            let total_tris: usize = parts.iter().map(Vec::len).sum();
            mesh.indices.reserve(total_tris);
            for part in parts {
                mesh.indices.extend(part);
            }
        } else {
            mesh.indices = emit_slice(&cells);
        }

        if min_component_tris > 0 {
            mesh.remove_small_components(min_component_tris);
        }
        mesh
    }

    fn extract_chunk_dual_cells(
        &self,
        chunk: [i32; 3],
        min_weight: f32,
        min_obs_frames: u16,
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
                        if v.weight < min_weight || v.obs_frames < min_obs_frames {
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
                    if let Some((pos, nrm, col, quality)) = extract_cell_vertex(
                        cell_key[0],
                        cell_key[1],
                        cell_key[2],
                        &corners,
                        vs,
                        self.trunc_dist_mm,
                    ) {
                        out.push((cell_key, pos, nrm, col, quality));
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
                        if v.weight < min_weight || v.obs_frames < min_obs_frames {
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
    /// unobserved (`weight < min_weight`) or previously synthetic voxels inside each marker
    /// footprint.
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
                                let vox = &mut chunk[yz_off | lx];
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
                                *vox = Voxel::default();
                                cleared_keys.push([ix, iy, iz]);
                            }
                        }
                    }
                }
            }
        }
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
            let sample_r_min = inner_r * 0.85;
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
            let min_frames = min_weight.ceil().clamp(1.0, f32::from(u16::MAX)) as u16;
            let fill_obs_frames = fill_weight.ceil().clamp(1.0, f32::from(u16::MAX)) as u16;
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
                        if existing.is_some_and(|v| {
                            !v.synthetic && v.weight >= min_weight && v.obs_frames >= min_frames
                        }) {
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
                        if existing.is_some_and(|v| {
                            v.synthetic
                                && (v.sdf - new_sdf).abs() < 0.02
                                && v.weight >= fill_weight
                                && v.obs_frames >= fill_obs_frames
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
                                obs_frames: fill_obs_frames,
                                synthetic: true,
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

    let avg_weight = corners.iter().map(|c| c.weight).sum::<f32>() / 8.0;
    let avg_residual = corners.iter().map(|c| c.residual_ema).sum::<f32>() / 8.0;
    let coverage = ((avg_weight - 1.0) / 11.0).clamp(0.0, 1.0);
    let residual_mm = avg_residual * trunc_dist_mm;
    let accuracy = (1.0 - residual_mm / 0.5).clamp(0.0, 1.0);
    let quality = (coverage * (0.30 + 0.70 * accuracy)).clamp(0.0, 1.0);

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
        assert_eq!(std::mem::size_of::<Voxel>(), 32);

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

        // Drain dirty chunks; repeated dirty fill with no new scans is a no-op.
        let dirty = vol.take_dirty_chunks();
        assert!(dirty.contains(&[0, 0, 0]));
        assert_eq!(vol.fill_marker_holes_dirty(&marker, 2.0), 0);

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
            vol.integrate_points_world(&pts, &nrms, None, 2.5);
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
                synthetic: true,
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
