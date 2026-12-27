//! Streaming, sparse two-level CPU TSDF. The offline adaptive estimator is unchanged.
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use super::adaptive_topology::{AdaptiveKey as Key, AdaptiveTopology};
use super::{HashMap, HashSet, TsdfMesh};
use crate::math::{dot, sub};
use crate::multiscan::fit_planar_patch;

type Vec3 = [f64; 3];
const MAX_KEY: f64 = 99_999_900.0;
const CACHE_PER_ROOT: usize = 192; // At least three full 4³ footprints.
const BINS: i32 = 4;

#[derive(Clone, Copy, Debug)]
pub struct LiveAdaptiveConfig {
    pub coarse_mm: f32,
    pub max_roots: usize,
    pub max_samples: usize,
    pub max_cached_points: usize,
    /// Maximum distinct spatial bins considered per frame, after binning.
    pub max_frame_points: usize,
}

impl Default for LiveAdaptiveConfig {
    fn default() -> Self {
        Self::for_volume_mib(0.5, 2048)
    }
}
impl LiveAdaptiveConfig {
    /// Estimated persistent-volume shares, not a hard process RSS limit.
    /// 1/8 for root metadata (384 B), 3/8 for samples (128 B),
    /// 1/16 for observations (512 B incl. bucket overhead). Leave headroom
    /// for the hash-table growth, frame scratch and surface extraction.
    pub fn for_volume_mib(coarse_mm: f32, mib: u32) -> Self {
        let bytes = u64::from(mib) * 1024 * 1024;
        let count = |n: u64| usize::try_from(n).unwrap_or(usize::MAX);
        Self {
            coarse_mm,
            max_roots: count(bytes / 8 / 384),
            max_samples: count(bytes * 3 / 8 / 128),
            max_cached_points: count(bytes / 16 / 512),
            max_frame_points: 24_000,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum LiveDirection {
    /// Proven geometric normal, oriented toward observed free space.
    GeometricNormal(Vec3),
    /// Unit ray from surface to sensor. Used for projective signing, never
    /// compared as if it were a geometric normal.
    TowardSensor(Vec3),
}

impl LiveDirection {
    fn axis(self) -> Vec3 {
        match self {
            Self::GeometricNormal(n) | Self::TowardSensor(n) => n,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LiveObservation {
    pub position_mm: Vec3,
    pub direction: LiveDirection,
    /// Calibrated per-observation standard uncertainty, if actually measured.
    /// Missing values use neutral weighting, not a substituted sigma.
    pub sigma_mm: Option<f64>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveFrameReport {
    /// Large coherent plane offset. Raw is preserved; do not integrate.
    pub suspect_shift_mm: Option<f64>,
    pub retained_points: usize,
    pub redundant_points: usize,
    pub replayed_updates: usize,
    pub sample_updates: usize,
    pub rejected_updates: usize,
    /// Root, sample or frame-bin admission hit its budget. Existing samples remain usable.
    pub capacity_limited: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveAdaptiveCounts {
    pub roots: usize,
    pub coarse_leaves: usize,
    pub fine_leaves: usize,
    pub samples: usize,
    pub cached_points: usize,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LiveSample {
    last_frame: u64,
    pub sdf_mm: f64,
    pub frames: u32,
    pub calibrated_frames: u32,
    weight: f64,
    second_moment: f64,
    fine_users: u8,
}

impl LiveSample {
    /// Empirical SDF spread, not a calibrated uncertainty of the surface.
    pub fn variance_mm2(self) -> Option<f64> {
        (self.frames > 1).then(|| (self.second_moment / self.weight).max(0.0))
    }

    pub fn weight(&self) -> f64 {
        self.weight
    }

    fn observe(
        &mut self,
        candidate: Contribution,
        h: f64,
        policy: Option<super::FusionWeighting>,
    ) -> bool {
        let sdf = candidate.sdf;
        let near = 1.0 / (1.0 + (sdf.abs() / (h * 0.25)).powi(4));
        let calibration = candidate
            .sigma
            .map_or(1.0, |s| (h * 0.25 / s).min(1.0).powi(2));
        // Huber influence in metric units. The gate is not a sensor sigma.
        let residual = (sdf - self.sdf_mm).abs();
        let gate = (0.10 * h).max(2. * candidate.sigma.unwrap_or_default());
        let robust = if self.frames >= 3 && residual > gate && sdf.abs() > self.sdf_mm.abs() {
            gate / residual
        } else {
            1.
        };
        let weight = if let Some(policy) = policy {
            policy.bounded_weight(
                candidate.sigma.expect("validated observation"),
                (self.frames > 0).then_some(residual),
            )
        } else {
            (near * calibration * robust).max(1e-12)
        };
        if weight <= f64::EPSILON {
            return false;
        }
        let total = self.weight + weight;
        let diff = sdf - self.sdf_mm;
        self.sdf_mm += diff * weight / total;
        self.second_moment += weight * diff * (sdf - self.sdf_mm);
        self.weight = total.min(if policy.is_some() { 128. } else { 64. });
        self.second_moment *= self.weight / total;
        self.frames = self.frames.saturating_add(1);
        if candidate.sigma.is_some() {
            self.calibrated_frames = self.calibrated_frames.saturating_add(1);
        }
        true
    }
}

#[derive(Default)]
struct Root {
    pinned: bool,
    refined: bool,
    frames: u32,
    sigma: Option<f64>,
    complexity: f32,
    reason: &'static str,
    flat_frames: u32,
    flat_views: u32,
    detail_frames: u8,
    footprint: u64,
    boundary_frames: u8,
    stripe_probe: u8,
    flat_refresh: u8,
    plane: Option<(Vec3, Vec3)>,
}

#[derive(Clone, Copy)]
struct Contribution {
    distance2: f64,
    sdf: f64,
    sigma: Option<f64>,
}

impl Contribution {
    fn rank(self) -> (f64, f64, f64) {
        // Missing calibration is not preferable to a calibrated measurement
        // when an otherwise equivalent sample is available.
        (
            self.distance2,
            self.sigma.unwrap_or(f64::INFINITY),
            self.sdf,
        )
    }
}

#[derive(Clone, Copy)]
struct SupportedObservation {
    original: LiveObservation,
    patch_normal: Option<Vec3>,
}

#[derive(Debug, Clone, Copy)]
pub struct LiveCellDiagnostic {
    pub center_mm: [f32; 3],
    pub voxel_mm: f32,
    pub complexity: f32,
    pub sigma_mm: Option<f32>,
    pub frames: u32,
    pub reason: &'static str,
}

#[derive(Default)]
struct PreviewCache {
    threshold: u32,
    changed: HashSet<Key>,
    points: BTreeMap<Key, Vec<([f32; 3], [f32; 3])>>,
}

pub struct LiveAdaptiveTsdf {
    policy: Option<super::FusionWeighting>,
    metric_noise: bool,
    preview: PreviewCache,
    cfg: LiveAdaptiveConfig,
    frame_point_limit: usize,
    h: f64,
    roots: BTreeMap<Key, Root>,
    samples: HashMap<Key, LiveSample>,
    cache: HashMap<Key, VecDeque<(u64, SupportedObservation)>>,
    oldest: BTreeSet<(u64, Key)>,
    cached_points: usize,
    refined_roots: usize,
    fine_halo: HashMap<Key, u8>,
    last_frame: Option<u64>,
}

impl LiveAdaptiveTsdf {
    /// Opt-in calibrated stream. No mixing with projective or unknown-sigma observations.
    pub fn calibrated(
        cfg: LiveAdaptiveConfig,
        policy: super::FusionWeighting,
    ) -> Result<Self, &'static str> {
        let mut field = Self::new(cfg)?;
        if policy.mode == super::WeightingMode::Uniform {
            return Err("robust policy required");
        }
        super::TsdfVolume::new(cfg.coarse_mm)
            .validate_world_integration(&[], &[], None, None, None, 2.5, &policy)
            .map_err(|_| "invalid calibrated policy")?;
        field.policy = Some(policy);
        Ok(field)
    }
    pub fn metric_noise_enabled(&self) -> bool {
        self.metric_noise
    }
    pub fn new(cfg: LiveAdaptiveConfig) -> Result<Self, &'static str> {
        let paused = cfg.max_roots == 0 && cfg.max_samples == 0 && cfg.max_cached_points == 0;
        if !cfg.coarse_mm.is_finite()
            || !(0.04..=2.0).contains(&cfg.coarse_mm)
            || (!paused && (cfg.max_roots == 0 || cfg.max_samples < 27))
            || cfg.max_frame_points == 0
        {
            return Err("invalid live adaptive TSDF spacing or budget");
        }
        Ok(Self {
            policy: None,
            metric_noise: false,
            frame_point_limit: cfg.max_frame_points,
            cfg: LiveAdaptiveConfig {
                max_frame_points: if paused { 0 } else { cfg.max_frame_points },
                ..cfg
            },
            h: f64::from(cfg.coarse_mm),
            roots: BTreeMap::new(),
            preview: PreviewCache::default(),
            samples: HashMap::default(),
            cache: HashMap::default(),
            oldest: BTreeSet::new(),
            cached_points: 0,
            refined_roots: 0,
            fine_halo: HashMap::default(),
            last_frame: None,
        })
    }

    /// Adjust admission only. Do not evict history, rebuild maps or reserve space.
    /// A zero frame-bin limit pauses even updates to already resident geometry.
    pub fn update_budget(&mut self, mib: u32) {
        let target = LiveAdaptiveConfig::for_volume_mib(self.cfg.coarse_mm, mib);
        self.cfg.max_roots = target.max_roots.max(self.roots.len());
        self.cfg.max_samples = target.max_samples.max(self.samples.len());
        self.cfg.max_cached_points = target.max_cached_points.max(self.cached_points);
        self.cfg.max_frame_points = if mib == 0 { 0 } else { self.frame_point_limit };
    }

    /// Bounded spatial sample of leaves. Evidence pertains to the owning root.
    pub fn diagnostics(&self, limit: usize) -> Vec<LiveCellDiagnostic> {
        let total = self.roots.len() + 7 * self.refined_roots;
        let stride = total.div_ceil(limit.max(1)).max(1);
        self.roots
            .iter()
            .flat_map(|(&k, r)| {
                let voxel_mm = self.cfg.coarse_mm / if r.refined { 2. } else { 1. };
                (0..if r.refined { 8 } else { 1 }).map(move |i: usize| LiveCellDiagnostic {
                    center_mm: std::array::from_fn(|a| {
                        k[a] as f32 * self.cfg.coarse_mm + (((i >> a) & 1) as f32 + 0.5) * voxel_mm
                    }),
                    voxel_mm,
                    complexity: r.complexity,
                    sigma_mm: r.sigma.map(|v| v as f32),
                    frames: r.frames,
                    reason: if r.reason.is_empty() {
                        "uncertain / base"
                    } else {
                        r.reason
                    },
                })
            })
            .step_by(stride)
            .take(limit)
            .collect()
    }

    pub fn counts(&self) -> LiveAdaptiveCounts {
        LiveAdaptiveCounts {
            roots: self.roots.len(),
            coarse_leaves: self.roots.len() - self.refined_roots,
            fine_leaves: self.refined_roots * 8,
            samples: self.samples.len(),
            cached_points: self.cached_points,
        }
    }

    pub fn coarse_mm(&self) -> f32 {
        self.cfg.coarse_mm
    }

    pub fn root_is_refined(&self, key: Key) -> Option<bool> {
        self.roots.get(&key).map(|r| r.refined)
    }

    pub fn set_metric_noise(&mut self, active: bool) {
        if self.metric_noise != active {
            self.metric_noise = active;
            self.preview = PreviewCache::default();
        }
    }

    fn visible(&self, key: Key, s: &LiveSample, n: u32) -> bool {
        if s.frames >= n {
            return true;
        }
        if !self.metric_noise || n != 2 || s.frames != 1 {
            return false;
        }
        let stride = if s.fine_users > 0 { 1 } else { 2 };
        super::metric_noise::plausible(
            key,
            self.h * 0.25 * f64::from(stride),
            stride,
            s.sdf_mm,
            s.last_frame,
            |k| self.sample(k).map(|p| (p.sdf_mm, p.last_frame, p.frames)),
        )
    }

    /// Metric stats for a canonical quarter-coarse lattice coordinate.
    pub fn sample(&self, key: Key) -> Option<LiveSample> {
        self.samples.get(&key).copied().filter(|s| s.frames != 0)
    }

    /// Display only: one triangle centroid per supported leaf. Neither this
    /// point cloud nor its cache participates in fusion or final extraction.
    pub fn preview(&mut self, min_frames: u32) -> (TsdfMesh, usize) {
        let threshold = min_frames.max(1);
        let mut touched = HashSet::default();
        if self.preview.threshold != threshold {
            self.preview.threshold = threshold;
            touched.extend(self.roots.keys().copied());
        } else {
            // A splat reaches at most h; shared endpoints at exactly h
            // can also touch the cell just beyond the immediate neighbors.
            for &key in &self.preview.changed {
                touched.extend(neighbors(key));
            }
        }
        self.preview.changed.clear();
        let mut updated = 0;
        for k in touched {
            let Some(root) = self.roots.get(&k) else {
                continue;
            };
            updated += 1;
            let mut points = self.preview.points.remove(&k).unwrap_or_default();
            points.clear();
            AdaptiveTopology::preview_root(
                k,
                root.refined,
                self.h,
                |key| self.roots.get(&key).is_some_and(|r| r.refined),
                |key| {
                    self.samples
                        .get(&key)
                        .filter(|s| self.visible(key, s, threshold))
                        .map(|s| s.sdf_mm)
                },
                |p, n| points.push((p, n)),
            );
            if !points.is_empty() {
                self.preview.points.insert(k, points);
            }
        }
        let mut mesh = TsdfMesh::default();
        for &(p, n) in self.preview.points.values().flatten() {
            mesh.vertices.push(p);
            mesh.normals.push(n);
        }
        (mesh, updated)
    }

    pub fn extract(&self, min_frames: u32) -> TsdfMesh {
        let leaves: Vec<_> = self.roots.iter().map(|(&k, r)| (k, r.refined)).collect();
        // Logical stencil vertices are not persistent samples. Only
        // observations in the finite support band consume sample slots.
        AdaptiveTopology::extract_supported(
            &leaves,
            self.h,
            |key| {
                self.sample(key)
                    .filter(|s| self.visible(key, s, min_frames.max(1)))
                    .map(|s| s.sdf_mm)
            },
            |key| {
                let s = self.samples[&key];
                (
                    s.weight as f32,
                    s.frames,
                    s.variance_mm2().unwrap_or_default().sqrt() as f32,
                )
            },
        )
    }

    /// A frame supplies at most one original observation to each canonical sample.
    /// Input is owned by the caller; this filtering is not a raw recorder operation.
    pub fn integrate_frame(
        &mut self,
        frame: u64,
        observations: impl IntoIterator<Item = LiveObservation>,
    ) -> Result<LiveFrameReport, &'static str> {
        self.integrate_controlled(frame, observations, true, false)
    }

    /// Detail applies to this frame's admitted surface hits, never the entire volume.
    pub fn integrate_controlled(
        &mut self,
        frame: u64,
        observations: impl IntoIterator<Item = LiveObservation>,
        automatic: bool,
        manual_detail: bool,
    ) -> Result<LiveFrameReport, &'static str> {
        if self.last_frame.is_some_and(|last| frame <= last) {
            return Err("duplicate or out-of-order live adaptive frame");
        }
        let mut report = LiveFrameReport::default();
        let mut bins: HashMap<Key, (f64, LiveObservation)> = HashMap::default();
        let step = self.h / f64::from(BINS);
        for p in observations {
            if self.policy.is_some()
                && (p.sigma_mm.is_none()
                    || !matches!(p.direction, LiveDirection::GeometricNormal(_)))
            {
                return Err("calibrated fusion requires measured surface normal and sigma");
            }
            let axis = p.direction.axis();
            if !p
                .position_mm
                .iter()
                .all(|v| v.is_finite() && v.abs() <= self.h * MAX_KEY)
                || !axis.iter().all(|v| v.is_finite())
                || (dot(axis, axis) - 1.0).abs() > 0.001
                || p.sigma_mm.is_some_and(|s| !s.is_finite() || s <= 0.0)
            {
                return Err(
                    "invalid live adaptive position, projection direction or calibrated sigma",
                );
            }
            // The marcher classifies zero as nonnegative. At an exact root
            // face allocate the negative side of the dominant projection,
            // without moving the observation or padding the entire volume.
            let mut bin = p.position_mm.map(|v| (v / step).floor() as i32);
            let a = (0..3)
                .max_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
                .unwrap();
            if axis[a] > 0. && bin[a] % BINS == 0 && p.position_mm[a] == f64::from(bin[a]) * step {
                bin[a] -= 1;
            }
            let delta = sub(p.position_mm, bin.map(|v| (f64::from(v) + 0.5) * step));
            let rank = dot(delta, delta);
            if let Some(selected) = bins.get_mut(&bin) {
                if rank < selected.0 {
                    *selected = (rank, p);
                }
            } else if bins.len() < self.cfg.max_frame_points {
                bins.insert(bin, (rank, p));
            } else {
                report.capacity_limited = true;
            }
        }
        let mut bins: Vec<_> = bins.into_iter().collect();
        bins.sort_unstable_by_key(|&(key, _)| key);
        let mut groups: BTreeMap<Key, Vec<LiveObservation>> = BTreeMap::new();
        for (k, (_, p)) in bins {
            groups
                .entry(k.map(|v| v.div_euclid(BINS)))
                .or_default()
                .push(p);
        }

        if let Some(shift) = self.coherent_shift(&groups) {
            report.suspect_shift_mm = Some(shift);
            self.last_frame = Some(frame);
            return Ok(report);
        }
        // Allocate topology only where a measured surface falls. Padding a
        // stripe by a whole root in all directions permanently consumed the
        // budget needed by later stripes. Splat support may still cross into
        // neighboring observed roots through their shared canonical samples.
        // BTreeMap order allows binary search during capacity eviction.
        let group_keys: Vec<Key> = groups.keys().copied().collect();
        groups.retain(|&key, _| {
            let admitted = self.admit_root(key, &group_keys);
            report.capacity_limited |= !admitted;
            admitted
        });

        if self.preview.threshold != 0 {
            self.preview.changed.extend(groups.keys().copied());
        }
        let mut flat = HashSet::default();
        let mut patch_normals = HashMap::default();
        let mut replay_keys = Vec::new();
        for (&key, points) in &groups {
            let root = self.roots.get_mut(&key).unwrap();
            root.frames = root.frames.saturating_add(1);
            root.sigma = points.iter().filter_map(|p| p.sigma_mm).reduce(f64::max);
            let (detail, patch_normal) = classify(root, points, self.h);
            if let Some(normal) = patch_normal {
                patch_normals.insert(key, normal);
            }
            if !root.refined {
                root.reason = if detail {
                    "candidate"
                } else if root.flat_views.count_ones() >= 2 && root.flat_frames >= 6 {
                    "multi-view plane"
                } else {
                    "uncertain / base"
                };
            }
        }
        // Second scale: compare spatially connected patches only. Normals
        // come from position support, never from camera directions.
        for (&key, points) in &groups {
            let root = self.roots.get_mut(&key).unwrap();
            let patch_normal = patch_normals.get(&key).copied();
            let boundary = patch_normal.is_some_and(|n| {
                (0..3).any(|axis| {
                    [-1, 1].into_iter().any(|sign| {
                        let mut k = key;
                        k[axis] += sign;
                        patch_normals.get(&k).is_some_and(|&m| {
                            let cos = dot(n, m).abs();
                            let offset =
                                dot(n, sub(groups[&k][0].position_mm, points[0].position_mm)).abs();
                            cos < 0.94 || (cos > 0.995 && offset > 0.13 * self.h)
                        })
                    })
                })
            });
            root.boundary_frames = if boundary {
                root.boundary_frames.saturating_add(1)
            } else {
                0
            };
            if boundary {
                root.flat_frames = 0;
                root.flat_views = 0;
                root.complexity = 1.;
            }
            let detail = root.detail_frames > 0 || boundary;
            // Even a curved single stripe may fit its acquisition plane;
            // only repeated coverage can distinguish it from a flat surface.
            let repeated_stripe_detail = if !detail
                && root.plane.is_none()
                && points.len() <= 5
                && points
                    .iter()
                    .all(|p| p.sigma_mm.is_none_or(|s| s <= self.h * 0.25))
            {
                root.stripe_probe = (root.stripe_probe + 1) % 4;
                root.stripe_probe == 0
                    && self
                        .cache
                        .get(&key)
                        .is_some_and(|past| stripe_detail(past, points, frame, self.h))
            } else {
                false
            };
            let confirmed =
                root.detail_frames >= 2 || root.boundary_frames >= 3 || repeated_stripe_detail;
            if manual_detail {
                if root.refined || self.promote(key, &mut replay_keys) {
                    let root = self.roots.get_mut(&key).unwrap();
                    root.pinned = true;
                    root.reason = "manual detail";
                } else {
                    report.capacity_limited = true;
                    self.roots.get_mut(&key).unwrap().reason = "detail budget exhausted";
                }
                continue;
            }
            if root.refined {
                if !root.pinned
                    && root.flat_frames >= 12
                    && root.flat_views.count_ones() >= 2
                    && patch_normal.is_some()
                    && !confirmed
                {
                    self.demote(key);
                } else {
                    continue;
                }
            } else if automatic && confirmed {
                root.reason = if boundary {
                    "adjacent patches"
                } else if repeated_stripe_detail {
                    "stripe revisits"
                } else {
                    "repeated detail"
                };
                if self.promote(key, &mut replay_keys) {
                    continue;
                }
                report.capacity_limited = true;
            }
            let root = self.roots.get_mut(&key).unwrap();
            if !detail
                && root.flat_frames >= 6
                && root.flat_views.count_ones() >= 2
                && consistent_center_sample(&self.samples, key, points, patch_normal, self.h)
            {
                root.flat_refresh = (root.flat_refresh + 1) % 4;
                if root.flat_refresh != 0 {
                    flat.insert(key);
                }
            }
        }
        for key in replay_keys {
            if self.samples.contains_key(&key) {
                report.replayed_updates += self.replay(key);
            }
        }

        let mut matching: HashMap<Key, Contribution> = HashMap::default();
        for (home, points) in groups {
            let skip = flat.contains(&home);
            let nearby_fine = self.fine_halo.contains_key(&home);
            let patch_normal = patch_normals.get(&home).copied();
            // Dense planar evidence is reproducible from three recent
            // footprints. Keep long, interleaved sparse sweeps separately.
            if patch_normal.is_some()
                && points.len() >= 6
                && let Some(list) = self.cache.get_mut(&home)
            {
                // Only fits with >= 6 points have a patch normal. At most three
                // such frames are cached, each in one contiguous run, even
                // after FIFO eviction has shortened the first run.
                let mut last = None;
                let expired = list
                    .iter()
                    .rev()
                    .filter(|(id, p)| p.patch_normal.is_some() && last.replace(*id) != Some(*id))
                    .nth(2)
                    .map(|&(id, _)| id);
                if let Some(id) = expired {
                    let start = list.partition_point(|p| p.0 < id);
                    let end = list.partition_point(|p| p.0 <= id);
                    list.drain(start..end);
                    self.cached_points -= end - start;
                    if start == 0 {
                        self.oldest.remove(&(id, home));
                        self.oldest.insert((list[0].0, home));
                    }
                }
            }
            for p in points {
                let supported = SupportedObservation {
                    original: p,
                    patch_normal,
                };
                report.retained_points += 1;
                let mut updated = false;
                // Canonical coarse samples live on the half-coarse lattice. Fine
                // additions live on a quarter lattice but exist only in fine roots.

                if !skip || nearby_fine {
                    let stride = if nearby_fine { 1 } else { 2 };
                    for q in grid_box(
                        p.position_mm,
                        self.h * 0.25 * f64::from(stride),
                        self.h,
                        true,
                    ) {
                        let key = q.map(|v| v * stride);
                        if let Some(candidate) = splat(supported, position(key, self.h), self.h) {
                            // Fine-only coordinates must already be owned by a
                            // promoted root. Coarse nodes are allocated on first hit.
                            if skip || (nearby_fine && key.iter().any(|x| x % 2 != 0)) {
                                if !self.samples.get(&key).is_some_and(|s| s.fine_users > 0) {
                                    continue;
                                }
                            }
                            if self.preview.threshold != 0
                                && (0..3).any(|a| {
                                    let d = key[a] - home[a] * 4;
                                    d <= -4 || d >= 8
                                })
                            {
                                self.preview.changed.extend(owners(key));
                            }
                            let selected = matching.entry(key).or_insert(candidate);
                            if candidate.rank() < selected.rank() {
                                *selected = candidate;
                            }
                            updated = true;
                        }
                    }
                }
                if skip && !updated {
                    report.redundant_points += 1;
                }
                self.remember(home, frame, supported);
            }
        }
        for (key, c) in matching {
            if let Some(sample) = self.samples.get_mut(&key) {
                if !sample.observe(c, self.h, self.policy) {
                    report.rejected_updates += 1;
                    continue;
                }
                sample.last_frame = frame;
            } else {
                // A shared face, edge or corner belongs to any incident root.
                if !owners(key).any(|k| self.roots.contains_key(&k)) {
                    continue;
                }
                if self.samples.len() >= self.cfg.max_samples {
                    report.capacity_limited = true;
                    continue;
                }
                let mut sample = LiveSample::default();
                if !sample.observe(c, self.h, self.policy) {
                    report.rejected_updates += 1;
                    continue;
                }
                sample.last_frame = frame;
                self.samples.insert(key, sample);
            }
            report.sample_updates += 1;
        }
        self.last_frame = Some(frame);
        Ok(report)
    }

    /// Registration guard, not a pose correction. Require a wide consensus
    /// among previously stable patches, not the residual of one new feature.
    fn coherent_shift(&self, groups: &BTreeMap<Key, Vec<LiveObservation>>) -> Option<f64> {
        if groups.len() < 12 || self.roots.len() < 12 {
            return None;
        }
        let mut offsets = Vec::new();
        for (k, points) in groups {
            if points.len() < 6 {
                continue;
            }
            let Some(r) = self.roots.get(k).filter(|r| r.flat_frames >= 4) else {
                continue;
            };
            let Some((origin, n)) = r.plane else { continue };
            let facing = dot(n, points[0].direction.axis());
            if facing.abs() < 0.5 {
                continue;
            }
            let delta = |p: &LiveObservation| dot(sub(p.position_mm, origin), n) * facing.signum();
            let first = delta(&points[0]);
            if first.abs() < 0.12 * self.h {
                continue;
            }
            if points.iter().all(|p| {
                (delta(p) - first).abs() <= 0.06 * self.h
                    && p.sigma_mm.is_none_or(|s| s * 3. < first.abs())
            }) {
                offsets.push(first);
            }
        }
        if offsets.len() < 12 || offsets.len() * 5 < groups.len() * 4 {
            return None;
        }
        offsets.sort_unstable_by(f64::total_cmp);
        let median = offsets[offsets.len() / 2];
        let agree = offsets
            .iter()
            .filter(|v| (**v - median).abs() <= 0.06 * self.h)
            .count();
        (agree >= 12 && agree * 5 >= groups.len() * 4).then_some(median)
    }

    fn admit_root(&mut self, root: Key, exclude: &[Key]) -> bool {
        if self.roots.contains_key(&root) {
            return true;
        }
        if self.samples.len() >= self.cfg.max_samples {
            return false;
        }
        if self.roots.len() == self.cfg.max_roots && !self.evict_one_root(exclude) {
            return false;
        }
        self.roots.insert(root, Root::default());
        true
    }

    /// Recycle budget by dropping the least valuable unpinned root: coarse
    /// never-refined cells with the fewest observations first — isolated noise
    /// (table floor, wrap artifacts) dies before object detail. Roots observed
    /// in the current frame are never evicted.
    fn evict_one_root(&mut self, exclude: &[Key]) -> bool {
        let candidate = self
            .roots
            .iter()
            .filter(|(k, r)| !r.pinned && exclude.binary_search(k).is_err())
            .min_by_key(|(k, r)| (u8::from(r.refined), r.frames, **k))
            .map(|(k, _)| *k);
        let Some(key) = candidate else {
            return false;
        };
        self.drop_root(key);
        true
    }

    /// Remove a root, its unshared samples, cached observations and refinement halo.
    fn drop_root(&mut self, key: Key) {
        let Some(root) = self.roots.get(&key) else {
            return;
        };
        // Only a promoted root owns fine references. Release *all* its references
        // through the normal demotion path, including shared coarse corners.
        if root.refined {
            self.demote(key);
        }
        self.roots.remove(&key);
        // Splats can cross root boundaries, but allocation requires an incident
        // owner. Only this root's coarse stencil can lose its last owner here.
        for k in root_samples(key, false) {
            if self.samples.get(&k).is_some_and(|s| s.fine_users == 0)
                && !owners(k).any(|owner| self.roots.contains_key(&owner))
            {
                self.samples.remove(&k);
            }
        }
        if let Some(list) = self.cache.remove(&key) {
            self.cached_points = self.cached_points.saturating_sub(list.len());
            if let Some((first_frame, _)) = list.front() {
                self.oldest.remove(&(*first_frame, key));
            }
        }
        // Drop the evicted root's cached preview surface so it cannot linger as
        // a stale ghost in the live mesh.
        self.preview.points.remove(&key);
        if self.preview.threshold != 0 {
            self.preview.changed.insert(key); // rebuild surviving neighbours at the seam
        }
    }

    fn promote(&mut self, root: Key, replay: &mut Vec<Key>) -> bool {
        let keys = root_samples(root, true);
        let extra = keys
            .iter()
            .filter(|k| !self.samples.contains_key(*k))
            .count();
        if extra > self.cfg.max_samples - self.samples.len() {
            return false;
        }
        for key in keys {
            if !self.samples.contains_key(&key) {
                replay.push(key);
            }
            self.samples.entry(key).or_default().fine_users += 1;
        }
        self.roots.get_mut(&root).unwrap().refined = true;
        self.refined_roots += 1;
        for k in neighbors(root) {
            *self.fine_halo.entry(k).or_default() += 1;
        }
        true
    }

    fn demote(&mut self, key: Key) {
        let root = self.roots.get_mut(&key).unwrap();
        root.refined = false;
        root.reason = "multi-view plane";
        self.refined_roots -= 1;
        for k in neighbors(key) {
            let n = self.fine_halo.get_mut(&k).unwrap();
            *n -= 1;
            if *n == 0 {
                self.fine_halo.remove(&k);
            }
        }
        for k in root_samples(key, true) {
            let s = self.samples.get_mut(&k).unwrap();
            s.fine_users -= 1;
            if s.fine_users == 0 && (s.frames == 0 || k.iter().any(|v| v % 2 != 0)) {
                self.samples.remove(&k);
            }
        }
    }

    fn replay(&mut self, key: Key) -> usize {
        let target = position(key, self.h);
        let mut matching: BTreeMap<u64, Contribution> = BTreeMap::new();
        for bucket in grid_box(target, self.h, self.h, false) {
            let Some(points) = self.cache.get(&bucket) else {
                continue;
            };
            for &(frame, p) in points {
                if let Some(c) = splat(p, target, self.h) {
                    let selected = matching.entry(frame).or_insert(c);
                    if c.rank() < selected.rank() {
                        *selected = c;
                    }
                }
            }
        }
        let sample = self.samples.get_mut(&key).unwrap();
        let mut n = 0;
        for (frame, c) in matching {
            if !sample.observe(c, self.h, self.policy) {
                continue;
            }
            n += 1;
            sample.last_frame = frame;
        }
        n
    }

    fn remember(&mut self, root: Key, frame: u64, p: SupportedObservation) {
        if self.cfg.max_cached_points == 0 {
            return;
        }
        if self
            .cache
            .get(&root)
            .is_some_and(|v| v.len() >= CACHE_PER_ROOT)
        {
            self.evict(root);
        }
        if self.cached_points == self.cfg.max_cached_points {
            let (_, key) = *self.oldest.first().unwrap();
            self.evict(key);
        }
        let list = self.cache.entry(root).or_default();
        if list.is_empty() {
            self.oldest.insert((frame, root));
        }
        list.push_back((frame, p));
        self.cached_points += 1;
    }

    fn evict(&mut self, root: Key) {
        let list = self.cache.get_mut(&root).unwrap();
        let (old_frame, _) = list.pop_front().unwrap();
        self.cached_points -= 1;
        if list.front().is_some_and(|(next, _)| *next == old_frame) {
            return;
        }
        self.oldest.remove(&(old_frame, root));
        if let Some((frame, _)) = list.front() {
            self.oldest.insert((*frame, root));
        } else {
            self.cache.remove(&root);
        }
    }
}

/// The even coordinates cover every coarse face/edge/center. Fine fan
/// centers have two odd coordinates, and fine cell centers three. One-odd
/// locations are not used by the conforming complex.
fn root_samples(root: Key, fine: bool) -> Vec<Key> {
    let mut keys = Vec::with_capacity(if fine { 83 } else { 27 });
    for z in 0i32..=4 {
        for y in 0i32..=4 {
            for x in 0i32..=4 {
                let d = [x, y, z];
                let odd = d.into_iter().filter(|v| v % 2 != 0).count();
                if odd == 0 || (fine && odd >= 2) {
                    keys.push(std::array::from_fn(|i| root[i] * 4 + d[i]));
                }
            }
        }
    }
    keys
}

fn grid_box(p: Vec3, spacing: f64, radius: f64, samples: bool) -> impl Iterator<Item = Key> {
    let lo = p.map(|x| {
        let n = (x - radius) / spacing;
        if samples {
            n.ceil() as i32
        } else {
            n.floor() as i32
        }
    });
    let hi = p.map(|x| ((x + radius) / spacing).floor() as i32);
    (lo[2]..=hi[2]).flat_map(move |z| {
        (lo[1]..=hi[1]).flat_map(move |y| (lo[0]..=hi[0]).map(move |x| [x, y, z]))
    })
}

fn neighbors([x, y, z]: Key) -> impl Iterator<Item = Key> {
    (x - 1..=x + 1).flat_map(move |a| {
        (y - 1..=y + 1).flat_map(move |b| (z - 1..=z + 1).map(move |c| [a, b, c]))
    })
}
fn owners(key: Key) -> impl Iterator<Item = Key> {
    let [x, y, z] = key.map(|i| (i - 1).div_euclid(4)..=i.div_euclid(4));
    x.flat_map(move |a| {
        let z = z.clone();
        y.clone()
            .flat_map(move |b| z.clone().map(move |c| [a, b, c]))
    })
}
fn position(key: Key, h: f64) -> Vec3 {
    key.map(|v| f64::from(v) * h * 0.25)
}

fn splat(observation: SupportedObservation, where_mm: Vec3, h: f64) -> Option<Contribution> {
    let p = observation.original;
    let axis = match (p.direction, observation.patch_normal) {
        (LiveDirection::TowardSensor(ray), Some(normal)) => {
            // Orient independent positional evidence by the observed free-space
            // direction. A grazing ray cannot establish a reliable side.
            let facing = dot(ray, normal);
            if facing.abs() >= 0.25 {
                normal.map(|v| v * facing.signum())
            } else {
                ray
            }
        }
        // No independently supported patch: sign projectively, not with an
        // inferred normal. A narrower fallback needs a coverage check.
        _ => p.direction.axis(),
    };
    let delta = sub(where_mm, p.position_mm);
    let distance2 = dot(delta, delta);
    let sdf = dot(delta, axis);
    (sdf.abs() <= h * 0.8 && (distance2 - sdf * sdf) <= (h * 0.6).powi(2)).then_some(Contribution {
        distance2,
        sdf,
        sigma: p.sigma_mm,
    })
}

fn consistent_center_sample(
    samples: &HashMap<Key, LiveSample>,
    root: Key,
    points: &[LiveObservation],
    patch_normal: Option<Vec3>,
    h: f64,
) -> bool {
    let key = root.map(|i| i * 4 + 2);
    let tolerance = 0.065 * h;
    let Some(s) = samples
        .get(&key)
        .filter(|s| s.frames >= 5 && s.variance_mm2().is_some_and(|v| v <= tolerance * tolerance))
    else {
        return false;
    };
    let target = position(key, h);
    points
        .iter()
        .filter_map(|&p| {
            splat(
                SupportedObservation {
                    original: p,
                    patch_normal,
                },
                target,
                h,
            )
        })
        .min_by(|a, b| a.distance2.total_cmp(&b.distance2))
        .is_some_and(|c| (c.sdf - s.sdf_mm).abs() <= 2.0 * tolerance)
}

/// A laser stripe alone is rank deficient. Pool only spatial bins revisited
/// in two or more distinct frames, so a first sweep or an isolated stripe
/// cannot upgrade the topology. Keep the latest original point per bin.
fn stripe_detail(
    past: &VecDeque<(u64, SupportedObservation)>,
    current: &[LiveObservation],
    frame: u64,
    h: f64,
) -> bool {
    if past.len() < 12 {
        return false;
    }
    let mut bins = [None; 64];
    let mut repeated = [false; 64];
    for (id, p) in past
        .iter()
        .map(|&(id, p)| (id, p.original))
        .chain(current.iter().copied().map(|p| (frame, p)))
    {
        if frame - id > 120 || p.sigma_mm.is_some_and(|s| s > 0.25 * h) {
            continue;
        }
        let [x, y, z] = p
            .position_mm
            .map(|v| ((v / (h * 0.25)).floor() as i32).rem_euclid(BINS) as usize);
        let i = x + 4 * y + 16 * z;
        if bins[i].is_some_and(|(previous, _)| previous != id) {
            repeated[i] = true;
        }
        bins[i] = Some((id, p));
    }
    let support: Vec<_> = bins
        .into_iter()
        .zip(repeated)
        .filter_map(|(sample, repeat)| sample.filter(|_| repeat).map(|(_, p)| p))
        .collect();
    classify(&mut Root::default(), &support, h).0
}

/// Geometry needs spatial coverage and repeated distinct frames. A
/// single stripe/isolated positional outlier is not sufficient. No sight
/// ray enters the shape test; ray directions only gate redundant updates.
fn classify(root: &mut Root, points: &[LiveObservation], h: f64) -> (bool, Option<Vec3>) {
    let max_sigma = points
        .iter()
        .filter_map(|p| p.sigma_mm)
        .fold(0.0_f64, f64::max);
    let positions: Vec<_> = points.iter().map(|p| p.position_mm).collect();
    let fit = if max_sigma <= 0.25 * h {
        fit_planar_patch(&positions, 2.0)
    } else {
        None
    };
    root.complexity = 0.;
    let Some((mean, normal)) = fit else {
        root.flat_frames = 0;
        root.flat_views = 0;
        root.detail_frames = 0;
        root.plane = None;
        return (false, None);
    };
    let threshold = (0.10 * h).max(2.0 * max_sigma);
    let spread_count = positions
        .iter()
        .filter(|p| dot(sub(**p, mean), normal).abs() > threshold)
        .count();
    root.complexity = spread_count as f32 / positions.len() as f32;
    // Require two spatially connected, supported normal populations.
    let mut groups: Vec<(Vec3, Vec3)> = Vec::new();
    for p in points {
        if let LiveDirection::GeometricNormal(n) = p.direction {
            let connected = points
                .iter()
                .filter(|q| {
                    let d = sub(p.position_mm, q.position_mm);
                    dot(d, d) <= (0.45 * h).powi(2)
                        && matches!(q.direction, LiveDirection::GeometricNormal(m) if dot(m,n)>0.96)
                })
                .take(3)
                .count()
                >= 3;
            if connected {
                groups.push((p.position_mm, n));
            }
        }
    }
    let normal_change = groups.iter().any(|&(p, n)| {
        groups.iter().any(|&(q, m)| {
            let d = sub(p, q);
            dot(n, m) < 0.85 && dot(d, d) < (0.75 * h).powi(2)
        })
    });
    if normal_change {
        root.complexity = 1.;
    }
    let detail = spread_count >= (positions.len() / 4).max(3) || normal_change;
    if detail {
        // Repeatability is spatial: unrelated high scatter on successive
        // frames must not count as a repeat of the same feature.
        let footprint = positions.iter().fold(0u64, |bits, p| {
            let [x, y, z] = p.map(|v| ((v * 4. / h).floor() as i32).rem_euclid(4));
            bits | (1u64 << (x + 4 * y + 16 * z))
        });
        if (root.footprint & footprint).count_ones() * 5
            < (root.footprint | footprint).count_ones() * 4
        {
            root.detail_frames = 0;
        }
        root.footprint = footprint;
        root.detail_frames = root.detail_frames.saturating_add(1);
        root.flat_frames = 0;
        root.flat_views = 0;
        root.plane = None;
    } else {
        root.detail_frames = 0;
        let match_previous = root.plane.is_some_and(|(m, n)| {
            dot(n, normal).abs() >= 0.97
                && dot(sub(m, mean), normal).abs() <= 0.06 * h
                && positions
                    .iter()
                    .all(|p| dot(sub(*p, m), n).abs() <= 0.08 * h)
        });
        if !match_previous || spread_count != 0 {
            root.flat_frames = 0;
            root.flat_views = 0;
        }
        if spread_count == 0 {
            root.flat_frames = root.flat_frames.saturating_add(1);
            // Count at most one view bucket per frame; a footprint straddling
            // a view-bin boundary cannot satisfy multi-view on its own.
            if let Some(view) = points
                .iter()
                .filter_map(|p| {
                    let LiveDirection::TowardSensor(ray) = p.direction else {
                        return None;
                    };
                    let delta = sub(p.position_mm, mean);
                    super::view_bucket(ray).map(|view| (dot(delta, delta), view))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, view)| view)
            {
                root.flat_views |= 1 << view;
            }
        }
        if !match_previous {
            root.plane = Some((mean, normal));
        }
    }
    // Only a genuinely two-dimensional positional patch may stand in for a
    // measured normal. This geometric residual gate is not calibrated sigma.
    let supported = !detail
        && positions
            .iter()
            .all(|p| dot(sub(*p, mean), normal).abs() <= 0.035 * h);
    (detail, supported.then_some(normal))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn memory_budget_scales_without_preallocating() {
        let small = LiveAdaptiveConfig::for_volume_mib(0.5, 1);
        assert_eq!(small.max_cached_points, 128);
        let large = LiveAdaptiveConfig::for_volume_mib(0.5, 16384);
        let mid = LiveAdaptiveConfig::for_volume_mib(0.5, 8192);
        assert!(large.max_roots > mid.max_roots);
        assert_eq!(large.max_samples, mid.max_samples * 2);
        assert_eq!(large.max_cached_points, mid.max_cached_points * 2);
        let field = LiveAdaptiveTsdf::new(large).unwrap();
        assert_eq!(field.samples.capacity(), 0);
        assert_eq!(field.cache.capacity(), 0);
    }

    #[test]
    fn memory_budget_pauses_without_losing_samples_or_history() {
        let mut cfg = LiveAdaptiveConfig::for_volume_mib(0.5, 0);
        cfg.max_frame_points = 32;
        let mut field = LiveAdaptiveTsdf::new(cfg).unwrap();
        let hit = LiveObservation {
            position_mm: [0.1; 3],
            direction: LiveDirection::TowardSensor([0., 0., 1.]),
            sigma_mm: None,
        };
        assert!(field.integrate_frame(0, [hit]).unwrap().capacity_limited);
        field.update_budget(1);
        field.integrate_frame(1, [hit]).unwrap();
        assert!(!field.samples.is_empty() && field.cached_points > 0);
        let history = field.oldest.clone();
        field.update_budget(0);
        assert_eq!(field.cfg.max_roots, field.roots.len());
        assert_eq!(field.cfg.max_samples, field.samples.len());
        assert_eq!(field.cfg.max_cached_points, field.cached_points);
        let paused = field.integrate_frame(2, [hit]).unwrap();
        assert!(paused.capacity_limited);
        assert_eq!(paused.sample_updates, 0);
        assert_eq!(field.oldest, history);
        field.update_budget(16384);
        assert_eq!(field.cfg.max_frame_points, 32);
        assert!(field.integrate_frame(3, [hit]).unwrap().sample_updates > 0);
    }

    #[test]
    fn dense_history_preserves_interleaved_stripes_and_oldest() {
        let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
        let home = [0; 3];
        let step = field.h / 4.;
        let plane: Vec<_> = (0..4)
            .flat_map(|x| (0..4).map(move |y| (x, y)))
            .map(|(x, y)| LiveObservation {
                position_mm: [(x as f64 + 0.5) * step, (y as f64 + 0.5) * step, step],
                direction: LiveDirection::TowardSensor([0., 0., 1.]),
                sigma_mm: None,
            })
            .collect();
        for frame in 0..7 {
            let n = if matches!(frame, 1 | 4) { 4 } else { 16 };
            field.integrate_frame(frame, plane[..n].to_vec()).unwrap();
        }
        let list = &field.cache[&home];
        let mut frames: Vec<_> = list.iter().map(|p| p.0).collect();
        frames.dedup();
        assert_eq!(frames, [1, 3, 4, 5, 6]);
        assert_eq!(field.cached_points, 2 * 4 + 3 * 16);
        assert_eq!(field.oldest, BTreeSet::from([(1, home)]));
    }

    #[test]
    fn demotion_releases_unobserved_coarse_samples_after_last_owner() {
        let mut field = LiveAdaptiveTsdf::new(Default::default()).unwrap();
        let left = [0, 0, 0];
        let right = [1, 0, 0];
        for root in [left, right] {
            assert!(field.admit_root(root, &[]));
            assert!(field.promote(root, &mut Vec::new()));
        }
        field.samples.get_mut(&[2, 2, 2]).unwrap().frames = 1;
        field.demote(left);
        assert_eq!(field.samples[&[4, 2, 2]].fine_users, 1);
        field.demote(right);
        assert_eq!(field.samples.len(), 1);
        assert_eq!(field.samples[&[2, 2, 2]].frames, 1);
    }

    #[test]
    fn full_sample_budget_rejects_admission_without_evicting_resident() {
        let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig {
            max_roots: 1,
            max_samples: 27,
            ..Default::default()
        })
        .unwrap();
        let home = [0; 3];
        let hit = LiveObservation {
            position_mm: [field.h * 0.5; 3],
            direction: LiveDirection::TowardSensor([0., 0., 1.]),
            sigma_mm: None,
        };
        field.integrate_frame(1, [hit]).unwrap();
        for key in root_samples(home, false) {
            field.samples.entry(key).or_default().frames = 1;
        }
        assert_eq!(field.samples.len(), field.cfg.max_samples);
        assert!(!field.admit_root([2, 0, 0], &[]));
        assert_eq!(field.roots[&home].frames, 1);
        assert_eq!(field.samples.len(), 27);
        assert_eq!(field.cache[&home].len(), 1);
        assert_eq!(field.cached_points, 1);
        assert_eq!(field.oldest, BTreeSet::from([(1, home)]));
    }

    #[test]
    fn root_budget_recycles_by_evicting_least_observed_noise() {
        let mut cfg = LiveAdaptiveConfig::default();
        cfg.max_roots = 2;
        let mut field = LiveAdaptiveTsdf::new(cfg).unwrap();
        assert!(field.admit_root([0, 0, 0], &[]));
        assert!(field.admit_root([1, 0, 0], &[]));
        field.roots.get_mut(&[0, 0, 0]).unwrap().frames = 5;
        field.roots.get_mut(&[1, 0, 0]).unwrap().frames = 1;
        // The 1-frame root is the noise cell: eviction frees it for the newcomer.
        assert!(field.admit_root([2, 0, 0], &[]));
        assert!(!field.roots.contains_key(&[1, 0, 0]));
        assert!(field.roots.contains_key(&[0, 0, 0]));
        assert!(field.roots.contains_key(&[2, 0, 0]));

        // Pinned roots survive; the next-least-valuable cell goes instead.
        field.roots.get_mut(&[0, 0, 0]).unwrap().pinned = true;
        field.roots.get_mut(&[2, 0, 0]).unwrap().frames = 9;
        assert!(field.admit_root([3, 0, 0], &[]));
        assert!(field.roots.contains_key(&[0, 0, 0]));
        assert!(!field.roots.contains_key(&[2, 0, 0]));

        // Roots observed in the current frame are never evicted for a sibling.
        field.roots.get_mut(&[3, 0, 0]).unwrap().frames = 2;
        assert!(!field.admit_root([4, 0, 0], &[[3, 0, 0]]));
        assert!(field.roots.contains_key(&[3, 0, 0]));
    }

    #[test]
    fn eviction_releases_only_the_evicted_roots_stencil_references() {
        let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig::default()).unwrap();
        let left = [0, 0, 0];
        let right = [1, 0, 0];
        assert!(field.admit_root(left, &[]));
        assert!(field.admit_root(right, &[]));
        assert!(field.promote(right, &mut Vec::new()));
        let stencil = field.samples.len();
        field.drop_root(left);
        assert_eq!(field.samples.len(), stencil);
        assert!(field.admit_root(left, &[]));
        assert!(field.promote(left, &mut Vec::new()));
        field.drop_root(left);
        assert_eq!(field.samples.len(), stencil);
        assert!(field.samples.values().all(|sample| sample.fine_users == 1));
        field.demote(right);
        assert!(field.samples.is_empty());
    }

    #[test]
    fn disjoint_evictions_reclaim_observed_coarse_samples() {
        let mut field = LiveAdaptiveTsdf::new(LiveAdaptiveConfig {
            max_roots: 1,
            max_samples: 28,
            ..Default::default()
        })
        .unwrap();
        for x in -8..8 {
            let home = [2 * x, 0, 0];
            assert!(field.admit_root(home, &[]));
            assert!(field.samples.is_empty());
            for key in root_samples(home, false) {
                field.samples.entry(key).or_default().frames = 1;
            }
        }
    }

    #[test]
    fn drop_root_cleans_samples_cache_and_refinement_state() {
        let mut cfg = LiveAdaptiveConfig::default();
        cfg.max_roots = 4;
        let mut field = LiveAdaptiveTsdf::new(cfg).unwrap();
        assert!(field.admit_root([0, 0, 0], &[]));
        assert!(field.promote([0, 0, 0], &mut Vec::new()));
        let coarse = root_samples([0, 0, 0], false)[0];
        let neighbour = [-1, 0, 0];
        assert!(field.admit_root(neighbour, &[]));
        field.samples.get_mut(&coarse).unwrap().frames = 3;
        let cached_before = field.cached_points;
        field.drop_root([0, 0, 0]);
        assert!(!field.roots.contains_key(&[0, 0, 0]));
        assert_eq!(field.refined_roots, 0);
        // The observed corner survives until its last incident root leaves.
        assert!(field.samples.contains_key(&coarse));
        assert!(field.cached_points <= cached_before);
        field.drop_root(neighbour);
        assert!(field.samples.is_empty());
    }

    #[test]
    fn eviction_keeps_observed_boundary_samples_of_surviving_neighbours() {
        let mut cfg = LiveAdaptiveConfig::default();
        cfg.max_roots = 2;
        let mut field = LiveAdaptiveTsdf::new(cfg).unwrap();
        assert!(field.admit_root([0, 0, 0], &[]));
        assert!(field.admit_root([1, 0, 0], &[]));
        // Lattice point shared by root 0 and root 1 (even offsets, observed).
        let boundary = [4, 0, 0];
        field.samples.insert(boundary, LiveSample::default());
        field.samples.get_mut(&boundary).unwrap().frames = 7;
        field.roots.get_mut(&[0, 0, 0]).unwrap().frames = 1;
        field.roots.get_mut(&[1, 0, 0]).unwrap().frames = 9;
        assert!(field.admit_root([2, 0, 0], &[]));
        assert!(!field.roots.contains_key(&[0, 0, 0]));
        // The survivor's marching-cubes stencil must stay intact: the shared
        // observed sample survives, otherwise the neighbour grows spurious
        // geometry at the root boundary (live "points below the part" bug).
        assert!(field.samples.contains_key(&boundary));
        assert_eq!(field.samples[&boundary].frames, 7);
    }
}
