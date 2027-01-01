//! Offline numerical resampling of original fields into one extraction grid.
//! This is a derived field, never a replacement for the retained source volumes.
use super::*;

#[test]
fn conflict_choice_is_order_independent_and_never_blends_opposed_sheets() {
    let volume = |sdf, weight, obs_frames, residual_ema| {
        let mut v = TsdfVolume::new(1.);
        v.insert_voxel(
            [0; 3],
            Voxel {
                sdf,
                weight,
                obs_frames,
                residual_ema,
                ..Default::default()
            },
        );
        v
    };
    let clean = volume(0.25, 4., 4, 0.);
    let weak = volume(-0.25, 100., 1, 0.5);
    let peer = volume(-0.25, 4., 4, 0.);
    let src = |v| (v, Pose3::identity(), None);
    for refs in [[src(&clean), src(&weak)], [src(&weak), src(&clean)]] {
        let (v, stats) = TsdfVolume::quality_sources(&refs, 1., 0.2);
        assert_eq!(v.get_voxel([0; 3]).unwrap().sdf, 0.25);
        assert_eq!(stats.chosen, 1);
        assert_eq!(stats.nearby([0.5; 3], 1.), 2);
    }
    let refs = [src(&clean), src(&peer)];
    let (v, stats) = TsdfVolume::quality_sources(&refs, 1., 0.2);
    assert!(v.get_voxel([0; 3]).is_none());
    assert_eq!(stats.unclear, 1);
    assert_eq!(stats.nearby([-0.5; 3], 1.), 3);
    assert_eq!(stats.nearby([2.5; 3], 1.), 0);
    let (_, agreed) = TsdfVolume::quality_sources(&[src(&clean), src(&clean)], 1., 0.2);
    assert_eq!(agreed.nearby([0.5; 3], 1.), 1);
    assert_eq!(
        TsdfVolume::resample_sources(&refs, 1.)
            .get_voxel([0; 3])
            .unwrap()
            .sdf,
        0.
    );
}

#[derive(Default, Debug)]
pub struct OverlapStats {
    pub agreed: usize,
    pub chosen: usize,
    pub unclear: usize,
    pub local: usize,
    // Two bits per voxel, dropped once the mesh has been classified.
    decisions: HashMap<[i32; 3], [u64; 16]>,
}

impl OverlapStats {
    fn mark(&mut self, key: [i32; 3], class: u64) {
        let (chunk, i) = chunk_and_index(key);
        self.decisions.entry(chunk).or_default()[i / 32] |= class << (2 * (i % 32));
    }

    /// Display only: highest severity in a one-cell neighbourhood. This includes
    /// rejected neighbours which cannot have a mesh vertex of their own.
    pub fn nearby(&self, point: [f32; 3], pitch: f32) -> u8 {
        let [a, b, c] = point.map(|v| (v / pitch).floor() as i32);
        let mut class = 0;
        for z in -1..=1 {
            for y in -1..=1 {
                for x in -1..=1 {
                    let (chunk, i) = chunk_and_index([a + x, b + y, c + z]);
                    if let Some(words) = self.decisions.get(&chunk) {
                        class = class.max(((words[i / 32] >> (2 * (i % 32))) & 3) as u8);
                        if class == 3 {
                            return 3;
                        }
                    }
                }
            }
        }
        class
    }
}

impl TsdfVolume {
    /// Form one confidence-weighted SDF in a common rigid scene frame. Distances
    /// are interpolated in millimetres, not normalized source-grid units.
    /// `pose` maps source coordinates to output coordinates; masks are source-local.
    ///
    /// Quality is deliberately conservative: maximum source weight/frame count,
    /// interpolated residual plus inter-source disagreement, and the strongest
    /// source's view mask (only its diversity/popcount is meaningful here).
    /// Frame clocks are NOT merged: output clock/last_seen are zero. Originals
    /// must be retained for provenance, persistence, and future reconstruction.
    pub fn resample_sources(
        sources: &[(&Self, Pose3, Option<&ExtractionMask>)],
        voxel_mm: f32,
    ) -> Self {
        Self::combine(sources, voxel_mm, None, None).0
    }

    /// Offline opt-in. The threshold is a signed distance spread in mm, not an ICP tolerance.
    pub fn quality_sources(
        sources: &[(&Self, Pose3, Option<&ExtractionMask>)],
        voxel_mm: f32,
        tolerance_mm: f32,
    ) -> (Self, OverlapStats) {
        Self::combine(sources, voxel_mm, Some(tolerance_mm), None)
    }

    /// Local rules return a scene-space surface direction and a distance threshold.
    /// They cannot contribute extra observations or change interpolation masks.
    pub fn quality_sources_local(
        sources: &[(&Self, Pose3, Option<&ExtractionMask>)],
        voxel_mm: f32,
        tolerance_mm: f32,
        lookup: &dyn Fn([f32; 3]) -> Option<([f32; 3], f32)>,
    ) -> (Self, OverlapStats) {
        Self::combine(sources, voxel_mm, Some(tolerance_mm), Some(lookup))
    }

    fn combine(
        sources: &[(&Self, Pose3, Option<&ExtractionMask>)],
        voxel_mm: f32,
        tolerance: Option<f32>,
        local: Option<&dyn Fn([f32; 3]) -> Option<([f32; 3], f32)>>,
    ) -> (Self, OverlapStats) {
        let mut stats = OverlapStats::default();
        let mut out = Self::new(voxel_mm);
        let vs = f64::from(out.voxel_size_mm);
        let mut candidates = HashSet::default();
        for (volume, pose, mask) in sources {
            // Every target centre inside a transformed source voxel's support is
            // covered. Sampling later rejects absent/masked interpolation corners.
            let radius = (f64::from(volume.voxel_size_mm) / vs).ceil() as i32 + 1;
            for (&ck, chunk) in &volume.chunks {
                for (idx, v) in chunk.iter().enumerate() {
                    if v.weight <= 0.0 || v.synthetic {
                        continue;
                    }
                    let key = [
                        ck[0] * CHUNK_SIZE + (idx % 8) as i32,
                        ck[1] * CHUNK_SIZE + ((idx / 8) % 8) as i32,
                        ck[2] * CHUNK_SIZE + (idx / 64) as i32,
                    ];
                    if mask.is_some_and(|m| m.is_removed(key)) {
                        continue;
                    }
                    let p = pose.transform_point(
                        key.map(|x| (f64::from(x) + 0.5) * f64::from(volume.voxel_size_mm)),
                    );
                    if tolerance.is_some() {
                        // Every accepted interpolation has a measured nearest corner
                        // (weight >= 1/8). Its rotated half-cell fits inside a sphere
                        // of radius sqrt(3)/2 cells. Visit only its enclosing box.
                        let r = 0.866_026 * f64::from(volume.voxel_size_mm) / vs;
                        let lo = p.map(|x| (x / vs - 0.5 - r).ceil() as i32);
                        let hi = p.map(|x| (x / vs - 0.5 + r).floor() as i32);
                        for z in lo[2]..=hi[2] {
                            for y in lo[1]..=hi[1] {
                                for x in lo[0]..=hi[0] {
                                    candidates.insert([x, y, z]);
                                }
                            }
                        }
                        continue;
                    }
                    let centre = p.map(|x| (x / vs - 0.5).floor() as i32);
                    for z in -radius..=radius {
                        for y in -radius..=radius {
                            for x in -radius..=radius {
                                candidates.insert([centre[0] + x, centre[1] + y, centre[2] + z]);
                            }
                        }
                    }
                }
            }
        }
        let inverses: Vec<_> = sources.iter().map(|(_, p, _)| p.inverse()).collect();
        for key in candidates {
            let p = key.map(|x| (f64::from(x) + 0.5) * vs);
            let mut samples: Vec<_> = sources
                .iter()
                .zip(&inverses)
                .filter_map(|((v, _, mask), inverse)| {
                    let mut sample =
                        v.interpolate_observation(inverse.transform_point(p), *mask)?;
                    if tolerance.is_some() {
                        sample.residual_ema *= v.trunc_dist_mm / out.trunc_dist_mm;
                    }
                    Some(sample)
                })
                .collect();
            if samples.is_empty() {
                continue;
            }
            let mut confidence = None;
            if let Some(limit) = tolerance
                && samples.len() > 1
            {
                // Require a positive signed slope along the painted normal for every
                // contributing field. Missing directional evidence keeps the global rule.
                let mut limit = limit;
                if let Some((normal, mm)) = local.and_then(|f| f(p.map(|x| x as f32)))
                    && (0.02..=2.).contains(&mm)
                {
                    let mut facing = 0;
                    for ((volume, _, mask), inv) in sources.iter().zip(&inverses) {
                        if volume
                            .interpolate_observation(inv.transform_point(p), *mask)
                            .is_none()
                        {
                            continue;
                        }
                        let sample = |d: f64| {
                            let q = std::array::from_fn(|i| p[i] + d * vs * f64::from(normal[i]));
                            volume.interpolate_observation(inv.transform_point(q), *mask)
                        };
                        if let (Some(a), Some(b)) = (sample(-0.25), sample(0.25))
                            && b.sdf - a.sdf > 0.1 * voxel_mm
                        {
                            facing += 1;
                        } else {
                            break;
                        }
                    }
                    if facing == samples.len() {
                        limit = mm;
                        stats.local += 1;
                    }
                }
                // Dense stripes in a single frame are not independent views.
                let quality = |v: &Voxel| {
                    let frames = f32::from(v.obs_frames.clamp(1, 32));
                    let residual = v.residual_ema * out.trunc_dist_mm;
                    v.weight.min(frames) / (1. + (residual / voxel_mm).powi(2))
                };
                let spread = samples
                    .iter()
                    .map(|v| v.sdf)
                    .fold(f32::NEG_INFINITY, f32::max)
                    - samples.iter().map(|v| v.sdf).fold(f32::INFINITY, f32::min);
                if spread > limit {
                    let best = samples
                        .iter()
                        .max_by(|a, b| quality(a).total_cmp(&quality(b)))
                        .unwrap();
                    let rival = samples
                        .iter()
                        .filter(|v| (v.sdf - best.sdf).abs() > limit)
                        .map(quality)
                        .sum::<f32>();
                    let tied = samples
                        .iter()
                        .filter(|v| quality(v) == quality(best))
                        .count()
                        > 1;
                    if tied || best.obs_frames < 2 || rival == 0. || quality(best) < 2. * rival {
                        stats.unclear += 1;
                        stats.mark(key, 3);
                        continue;
                    }
                    let mut winner = *best;
                    winner.sdf = (winner.sdf / out.trunc_dist_mm).clamp(-1., 1.);
                    winner.last_seen = 0;
                    winner.residual_ema = winner.residual_ema.clamp(0., 1.);
                    out.insert_voxel(key, winner);
                    stats.chosen += 1;
                    stats.mark(key, 2);
                    continue;
                }
                stats.agreed += 1;
                stats.mark(key, 1);
                confidence = Some(samples.iter().map(|v| v.weight).fold(0., f32::max));
                for v in &mut samples {
                    v.weight = quality(v);
                }
            }
            let total: f32 = samples.iter().map(|v| v.weight).sum();
            let signed_mm: f32 = samples.iter().map(|v| v.sdf * v.weight).sum::<f32>() / total;
            let mut merged = *samples
                .iter()
                .max_by(|a, b| a.weight.total_cmp(&b.weight))
                .unwrap();
            merged.sdf = (signed_mm / out.trunc_dist_mm).clamp(-1.0, 1.0);
            merged.rgb = std::array::from_fn(|i| {
                samples.iter().map(|v| v.rgb[i] * v.weight).sum::<f32>() / total
            });
            merged.residual_ema = (samples
                .iter()
                .map(|v| {
                    (v.residual_ema + (v.sdf - signed_mm).abs() / out.trunc_dist_mm) * v.weight
                })
                .sum::<f32>()
                / total)
                .clamp(0.0, 1.0);
            merged.obs_frames = samples.iter().map(|v| v.obs_frames).max().unwrap_or(0);
            if let Some(w) = confidence {
                merged.weight = w;
            }
            merged.last_seen = 0;
            merged.synthetic = samples.iter().all(|v| v.synthetic);
            out.insert_voxel(key, merged);
        }
        (out, stats)
    }

    // sdf in this temporary value is measured in mm; other fields are interpolated
    // conservatively. All non-zero interpolation weights must have real support.
    fn interpolate_observation(&self, p: [f64; 3], mask: Option<&ExtractionMask>) -> Option<Voxel> {
        let f = p.map(|x| x / f64::from(self.voxel_size_mm) - 0.5);
        let base = f.map(|x| x.floor() as i32);
        let t: [f64; 3] = std::array::from_fn(|i| f[i] - f64::from(base[i]));
        let mut result = Voxel {
            obs_frames: u16::MAX,
            synthetic: true,
            ..Default::default()
        };
        let mut strongest = -1.0;
        for i in 0..8 {
            let bits = [i & 1, (i >> 1) & 1, (i >> 2) & 1];
            let weight = (0..3)
                .map(|k| if bits[k] == 0 { 1.0 - t[k] } else { t[k] })
                .product::<f64>() as f32;
            if weight < 1e-6 {
                continue;
            }
            let key = std::array::from_fn(|k| base[k] + bits[k]);
            if mask.is_some_and(|m| m.is_removed(key)) {
                return None;
            }
            let v = self.get_voxel(key).filter(|v| !v.synthetic)?;
            result.sdf += v.sdf * self.trunc_dist_mm * weight;
            result.weight += v.weight * weight;
            result.residual_ema += v.residual_ema * weight;
            for k in 0..3 {
                result.rgb[k] += v.rgb[k] * weight;
            }
            result.obs_frames = result.obs_frames.min(v.obs_frames);
            result.synthetic &= v.synthetic;
            if weight > strongest {
                strongest = weight;
                result.view_mask = v.view_mask;
            }
        }
        (result.weight > 0.0).then_some(result)
    }
}
