//! Offline numerical resampling of original fields into one extraction grid.
//! This is a derived field, never a replacement for the retained source volumes.
use super::*;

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
            let samples: Vec<_> = sources
                .iter()
                .zip(&inverses)
                .filter_map(|((v, _, mask), inverse)| {
                    v.interpolate_observation(inverse.transform_point(p), *mask)
                })
                .collect();
            if samples.is_empty() {
                continue;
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
            merged.last_seen = 0;
            merged.synthetic = samples.iter().all(|v| v.synthetic);
            out.insert_voxel(key, merged);
        }
        out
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
