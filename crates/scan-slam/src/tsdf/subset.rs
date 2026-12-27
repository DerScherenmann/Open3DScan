//! Spatially indexed, lossless support subsets.
use super::*;

impl TsdfVolume {
    /// Union of two spatial subsets of one acquisition. Never average an
    /// observation twice, or silently mix conflicting revisions of that scan.
    pub fn union_subsets(&self, other: &Self) -> Result<Self, &'static str> {
        if self.voxel_size_mm != other.voxel_size_mm
            || self.trunc_dist_mm != other.trunc_dist_mm
            || self.frame_counter != other.frame_counter
            || self.metric_noise != other.metric_noise
        {
            return Err("Incompatible source volumes");
        }
        let mut out = self.clone();
        for (&key, chunk) in &other.chunks {
            let dst = out
                .chunks
                .entry(key)
                .or_insert_with(|| Arc::new([Voxel::default(); CHUNK_VOXELS]));
            for (index, from) in chunk.iter().enumerate() {
                if from.weight <= 0.0 {
                    continue;
                }
                if dst[index].weight <= 0.0 {
                    Arc::make_mut(dst)[index] = *from;
                    out.voxel_count += 1;
                } else if &dst[index] != from {
                    return Err("Conflicting observations in regions of the same scan");
                }
            }
        }
        out.mark_all_chunks_dirty();
        Ok(out)
    }

    /// Copy original samples near disjoint support points, without scanning or cloning
    /// the source volume. No fusion, resampling, or quality-field conversion occurs.
    ///
    /// Retains the union of per-point voxel boxes covering the standard edit radius
    /// `(voxel_size_mm * 1.6).max(0.4)`, plus two voxels on every side. The halo
    /// preserves metric-noise evidence (two axial neighbors), cell corners, normals
    /// and trilinear deviation samples inside the supported region. Apply the same
    /// `build_edit_mask` during extraction: halo samples are evidence, not selection.
    /// Arbitrary edits or deviation queries outside this region require the original.
    /// Empty/non-finite support produces no samples. All allocated output chunks are
    /// dirty for initial extraction; the source's frame clock and noise policy survive.
    pub fn subset_for_support(&self, support: &[[f32; 3]]) -> Self {
        self.subset_for_support_indexed(support).0
    }

    // Return the number of source chunk lookups as well, so locality is testable
    // without timing thresholds or a global instrumentation counter.
    pub(super) fn subset_for_support_indexed(&self, support: &[[f32; 3]]) -> (Self, usize) {
        let mut out = Self::new(self.voxel_size_mm);
        out.trunc_dist_mm = self.trunc_dist_mm;
        out.frame_counter = self.frame_counter;
        out.metric_noise = self.metric_noise;
        let vs = f64::from(self.voxel_size_mm);
        let radius = f64::from((self.voxel_size_mm * 1.6).max(0.4));
        // One bit per requested voxel; overlapping support never copies a slot twice.
        let mut requested: HashMap<[i32; 3], [u64; CHUNK_VOXELS / 64]> = HashMap::default();
        for p in support {
            if !p.iter().all(|v| v.is_finite()) {
                continue;
            }
            // Voxel samples are centered at (key + 0.5) * vs. Use f64 as in
            // build_edit_mask; floor/ceil also work on negative chunk boundaries.
            let lo: [i32; 3] =
                std::array::from_fn(|a| ((f64::from(p[a]) - radius) / vs - 0.5).ceil() as i32);
            let hi: [i32; 3] =
                std::array::from_fn(|a| ((f64::from(p[a]) + radius) / vs - 0.5).floor() as i32);
            // Reject unrepresentable spatial inputs instead of saturating them into
            // unrelated edge chunks (and keep halo arithmetic away from overflow).
            if (0..3).any(|a| lo[a] <= i32::MIN + 4 || hi[a] >= i32::MAX - 4) {
                continue;
            }
            let lo = lo.map(|k| k - 2);
            let hi = hi.map(|k| k + 2);
            let c0 = lo.map(|k| k >> CHUNK_SHIFT);
            let c1 = hi.map(|k| k >> CHUNK_SHIFT);
            for cz in c0[2]..=c1[2] {
                for cy in c0[1]..=c1[1] {
                    for cx in c0[0]..=c1[0] {
                        let ck = [cx, cy, cz];
                        let bits = requested.entry(ck).or_insert([0; CHUNK_VOXELS / 64]);
                        let base = ck.map(|k| k * CHUNK_SIZE);
                        let start: [usize; 3] =
                            std::array::from_fn(|a| (lo[a] - base[a]).max(0) as usize);
                        let end: [usize; 3] =
                            std::array::from_fn(|a| (hi[a] - base[a]).min(CHUNK_MASK) as usize);
                        for z in start[2]..=end[2] {
                            for y in start[1]..=end[1] {
                                for x in start[0]..=end[0] {
                                    let i = (z << (2 * CHUNK_SHIFT)) | (y << CHUNK_SHIFT) | x;
                                    bits[i / 64] |= 1u64 << (i % 64);
                                }
                            }
                        }
                    }
                }
            }
        }
        let visited = requested.len();
        for (ck, bits) in requested {
            let Some(source) = self.chunks.get(&ck) else {
                continue;
            };
            let mut chunk = [Voxel::default(); CHUNK_VOXELS];
            let mut count = 0;
            for (word, mut mask) in bits.into_iter().enumerate() {
                while mask != 0 {
                    let i = word * 64 + mask.trailing_zeros() as usize;
                    mask &= mask - 1;
                    if source[i].weight > 0.0 {
                        chunk[i] = source[i];
                        count += 1;
                    }
                }
            }
            if count > 0 {
                out.voxel_count += count;
                out.chunks.insert(ck, Arc::new(chunk));
                out.dirty_chunks.insert(ck);
            }
        }
        (out, visited)
    }
}
