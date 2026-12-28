//! Local evidence for otherwise hidden single-frame samples. No SDF interpolation.
use super::{CHUNK_VOXELS, TsdfVolume, Voxel};

// Probe face-connected axes only; cap the search to bound preview work.
pub(super) fn plausible(
    k: [i32; 3],
    step: f64,
    stride: i32,
    sdf: f64,
    frame: u64,
    mut read: impl FnMut([i32; 3]) -> Option<(f64, u64, u32)>,
) -> bool {
    let mut axes = 0u8;
    for distance in 1..=2 {
        let d = distance as f64 * step;
        if d > 0.35 {
            break;
        }
        for axis in 0..3 {
            for sign in [-1, 1] {
                let mut other = k;
                other[axis] += sign * distance * stride;
                let Some((s, t, n)) = read(other) else {
                    continue;
                };
                // A signed distance field varies by at most physical separation
                // on the same smooth patch. Allow a small numerical tolerance.
                if (s - sdf).abs() > d + 0.01 || n == 0 {
                    continue;
                }
                if n >= 2 {
                    return true;
                }
                if t != frame {
                    axes |= 1 << axis;
                }
                if axes.count_ones() >= 2 {
                    return true;
                }
            }
        }
    }
    false
}
impl TsdfVolume {
    pub fn metric_noise_enabled(&self) -> bool {
        self.metric_noise
    }
    pub fn chunk_bytes(&self) -> usize {
        self.chunks
            .len()
            .saturating_mul(CHUNK_VOXELS * std::mem::size_of::<Voxel>())
    }
    pub fn set_metric_noise(&mut self, active: bool) {
        if self.metric_noise != active {
            self.metric_noise = active;
            self.mark_all_chunks_dirty();
        }
    }
    #[inline]
    pub(super) fn supported(&self, k: [i32; 3], v: Voxel, w: f32, n: u16) -> bool {
        // Explicit marker patches are renderable, not measured frame support.
        if v.synthetic {
            return v.weight >= w && v.weight.ceil() >= f32::from(n);
        }
        if v.weight >= w && v.obs_frames >= n {
            return true;
        }
        if !self.metric_noise || n != 2 || v.obs_frames != 1 || v.synthetic || v.weight <= 0. {
            return false;
        }
        let scale = self.trunc_dist_mm as f64;
        plausible(
            k,
            self.voxel_size_mm as f64,
            1,
            v.sdf as f64 * scale,
            v.last_seen.into(),
            |key| {
                let x = self.get_voxel(key)?;
                // A weak single hit may be rescued, but cannot itself stand in
                // for a full-strength independent neighbor on another axis.
                (!x.synthetic && x.weight > 0. && x.weight >= w / f32::from(n)).then_some((
                    x.sdf as f64 * scale,
                    x.last_seen.into(),
                    x.obs_frames.into(),
                ))
            },
        )
    }
}
