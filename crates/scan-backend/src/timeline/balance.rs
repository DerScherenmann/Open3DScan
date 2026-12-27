//! Offline replay only. Cap consecutive visits, not hits within one laser stripe.
use super::{Timeline, TsdfVolume};
use std::collections::HashMap;

struct Visit {
    anchor: [f64; 3],
    ray: [f64; 3],
    last: i64,
    frames: u8,
}

const GAP_US: i64 = 100_000;

impl Timeline {
    /// Reconstruct the active branch on the original grid. Keep the point, color
    /// and viewing ray together. Never substitute an averaged point between walls.
    pub(crate) fn balanced(&self, cap: u8) -> Result<(TsdfVolume, usize, usize), String> {
        if !(3..=12).contains(&cap) {
            return Err("Dichtelimit muss zwischen 3 und 12 Messschritten liegen".into());
        }
        let mut volume = TsdfVolume::new(self.voxel);
        volume.set_metric_noise(self.noise == scan_api::NoiseFilter::Adaptive);
        let budget = scan_api::memory::MemoryReading::read()
            .map(|m| (m.budget(None, 20) as usize).saturating_mul(1 << 20))
            .unwrap_or(usize::MAX);
        let pitch = f64::from(self.voxel);
        let radius2 = (0.7 * pitch).powi(2);
        let mut visits: HashMap<([i32; 3], Option<u8>), Visit> = HashMap::new();
        let mut previous = None;
        let (mut total, mut suppressed) = (0, 0);
        let mut points = Vec::new();
        let mut rays = Vec::new();
        let mut colors = Vec::new();
        for (index, f) in self.path(self.cursor)? {
            let now = f.timestamp;
            if f.parent + 1 != index || previous.is_none_or(|t| now <= t || now.saturating_sub(t) > GAP_US) {
                visits.clear();
            } else if index % 8 == 0 {
                visits.retain(|_, v| now.saturating_sub(v.last) <= GAP_US);
            }
            previous = Some(now);
            if f.prune {
                volume.prune_noise_voxels(self.thresholds().0, 180);
            }
            points.clear();
            rays.clear();
            colors.clear();
            total += f.points.len();
            for (i, (&p, &ray)) in f.points.iter().zip(&f.rays).enumerate() {
                let cell = p.map(|x| (x / pitch).floor() as i32);
                let line = f.laser.as_ref().map(|d| d.ids[i]);
                let first = || Visit { anchor: p, ray, last: now, frames: 1 };
                let v = visits.entry((cell, line)).or_insert_with(first);
                let distance2: f64 = (0..3).map(|k| (p[k] - v.anchor[k]).powi(2)).sum();
                let cosine: f64 = (0..3).map(|k| ray[k] * v.ray[k]).sum();
                // Compare against a fixed anchor, not the last point: slow motion
                // must eventually establish a new visit even at high frame rates.
                if now.saturating_sub(v.last) > GAP_US || distance2 > radius2 || cosine < 0.9994 {
                    *v = first();
                } else if v.last != now {
                    v.frames = v.frames.saturating_add(1);
                    v.last = now;
                }
                if v.frames > cap {
                    suppressed += 1;
                    continue;
                }
                points.push(p);
                rays.push(ray);
                if let Some(rgb) = &f.colors { colors.push(rgb[i]); }
            }
            // Even an empty step advances the temporal pruning clock.
            volume.integrate_points_world(&points, &rays, f.colors.as_ref().map(|_| colors.as_slice()),
                Some(&rays), self.trunc).map_err(|e| e.to_string())?;
            if volume.chunk_bytes() > budget {
                return Err("Zu wenig freier Speicher für eine separate Dichtekopie".into());
            }
        }
        Ok((volume, total, suppressed))
    }
}
