use super::*;

#[derive(Clone, Copy)]
pub struct FieldFilter {
    pub flat: f32,
    pub round: f32,
    pub edge: f32,
    pub detail: f32,
    pub anchor: f32,
    pub limit_mm: f32,
}

fn neighbor(mut k: [i32; 3], axis: usize, step: i32) -> [i32; 3] {
    k[axis] = k[axis].saturating_add(step);
    k
}

impl TsdfVolume {
    /// A simultaneous update. Keep missing voxels, cuts, synthetic support,
    /// sign pattern and all measurement statistics intact.
    pub fn smooth_measured(
        &mut self,
        mask: &ExtractionMask,
        f: FieldFilter,
    ) -> Result<usize, String> {
        if ![f.flat, f.round, f.edge, f.detail, f.anchor]
            .iter()
            .all(|v| (0.0..=1.).contains(v))
            || !(0.001..=1.).contains(&f.limit_mm)
        {
            return Err("Ungültige Glättungsparameter".into());
        }
        let vs = self.voxel_size_mm;
        let scale = self.trunc_dist_mm / vs;
        let measured = |k| {
            self.get_voxel(k)
                .filter(|v| !v.synthetic && !mask.is_removed(k))
        };
        let gradient = |k| -> Option<[f32; 3]> {
            let center = measured(k)?.sdf;
            let mut g = [0.; 3];
            for (i, d) in g.iter_mut().enumerate() {
                // The edit mask often retains only the two layers straddling zero.
                // Use a one-sided derivative at that boundary, never bridge a cut.
                *d = scale
                    * match (measured(neighbor(k, i, -1)), measured(neighbor(k, i, 1))) {
                        (Some(a), Some(b)) => (b.sdf - a.sdf) * 0.5,
                        (Some(a), None) => center - a.sdf,
                        (None, Some(b)) => b.sdf - center,
                        _ => return None,
                    };
            }
            let len = g.iter().map(|x| x * x).sum::<f32>().sqrt();
            (0.25..=1.8).contains(&len).then(|| g.map(|x| x / len))
        };
        let mut updates = Vec::new();
        for (&chunk, slots) in &self.chunks {
            for (i, v) in slots.iter().enumerate() {
                if v.weight <= 0. || v.synthetic || v.sdf == 0. || v.sdf.abs() * scale > 1.4 {
                    continue;
                }
                let k = std::array::from_fn(|axis| {
                    let local = (i >> (axis * CHUNK_SHIFT as usize)) & CHUNK_MASK as usize;
                    (chunk[axis] << CHUNK_SHIFT) + local as i32
                });
                if mask.is_removed(k) {
                    continue;
                }
                let Some(n) = gradient(k) else { continue };
                let mut curvature = 0f32;
                let mut worst = 0f32;
                let (mut correction, mut total) = (0., 0.);
                for (ax, &c) in n.iter().enumerate() {
                    // A symmetric pair cancels the slope even on an inclined plane.
                    let a = neighbor(k, ax, -1);
                    let b = neighbor(k, ax, 1);
                    let (Some(na), Some(nb)) = (gradient(a), gradient(b)) else {
                        continue;
                    };
                    let bend = (0..3).map(|j| (nb[j] - na[j]).powi(2)).sum::<f32>();
                    worst = worst.max(bend);
                    let tangent = 1. - c * c;
                    if tangent < 0.05 {
                        continue;
                    }
                    curvature = curvature.max(bend.sqrt());
                    let (va, vb) = (measured(a).unwrap(), measured(b).unwrap());
                    let residual = (va.sdf + vb.sdf) * 0.5 - v.sdf;
                    let w = tangent * va.weight.min(vb.weight).min(8.)
                        / (1. + 8. * (scale * residual).abs());
                    total += w;
                    correction += w * residual;
                }
                if total <= 0. || worst >= 2. {
                    continue;
                }
                let rounded = ((curvature - 0.045) / 0.22).clamp(0., 1.);
                let strength = f.flat + (f.round - f.flat) * rounded;
                let edge = (1. - f.edge * ((worst.sqrt() - 0.20) / 0.45).clamp(0., 1.)).powi(2);
                let delta = correction / total;
                let detail = 1. / (1. + f.detail * (delta * scale * 6.).powi(2));
                let reliability =
                    (v.weight / (v.weight + 3.) + f32::from(v.obs_frames.min(12)) / 12.) * 0.5;
                let anchor =
                    1. - f.anchor * (0.25 + 0.75 * reliability) / (1. + scale * v.residual_ema);
                // Relative change <= e limits edge-crossing shift to pitch * e/(2*(1-e)).
                // Surface Nets averages those crossings. Later mesh edits have their own budget.
                let e = 2. * f.limit_mm / (vs + 2. * f.limit_mm);
                let cap = (v.sdf.abs() * e).min(f.limit_mm / self.trunc_dist_mm);
                let next = (v.sdf + delta.clamp(-cap, cap) * strength * edge * detail * anchor)
                    .clamp(-1., 1.);
                if (next - v.sdf).abs() > 1.0e-7 {
                    updates.push((k, next));
                }
            }
        }
        for &(k, next) in &updates {
            self.voxel_mut(k).sdf = next;
        }
        if !updates.is_empty() {
            self.mark_all_chunks_dirty();
        }
        Ok(updates.len())
    }

    /// Transfer the displacement of the same Surface Nets cell to its owner.
    pub fn cell_shift(
        &self,
        filtered: &Self,
        mask: &ExtractionMask,
        point: [f32; 3],
    ) -> Option<[f32; 3]> {
        let k = point.map(|x| (x / self.voxel_size_mm - 0.5).floor() as i32);
        let mut before = [Voxel::default(); 8];
        let mut after = before;
        for i in 0..8 {
            let key = std::array::from_fn(|j| k[j].saturating_add(((i >> j) & 1) as i32));
            if mask.is_removed(key) {
                return None;
            }
            before[i] = self.get_voxel(key)?;
            after[i] = filtered.get_voxel(key)?;
        }
        let vertex = |corners| {
            extract_cell_vertex(
                k[0],
                k[1],
                k[2],
                corners,
                self.voxel_size_mm,
                self.trunc_dist_mm,
            )
            .map(|p| p.0)
        };
        let (a, b) = (vertex(&before)?, vertex(&after)?);
        Some(std::array::from_fn(|j| b[j] - a[j]))
    }
}
