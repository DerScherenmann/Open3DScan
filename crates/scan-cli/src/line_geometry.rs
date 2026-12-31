//! Offline only. Compare the same sheet and row within a pair; never register
//! frames to one another. Only the stationary fixture uses temporal references.
use scan_cal::triangulate::TriangulatedLaserPoint as Point;
use std::collections::BTreeMap;

#[derive(Default)]
pub(super) struct Audit {
    lines: BTreeMap<u8, Line>,
    #[cfg(test)]
    reference: BTreeMap<(u8, u32), Vec<f64>>,
}

#[derive(Default)]
struct Line {
    added: usize,
    lost: usize,
    changed: usize,
    ambiguous: usize,
    shared_z: Vec<f64>,
    #[cfg(test)]
    extra_z: Vec<f64>,
    #[cfg(test)]
    control_z: Vec<f64>,
    #[cfg(test)]
    by_row: BTreeMap<u32, [Vec<f64>; 2]>,
}

pub(super) enum Phase {
    WithinFrame,
    #[cfg(test)]
    Reference,
    #[cfg(test)]
    Validation,
}

fn report(label: &str, values: &mut [f64]) {
    if values.is_empty() {
        return;
    }
    values.sort_unstable_by(f64::total_cmp);
    let n = values.len();
    let median = values[n / 2];
    let rms = (values.iter().map(|z| z * z).sum::<f64>() / n as f64).sqrt();
    for z in values.iter_mut() {
        *z = z.abs();
    }
    values.sort_unstable_by(f64::total_cmp);
    println!(
        "{label} n={n} median_signed_mm={median:.6} rms_mm={rms:.6} abs_p95_mm={:.6} abs_max_mm={:.6}",
        values[(n * 95).div_ceil(100) - 1],
        values[n - 1]
    );
}

impl Audit {
    pub(super) fn record(&mut self, sets: [&[Point]; 3], _phase: Phase) {
        let mut rows = BTreeMap::new();
        for (i, set) in sets.into_iter().enumerate() {
            for p in set {
                let slot = &mut rows.entry((p.plane_index, p.row)).or_insert([(0, None); 3])[i];
                slot.0 += 1;
                slot.1 = Some(p.point_mm);
            }
        }
        for (key, [(na, a), (nb, b), (nc, c)]) in rows {
            #[cfg(test)]
            if matches!(_phase, Phase::Reference) {
                if nb == 1
                    && let Some(q) = b
                {
                    self.reference.entry(key).or_default().push(q[2]);
                }
                continue;
            }
            let line = self.lines.entry(key.0).or_default();
            if nb > 1 || nc > 1 {
                line.ambiguous += 1;
                continue;
            }
            match (b, c) {
                (Some(q), Some(r)) => line.changed += usize::from(q != r),
                (Some(_), None) => line.lost += 1,
                (None, Some(_)) => line.added += 1,
                _ => continue,
            }
            let Some(r) = c else { continue };
            if na == 1
                && let Some(p) = a
            {
                line.shared_z.push(r[2] - p[2]);
            }
            #[cfg(test)]
            if matches!(_phase, Phase::Validation)
                && let Some(z) = self.reference.get_mut(&key)
                && z.len() >= 10
            {
                let mid = z.len() / 2;
                let baseline = *z.select_nth_unstable_by(mid, f64::total_cmp).1;
                let dst = if b.is_some() {
                    &mut line.control_z
                } else {
                    &mut line.extra_z
                };
                dst.push(r[2] - baseline);
                line.by_row.entry(key.1).or_default()[usize::from(b.is_some())]
                    .push(r[2] - baseline);
            }
        }
    }

    pub(super) fn paired_json(self) -> serde_json::Value {
        let rows: Vec<_> = self
            .lines
            .into_iter()
            .map(|(id, l)| {
                let mut z = l.shared_z;
                let n = z.len();
                z.sort_unstable_by(f64::total_cmp);
                let median = z.get(n / 2).copied();
                let rms = (n > 0).then(|| (z.iter().map(|d| d * d).sum::<f64>() / n as f64).sqrt());
                for d in &mut z {
                    *d = d.abs();
                }
                z.sort_unstable_by(f64::total_cmp);
                let p95 = (n > 0).then(|| z[(95 * n).div_ceil(100) - 1]);
                serde_json::json!({"laser":id,"paired":n,"added":l.added,"lost":l.lost,
                "changed_xyz":l.changed,"ambiguous":l.ambiguous,"median_dz_mm":median,
                "rms_dz_mm":rms,"p95_abs_dz_mm":p95})
            })
            .collect();
        serde_json::Value::Array(rows)
    }

    pub(super) fn print(self) {
        for (id, mut l) in self.lines {
            println!(
                "sheet={id} vs_joint added={} lost={} moved={} ambiguous_slots={}",
                l.added, l.lost, l.changed, l.ambiguous
            );
            report(&format!("sheet={id} lines_minus_legacy_z"), &mut l.shared_z);
            #[cfg(test)]
            {
                report(&format!("sheet={id} extra_holdout_z"), &mut l.extra_z);
                report(&format!("sheet={id} control_holdout_z"), &mut l.control_z);
                for (row, [mut extra, mut control]) in l.by_row {
                    if !extra.is_empty() {
                        report(&format!("sheet={id} row={row} extra"), &mut extra);
                        report(&format!("sheet={id} row={row} control"), &mut control);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn held_out_additions_use_only_early_unique_joint_rows() {
        let point = |z| Point {
            plane_index: 1,
            row: 42,
            point_mm: [0., 0., z],
            match_error_px: 0.,
        };
        let mut audit = Audit::default();
        for _ in 0..10 {
            audit.record([&[], &[point(200.)], &[point(200.)]], Phase::Reference);
        }
        audit.record([&[], &[], &[point(201.)]], Phase::Validation);
        audit.record(
            [
                &[],
                &[point(202.), point(203.)],
                &[point(202.), point(203.)],
            ],
            Phase::Validation,
        );
        assert_eq!(audit.lines[&1].extra_z, vec![1.]);
        assert_eq!(audit.lines[&1].shared_z.len(), 0);
        assert_eq!(audit.lines[&1].added, 1);
    }
}
