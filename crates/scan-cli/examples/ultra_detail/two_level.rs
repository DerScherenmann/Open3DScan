//! Regional experiment: subdivision changes sampling, not observation eligibility.
use super::*;
use scan_slam::tsdf::{WeightingMode, adaptive_topology::*};
use std::collections::BTreeMap;

pub(super) fn roots(
    frames: &[Frame],
    coarse: f64,
    reach: f64,
    threshold: usize,
    mut remaining: usize,
) -> Result<Vec<(AdaptiveKey, bool)>> {
    if threshold == 0 || frames.windows(2).any(|p| p[0].seq >= p[1].seq) {
        return Err("positive threshold and strictly ordered frame IDs required".into());
    }
    let mut domain = BTreeMap::new();
    for f in frames {
        for p in &f.points {
            if !p.iter().all(|v| v.abs() <= 99_999_900. * coarse) {
                return Err("adaptive point outside domain".into());
            }
            let cell = |offset: f64| p.map(|x| ((x + offset) / coarse).floor() as i32);
            let lo = cell(-reach);
            let hi = cell(reach);
            for x in lo[0]..=hi[0] {
                for y in lo[1]..=hi[1] {
                    for z in lo[2]..=hi[2] {
                        if let std::collections::btree_map::Entry::Vacant(slot) =
                            domain.entry([x, y, z])
                        {
                            remaining = remaining.checked_sub(1).ok_or(LIMIT)?;
                            slot.insert((None, 0usize));
                        }
                    }
                }
            }
            let (last, count) = domain.get_mut(&cell(0.)).ok_or("missing root")?;
            if *last != Some(f.seq) {
                *last = Some(f.seq);
                *count += 1;
                if *count == threshold {
                    remaining = remaining.checked_sub(7).ok_or(LIMIT)?;
                }
            }
        }
    }
    Ok(domain
        .into_iter()
        .map(|(key, (_, count))| (key, count >= threshold))
        .collect())
}

pub(super) fn replay(
    frames: &[Frame],
    normals: &ReplayNormals,
    budget: &Budget,
    threshold: usize,
    h: f32,
    band: f32,
    tangent: f32,
) -> Result<(TsdfMesh, String)> {
    let coarse = 2. * f64::from(h);
    let reach = f64::from(h * band).hypot(f64::from(tangent));
    let points = frames.iter().map(|f| f.points.len() as u64).sum();
    let base = budget.plan(frames.len() as u64, points, 0)?;
    // Development allowance for transition tetrahedra, field and extraction scratch.
    let limit = usize::try_from((budget.limit - base) / (192 * 1024))?;
    let domain = roots(frames, coarse, reach, threshold, limit)?;
    budget.monitor()?;
    let topology =
        AdaptiveTopology::new(&domain, coarse, domain.len().checked_mul(125).ok_or(LIMIT)?)?;
    let report = format!(
        "two_level_frames={threshold} coarse_mm={coarse} band_voxels={band} coarse_leaves={} fine_leaves={} samples={} uniform_one_per_frame_sample",
        topology.coarse_leaves,
        topology.fine_leaves,
        topology.sample_keys().count()
    );
    eprintln!("{report}");
    budget.monitor()?;
    let mut field = AdaptiveTsdf::new(
        topology,
        AdaptiveFusionSettings {
            truncation_mm: f64::from(h * band),
            tangent_radius_mm: f64::from(tangent),
            // Equal relative weights; no calibrated per-point variance in the archive.
            sigma_ref_mm: 1.,
            variance_floor_mm2: 1e-12,
            robust: WeightingMode::Uniform,
        },
    )?;
    for f in frames {
        let data: Vec<_> = f
            .points
            .iter()
            .zip(&f.rays)
            .map(|(&p, &r)| AdaptiveObservation {
                position_mm: p,
                unit_normal: normals.estimate(p, r),
                sigma_mm: 1.,
            })
            .collect();
        field.integrate_frame(i64::try_from(f.seq)?, &data)?;
        budget.monitor()?;
    }
    Ok((field.extract(1), report))
}
