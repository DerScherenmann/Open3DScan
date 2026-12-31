//! RAPTCYL1 payload: little-endian scalars and ordered source indices. Keep
//! historical results even after editing the source; guard replay separately.
use scan_api::{CylinderMeasurementReport as Report, SceneNodeId};
mod graph;
pub(crate) use graph::{decode_graph, encode_graph};
use scan_io::project::MAX_CYLINDER_BYTES;
use sha2::{Digest, Sha256};
use std::sync::Arc;

pub(crate) fn geometry_hash(points: &[[f32; 3]], normals: &[[f32; 3]]) -> [u8; 32] {
    let mut hash = Sha256::new();
    for data in [points, normals] {
        hash.update((data.len() as u64).to_le_bytes());
        for v in data.iter().flatten() {
            hash.update(v.to_le_bytes());
        }
    }
    hash.finalize().into()
}

pub(crate) fn encode(reports: &[Report]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    for r in reports {
        if out.len() + 256 + 4 * (r.region.len() + r.used.len()) > MAX_CYLINDER_BYTES {
            return Err("Messarchiv zu groß".into());
        }
        out.extend(r.node.0.to_le_bytes());
        out.extend(r.source_revision.to_le_bytes());
        out.extend(r.geometry_sha256);
        out.push(
            u8::from(r.refine_converged)
                | u8::from(r.poorly_determined) << 1
                | u8::from(r.window_applied) << 2
                | u8::from(r.held_radius_mm.is_some()) << 3,
        );
        out.extend(r.sigma_factor.to_le_bytes());
        for v in r.window_inset_mm.unwrap_or_default() {
            out.extend(v.to_le_bytes());
        }
        for v in r.center_mm.into_iter().chain(r.axis).chain([
            r.radius_mm,
            r.length_mm,
            r.support_mm,
            r.sigma_mm,
            r.residual_min_mm,
            r.residual_max_mm,
            r.span_mm,
            r.coverage_deg,
            r.free_radius_mm.unwrap_or_default(),
            r.axis_uncertainty_deg,
            r.radius_uncertainty_mm,
            r.fit_condition,
        ]) {
            out.extend(v.to_le_bytes());
        }
        for ids in [&r.region, &r.used] {
            out.extend((ids.len() as u32).to_le_bytes());
            for i in ids.iter() {
                out.extend(i.to_le_bytes());
            }
        }
    }
    Ok(out)
}

fn take<const N: usize>(data: &mut &[u8]) -> Result<[u8; N], String> {
    let (a, b) = data.split_first_chunk().ok_or("Messarchiv unvollständig")?;
    *data = b;
    Ok(*a)
}

fn indices(data: &mut &[u8]) -> Result<Arc<[u32]>, String> {
    let count = u32::from_le_bytes(take(data)?) as usize;
    if !(30..=data.len() / 4).contains(&count) {
        return Err("Ungültige Stützung".into());
    }
    (0..count)
        .map(|_| Ok(u32::from_le_bytes(take(data)?)))
        .collect()
}

pub(crate) fn decode(mut data: &[u8]) -> Result<Vec<Report>, String> {
    let mut reports = Vec::new();
    while !data.is_empty() {
        let node = SceneNodeId(u64::from_le_bytes(take(&mut data)?));
        let source_revision = u64::from_le_bytes(take(&mut data)?);
        let geometry_sha256 = take(&mut data)?;
        let [flags] = take(&mut data)?;
        let sigma_factor = f32::from_le_bytes(take(&mut data)?);
        let window = [
            f32::from_le_bytes(take(&mut data)?),
            f32::from_le_bytes(take(&mut data)?),
        ];
        let mut values = [0.0; 18];
        for v in &mut values {
            *v = f64::from_le_bytes(take(&mut data)?);
        }
        let [
            x,
            y,
            z,
            a,
            b,
            c,
            radius_mm,
            length_mm,
            support_mm,
            sigma_mm,
            residual_min_mm,
            residual_max_mm,
            span_mm,
            coverage_deg,
            free,
            axis_uncertainty_deg,
            radius_uncertainty_mm,
            fit_condition,
        ] = values;
        let held = flags & 8 != 0;
        let window_applied = flags & 4 != 0;
        if flags > 15
            || !sigma_factor.is_finite()
            || sigma_factor < 0.0
            || window.iter().any(|v| !v.is_finite() || *v < 0.0)
            || values[..15].iter().any(|v| !v.is_finite())
            || values[15..]
                .iter()
                .any(|v| v.is_nan() || *v < 0.0 || (!v.is_finite() && flags & 2 == 0))
            || radius_mm <= 0.0
            || (held && free <= 0.0)
            || !(0.0..=360.0).contains(&coverage_deg)
            || (a * a + b * b + c * c - 1.0).abs() > 1e-6
        {
            return Err("Ungültige Zylindermessung".into());
        }
        let region = indices(&mut data)?;
        let used = indices(&mut data)?;
        // Used indices retain region order through windowing and sigma clipping.
        let mut selected = region.iter();
        if !used.iter().all(|i| selected.any(|j| i == j)) {
            return Err("Fremde Messpunkte".into());
        }
        let mut sorted = region.to_vec();
        sorted.sort_unstable();
        if sorted.windows(2).any(|p| p[0] == p[1]) {
            return Err("Doppelte Messpunkte".into());
        }
        reports.push(Report {
            node,
            source_revision,
            geometry_sha256,
            sigma_factor,
            window_inset_mm: window_applied.then_some(window),
            center_mm: [x, y, z],
            axis: [a, b, c],
            radius_mm,
            length_mm,
            support_mm,
            sigma_mm,
            residual_min_mm,
            residual_max_mm,
            span_mm,
            coverage_deg,
            free_radius_mm: held.then_some(free),
            held_radius_mm: held.then_some(radius_mm),
            // RAPTCYL1 predates datum and axis dependencies.
            axis_constraint: None,
            free_fit: None,
            needs_recompute: false,
            axis_uncertainty_deg,
            radius_uncertainty_mm,
            fit_condition,
            window_applied,
            refine_converged: flags & 1 != 0,
            poorly_determined: flags & 2 != 0,
            region_points: region.len(),
            used_points: used.len(),
            excluded_points: region.len() - used.len(),
            region,
            used,
        });
    }
    Ok(reports)
}
