use super::{SceneStore, geometry_hash};
use scan_api::{AppStateSnapshot, AxisConstraint, FreeCylinderFit, SceneNodeId};
use scan_geom::gauss_fit::{self, CylinderMeasurement};

fn rotation(s: &AppStateSnapshot, id: SceneNodeId) -> Result<[[f64; 3]; 3], String> {
    let m = s
        .scene
        .iter()
        .find(|n| n.id == id)
        .ok_or("Bezugsknoten fehlt")?
        .transform;
    // Scene transforms store columns, not rows. Only rigid frames are supported.
    let cols: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| m[i][j] as f64));
    if m.iter().flatten().any(|v| !v.is_finite())
        || m[3][3] != 1.
        || (0..3).any(|i| {
            m[i][3] != 0.
                || (0..3).any(|j| {
                    let dot: f64 = (0..3).map(|k| cols[i][k] * cols[j][k]).sum();
                    (dot - if i == j { 1. } else { 0. }).abs() > 1e-5
                })
        })
    {
        return Err("Ungültiger oder nicht starrer Knotenbezug".into());
    }
    Ok(cols)
}

fn direction(
    s: &AppStateSnapshot,
    target: SceneNodeId,
    link: AxisConstraint,
) -> Result<[f64; 3], String> {
    let (source, local) = match link {
        AxisConstraint::WorldAxis(k) => {
            let to = rotation(s, target)?;
            if k > 2 {
                return Err("Ungültige Weltachse".into());
            }
            return Ok(to.map(|c| c[k as usize]));
        }
        AxisConstraint::PerpendicularToDatum(id) => {
            let d = s
                .datums
                .iter()
                .find(|d| d.id == id && !d.needs_recompute)
                .ok_or("Bezugsebene fehlt oder ist veraltet")?;
            (d.node, d.normal)
        }
        AxisConstraint::ParallelToMeasurement { report_index } => {
            let r = s
                .cylinder_measurements
                .get(report_index)
                .filter(|r| !r.needs_recompute && r.refine_converged)
                .ok_or("Referenzzylinder fehlt oder ist veraltet")?;
            (r.node, r.axis)
        }
    };
    let from = rotation(s, source)?;
    let to = rotation(s, target)?;
    let world: [f64; 3] = std::array::from_fn(|i| (0..3).map(|j| from[j][i] * local[j]).sum());
    Ok(std::array::from_fn(|i| {
        (0..3).map(|j| to[i][j] * world[j]).sum()
    }))
}

/// The append-only report table is already topologically sorted. Never clear
/// a stale bit on a historical result, even if the source is later restored.
pub(super) fn refresh(store: &SceneStore, s: &mut AppStateSnapshot) {
    let mut hashes = std::collections::HashMap::new();
    let mut current = |node| {
        *hashes
            .entry(node)
            .or_insert_with(|| geometry_hash(store, node).ok())
    };
    for d in &mut s.datums {
        d.needs_recompute |= current(d.node) != Some(d.geometry_sha256)
            || d.used.last().is_some_and(|&i| {
                !s.scene
                    .iter()
                    .any(|n| n.id == d.node && n.vertex_count > i as usize)
            });
    }
    for i in 0..s.cylinder_measurements.len() {
        let r = &s.cylinder_measurements[i];
        if r.needs_recompute {
            continue;
        }
        let stale = current(r.node) != Some(r.geometry_sha256)
            || r.axis_constraint.is_some_and(|link| {
                let Ok(a) = direction(s, r.node, link) else {
                    return true;
                };
                let len = a[0].hypot(a[1]).hypot(a[2]);
                let dot: f64 = (0..3).map(|k| a[k] * r.axis[k]).sum();
                (dot.abs() / len - 1.).abs() > 1e-12
            });
        s.cylinder_measurements[i].needs_recompute = stale;
    }
}

pub(super) fn constrain(
    s: &AppStateSnapshot,
    target: SceneNodeId,
    points: &[[f64; 3]],
    m: &mut CylinderMeasurement,
    link: Option<AxisConstraint>,
    held: Option<f32>,
) -> Result<Option<(AxisConstraint, FreeCylinderFit)>, String> {
    let Some(link) = link else {
        return Ok(None);
    };
    let axis = direction(s, target, link)?;
    if !m.refine_converged {
        return Err("Freier Vergleichsfit nicht konvergiert".into());
    }
    let free = FreeCylinderFit {
        center_mm: m.center_mm,
        axis: m.cylinder.axis,
        radius_mm: m.cylinder.radius_mm,
        rms_mm: m.sigma_mm,
    };
    gauss_fit::lock_measurement_axis(points, m, axis, held.map(f64::from))
        .map_err(|e| e.reason().to_string())?;
    Ok(Some((link, free)))
}
