//! Offline feature proposals. A label is an index into a specific, frozen point ordering.
use super::metrology::archive::geometry_hash;
use scan_api::*;
use scan_geom::gauss_fit::{self, Neighborhoods};
use scan_slam::multiscan;
use std::{collections::HashMap, sync::Arc};

pub(super) mod archive;
type V = [f64; 3];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn automatic_features_weight_the_plane_without_discarding_weak_points() {
        let mut cloud = PointCloudBuffer::default();
        for i in 0..24 {
            for j in 0..24 {
                cloud.positions.push([
                    i as f32,
                    j as f32,
                    if (i + j) % 2 == 0 { 0.02 } else { 0. },
                ]);
                cloud.normals.push([0., 0., 1.]);
            }
        }
        let mut run = |high| {
            cloud.quality = Some(
                cloud
                    .positions
                    .iter()
                    .map(|p| if (p[2] > 0.) == high { 0.9 } else { 0.01 })
                    .collect(),
            );
            let m = detect(SceneNodeId(1), &cloud).unwrap();
            let FeatureShape::Plane { point, .. } = m.regions[0].shape else {
                panic!()
            };
            point[2]
        };
        assert!(run(true) > run(false) + 0.01);
    }

    #[test]
    fn automatic_features_protect_corner_and_reject_opposed_thin_wall() {
        let mut cloud = PointCloudBuffer::default();
        for i in 0..24 {
            for j in 0..24 {
                let x = i as f32 * 0.3;
                let y = j as f32 * 0.3;
                cloud.positions.extend([[x, y, 0.], [0., y, x], [x, 0., y]]);
                cloud
                    .normals
                    .extend([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]]);
            }
        }
        let map = detect(SceneNodeId(1), &cloud).unwrap();
        assert_eq!(map.regions.len(), 3);
        assert!(map.labels[..72].iter().all(|l| *l == 0));
        for (i, p) in cloud.positions.iter_mut().enumerate() {
            let j = i / 3;
            *p = [(j % 24) as f32, (j / 24) as f32, (i % 3) as f32 * 0.04];
            cloud.normals[i] = if i % 3 == 1 {
                [0., 0., -1.]
            } else {
                [0., 0., 1.]
            };
        }
        assert!(detect(SceneNodeId(1), &cloud).is_err());
    }
}
fn dot(a: V, b: V) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}
fn sub(a: V, b: V) -> V {
    std::array::from_fn(|k| a[k] - b[k])
}
fn unit(v: V) -> V {
    let l = dot(v, v).sqrt();
    if l > 1e-8 && l.is_finite() {
        v.map(|x| x / l)
    } else {
        [0.; 3]
    }
}

fn fit(
    p: &[V],
    n: &[V],
    indices: &[u32],
    tol: f64,
    weights: Option<&[f64]>,
) -> Option<FeatureRegion> {
    let count = indices.len();
    let plane = match weights {
        Some(w) => gauss_fit::fit_plane_weighted(p, indices, w),
        None => gauss_fit::fit_plane(p, indices),
    };
    if let Ok((plane, stats)) = plane
        && stats.rms_mm <= tol
        && indices.iter().all(|&i| {
            dot(plane.normal, n[i as usize]).abs() > 0.94
                && dot(sub(p[i as usize], plane.point), plane.normal).abs() <= 4. * tol
        })
    {
        return Some(FeatureRegion {
            count,
            rms_mm: stats.rms_mm,
            shape: FeatureShape::Plane {
                point: plane.point,
                normal: plane.normal,
            },
        });
    }
    let opts = gauss_fit::MeasureOptions {
        sigma_factor: 0.,
        ..Default::default()
    };
    let c = gauss_fit::measure_cylinder_on_indices(p, n, indices, &opts).ok()?;
    if !c.refine_converged
        || c.uncertainty.poorly_determined
        || c.coverage_deg < 100.
        || c.stats.rms_mm > tol
        || c.used.len() != count
    {
        return None;
    }
    let m = if let Some(w) = weights {
        let (m, info) = gauss_fit::refine_cylinder_weighted(p, indices, c.cylinder, 50, w).ok()?;
        if !info.converged {
            return None;
        }
        m
    } else {
        c.cylinder
    };
    let mut ss = 0.;
    for &i in indices {
        let d = sub(p[i as usize], m.point);
        let radial = sub(d, m.axis.map(|v| v * dot(d, m.axis)));
        ss += (dot(radial, radial).sqrt() - m.radius_mm).powi(2);
        if dot(unit(radial), n[i as usize]).abs() < 0.93
            || (dot(radial, radial).sqrt() - m.radius_mm).abs() > 4. * tol
        {
            return None;
        }
    }
    let rms_mm = (ss / count as f64).sqrt();
    if !rms_mm.is_finite() || rms_mm > tol {
        return None;
    }
    Some(FeatureRegion {
        count,
        rms_mm,
        shape: FeatureShape::Cylinder {
            point: m.point,
            axis: m.axis,
            radius: m.radius_mm,
        },
    })
}

pub(super) fn detect(source: SceneNodeId, cloud: &PointCloudBuffer) -> Result<FeatureMap, String> {
    let size = cloud.positions.len();
    if !(30..=u32::MAX as usize).contains(&size)
        || cloud.positions.iter().flatten().any(|x| !x.is_finite())
    {
        return Err("Mindestens 30 gültige Punkte erforderlich".into());
    }
    let p: Vec<_> = cloud.positions.iter().map(|a| a.map(f64::from)).collect();
    let weights = cloud
        .quality
        .as_ref()
        .map(|q| q.iter().copied().map(f64::from).collect::<Vec<_>>());
    if weights
        .as_ref()
        .is_some_and(|w| w.len() != size || w.iter().any(|q| !(0.0..=1.0).contains(q)))
    {
        return Err("Ungültige geometrische Qualität".into());
    }
    let grid = Neighborhoods::build(&p);
    let d = grid.spacing_mm;
    if d <= 1e-6 {
        return Err("Punktabstand nicht bestimmbar".into());
    }
    let link = grid.link_mm.clamp(1.6 * d, 4. * d);
    let mut n: Vec<_> = cloud
        .normals
        .iter()
        .take(size)
        .map(|a| unit(a.map(f64::from)))
        .collect();
    if n.len() != size || n.iter().all(|v| *v == [0.; 3]) {
        n = multiscan::estimate_normals_diagnostic(&p, link * 1.3)
            .into_iter()
            .map(|s| {
                if s.kind == multiscan::NormalEstimateKind::Pca {
                    unit(s.normal)
                } else {
                    [0.; 3]
                }
            })
            .collect();
    }
    // Reject mixed neighborhoods and open boundaries before growing components.
    let mut interior = vec![false; size];
    for (i, &pos) in p.iter().enumerate() {
        if weights.as_ref().is_some_and(|w| w[i] == 0.) {
            continue;
        }
        let mut count = 0;
        let mut mixed = false;
        let mut sum = [0.; 3];
        grid.for_each_within(&p, pos, link, &mut |j| {
            let j = j as usize;
            if i == j || weights.as_ref().is_some_and(|w| w[j] == 0.) {
                return;
            }
            if dot(n[i], n[j]) < 0.86 {
                mixed = true;
                return;
            }
            let v = unit(sub(p[j], pos));
            if dot(v, n[i]).abs() > 0.35 {
                return;
            }
            for k in 0..3 {
                sum[k] += v[k];
            }
            count += 1;
        });
        interior[i] = !mixed && count >= 5 && dot(sum, sum).sqrt() < 0.48 * count as f64;
    }
    let mut components = Vec::new();
    for seed in 0..size {
        if !interior[seed] {
            continue;
        }
        interior[seed] = false;
        let mut ids = vec![seed as u32];
        let mut head = 0;
        while head < ids.len() {
            let i = ids[head] as usize;
            head += 1;
            grid.for_each_within(&p, p[i], link, &mut |j| {
                let k = j as usize;
                if !interior[k] || dot(n[i], n[k]) < 0.955 {
                    return;
                }
                let v = sub(p[k], p[i]);
                let h = dot(v, v).sqrt() * 0.22;
                if dot(v, n[i]).abs() <= h && dot(v, n[k]).abs() <= h {
                    interior[k] = false;
                    ids.push(j);
                }
            });
        }
        if ids.len() >= 30 {
            components.push(ids);
        }
    }
    components.sort_by_key(|ids| std::cmp::Reverse(ids.len()));
    let mut labels = vec![0u8; size];
    let mut regions = vec![];
    for ids in components {
        if let Some(region) = fit(
            &p,
            &n,
            &ids,
            (0.12 * d).clamp(0.003, 0.06),
            weights.as_deref(),
        ) {
            regions.push(region);
            for i in ids {
                labels[i as usize] = regions.len() as u8;
            }
            if regions.len() == 64 {
                break;
            }
        }
    }
    if regions.is_empty() {
        return Err("Keine sicher gestützte Ebene oder Zylinderwand gefunden".into());
    }
    Ok(FeatureMap {
        source,
        hash: geometry_hash(&cloud.positions, &cloud.normals),
        regions,
        labels: labels.into(),
    })
}

pub(super) fn validate(map: &FeatureMap, r: FeatureRecipe) -> Result<(), String> {
    if r.source != map.source
        || r.hash != map.hash
        || !(0.2..=2.).contains(&r.import_mm)
        || !(0.001..=0.1).contains(&r.limit_mm)
        || !(0.0..=1.).contains(&r.plane_strength)
        || !(0.0..=1.).contains(&r.cylinder_strength)
        || !map.regions.iter().enumerate().any(|(i, f)| {
            r.disabled & (1u64 << i) == 0
                && match f.shape {
                    FeatureShape::Plane { .. } => r.plane_strength > 0.,
                    FeatureShape::Cylinder { .. } => r.cylinder_strength > 0.,
                }
        })
    {
        return Err("Feature-Auswahl prüfen – mindestens eine aktive Fläche erforderlich".into());
    }
    Ok(())
}

pub(super) struct Plan(pub Arc<FeatureMap>, pub FeatureRecipe);
impl Plan {
    pub fn new(
        state: &AppStateSnapshot,
        cloud: &PointCloudBuffer,
        r: FeatureRecipe,
    ) -> Result<Self, String> {
        let map = state
            .feature_maps
            .iter()
            .find(|m| m.source == r.source)
            .ok_or("Zuerst Features erkennen")?;
        validate(map, r)?;
        if cloud.positions.len() != map.labels.len()
            || geometry_hash(&cloud.positions, &cloud.normals) != r.hash
        {
            return Err("Quelle geändert – Features neu erkennen".into());
        }
        Ok(Self(map.clone(), r))
    }

    pub fn apply(
        &self,
        reference: &scan_geom::RepairMesh,
        mesh: &mut scan_geom::RepairMesh,
        cloud: &PointCloudBuffer,
        voxel: f32,
        budget: f32,
    ) -> Result<(), String> {
        let Self(map, recipe) = self;
        let reach = 1.5 * voxel;
        let key = |p: [f32; 3]| p.map(|x| (x / reach).floor() as i64);
        let mut grid = HashMap::<_, Vec<usize>>::new();
        for (i, &p) in cloud.positions.iter().enumerate() {
            grid.entry(key(p)).or_default().push(i);
        }
        let normals =
            scan_geom::recompute_normals_mixed(&mesh.positions, &mesh.tri_faces, &mesh.quad_faces);
        let mut moved = 0;
        for (p, n) in mesh.positions.iter_mut().zip(normals) {
            let [x, y, z] = key(*p);
            let mut best = reach * reach;
            let mut label = 0;
            for i in x.saturating_sub(1)..=x.saturating_add(1) {
                for j in y.saturating_sub(1)..=y.saturating_add(1) {
                    for k in z.saturating_sub(1)..=z.saturating_add(1) {
                        if let Some(ids) = grid.get(&[i, j, k]) {
                            for &id in ids {
                                let d = (0..3)
                                    .map(|a| (p[a] - cloud.positions[id][a]).powi(2))
                                    .sum::<f32>();
                                if d < best {
                                    best = d;
                                    label = map.labels[id];
                                }
                            }
                        }
                    }
                }
            }
            if label == 0 {
                continue;
            }
            let idx = (label - 1) as usize;
            if let Some((after, direction, error)) = recipe.proposal(map, idx, *p)
                && error.abs() < reach
                && dot(n.map(f64::from), direction).abs() > 0.92
            {
                *p = after;
                moved += 1;
            }
        }
        if moved == 0 {
            return Err("Keine passende Netzfläche – Auflösung oder Auswahl prüfen".into());
        }
        scan_geom::safety::validate_stage(reference, reference, mesh, budget, false).map(|_| ())
    }
}
