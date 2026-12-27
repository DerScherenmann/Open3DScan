//! Search in source coordinates. A second seed adds support, never a second vote.
use scan_geom::gauss_fit::{self as fit, Neighborhoods};
type V = [f64; 3];
fn dot(a: V, b: V) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}
fn delta(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dist2(a: V, b: V) -> f64 {
    let d = delta(a, b);
    dot(d, d)
}
fn parallel(a: V, b: V) -> bool {
    let n = dot(a, a) * dot(b, b);
    n > 1e-16 && dot(a, b).powi(2) > 0.88 * 0.88 * n
}

enum Model {
    Flat(fit::Plane),
    Wall(fit::Cylinder),
}
impl Model {
    fn accepts(&self, p: V, n: V, band: f64) -> bool {
        match self {
            Self::Flat(m) => {
                dot(delta(p, m.point), m.normal).abs() <= band && parallel(n, m.normal)
            }
            Self::Wall(m) => {
                let d = delta(p, m.point);
                let z = dot(d, m.axis);
                let radial = std::array::from_fn(|i| d[i] - z * m.axis[i]);
                (dot(radial, radial).sqrt() - m.radius_mm).abs() <= band && parallel(n, radial)
            }
        }
    }
}

pub(super) fn select(
    pts: &[V],
    normals: &[V],
    seeds: &[[f32; 3]],
    automatic: u8,
    plane: bool,
) -> Result<Vec<u32>, String> {
    if pts.len() < 3 || pts.len() != normals.len() || pts.iter().flatten().any(|v| !v.is_finite()) {
        return Err("Messpunkte mit Flächennormalen erforderlich".into());
    }
    let nearest = |p: [f32; 3]| {
        let p = p.map(f64::from);
        (0..pts.len())
            .min_by(|&a, &b| dist2(p, pts[a]).total_cmp(&dist2(p, pts[b])))
            .unwrap()
    };
    let first = nearest(seeds[0]);
    let grid = Neighborhoods::build(pts);
    let link = grid.link_mm.max(0.001);
    let (model, mut indices, rms) = if plane {
        let mut patch = Vec::new();
        grid.for_each_within(pts, pts[first], link * 4., &mut |i| {
            let j = i as usize;
            if parallel(normals[first], normals[j])
                && dot(delta(pts[j], pts[first]), normals[first]).abs() < link * 0.35
            {
                patch.push(i)
            }
        });
        let (m, stats) = fit::fit_plane(pts, &patch).map_err(|e| e.reason().to_string())?;
        (Model::Flat(m), patch, stats.rms_mm)
    } else {
        let m = fit::measure_cylinder_from_seed(pts, normals, first as u32, &Default::default())
            .map_err(|e| e.reason().to_string())?;
        (Model::Wall(m.cylinder), m.region, m.sigma_mm)
    };
    if !plane && seeds.len() == 1 && automatic == 0 {
        return Ok(indices);
    }
    let band = (4. * rms).clamp(0.01, 0.25);
    let compatible = |i: usize| model.accepts(pts[i], normals[i], band);
    if plane {
        indices.retain(|&i| compatible(i as usize));
    }
    let mut seen = vec![false; pts.len()];
    for &i in &indices {
        seen[i as usize] = true;
    }
    let mut centers = vec![first];
    // Always check against the original free surface. A chain of neighbouring
    // patches must not walk across a fillet to a different face.
    let mut extend = |seed: usize, seen: &mut [bool]| {
        let mut patch = Vec::new();
        grid.for_each_within(pts, pts[seed], link * 4., &mut |i| {
            if compatible(i as usize) {
                patch.push(i);
            }
        });
        if patch.len() < 6 {
            return false;
        }
        for i in patch {
            if !std::mem::replace(&mut seen[i as usize], true) {
                indices.push(i);
            }
        }
        true
    };
    for &p in seeds.iter().skip(1) {
        let i = nearest(p);
        if !seen[i] && (!compatible(i) || !extend(i, &mut seen)) {
            return Err("Suchpunkt liegt nicht auf derselben Fläche".into());
        }
        centers.push(i);
    }
    if automatic > 0 {
        // Farthest-point sampling on real compatible measurements, no generated points.
        let mut candidates: Vec<_> = (0..pts.len())
            .filter(|&i| !seen[i] && compatible(i))
            .map(|i| {
                let gap = centers
                    .iter()
                    .map(|&j| dist2(pts[i], pts[j]))
                    .fold(f64::INFINITY, f64::min);
                (i, gap)
            })
            .collect();
        for _ in 0..automatic {
            let Some(&(i, _)) = candidates.iter().max_by(|a, b| a.1.total_cmp(&b.1)) else {
                break;
            };
            extend(i, &mut seen);
            candidates.retain_mut(|(j, d)| {
                *d = d.min(dist2(pts[*j], pts[i]));
                *j != i && !seen[*j]
            });
        }
    }
    indices.sort_unstable();
    indices.dedup();
    Ok(indices)
}
