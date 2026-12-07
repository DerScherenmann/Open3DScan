//! Pro metrology & reverse-engineering algorithms: CAD primitive fitting (plane, sphere),
//! 3-2-1 datum alignment, signed deviation statistics, and 2D cross-section slicing.

use crate::math::{Pose3, cross, dot, norm, normalize, solve_linear, sub};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FittedPlane {
    pub normal: [f64; 3],
    pub d: f64,
    pub rms_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FittedSphere {
    pub center: [f64; 3],
    pub radius_mm: f64,
    pub rms_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeviationStats {
    pub min_mm: f64,
    pub max_mm: f64,
    pub mean_mm: f64,
    pub rms_mm: f64,
    pub in_tolerance_ratio: f64,
}

/// Fit a least-squares sphere `(center, radius)` to 3D points via algebraic linear system.
pub fn fit_sphere_least_squares(points: &[[f64; 3]]) -> Option<FittedSphere> {
    if points.len() < 4 {
        return None;
    }
    // Solve [2x, 2y, 2z, 1] . [cx, cy, cz, c] = x^2 + y^2 + z^2
    let mut ata = [[0.0f64; 4]; 4];
    let mut atb = [0.0f64; 4];
    for p in points {
        let row = [2.0 * p[0], 2.0 * p[1], 2.0 * p[2], 1.0];
        let rhs = dot(*p, *p);
        for i in 0..4 {
            atb[i] += row[i] * rhs;
            for j in 0..4 {
                ata[i][j] += row[i] * row[j];
            }
        }
    }
    let sol = solve_linear(ata, atb)?;
    let center = [sol[0], sol[1], sol[2]];
    let r2 = sol[3] + dot(center, center);
    if r2 <= 0.0 {
        return None;
    }
    let radius_mm = r2.sqrt();
    let rms_mm = (points
        .iter()
        .map(|p| (norm(sub(*p, center)) - radius_mm).powi(2))
        .sum::<f64>()
        / points.len() as f64)
        .sqrt();
    Some(FittedSphere {
        center,
        radius_mm,
        rms_mm,
    })
}

/// Compute a 3-2-1 datum alignment transform placing:
/// - Primary plane normal along `+Z`
/// - Secondary line direction (projected onto primary plane) along `+X`
/// - Tertiary point at the origin `[0, 0, 0]`
pub fn datum_align_321(
    primary_normal: [f64; 3],
    secondary_dir: [f64; 3],
    origin_point: [f64; 3],
) -> Option<Pose3> {
    let z_axis = normalize(primary_normal);
    if norm(z_axis) < 0.5 {
        return None;
    }
    let proj = sub(secondary_dir, crate::math::scale(z_axis, dot(secondary_dir, z_axis)));
    let x_axis = normalize(proj);
    if norm(x_axis) < 0.5 {
        return None;
    }
    let y_axis = normalize(cross(z_axis, x_axis));

    let r = [x_axis, y_axis, z_axis];
    let t = crate::math::scale(crate::math::mat3_mul_vec(&r, origin_point), -1.0);
    Some(Pose3 { r, t })
}

/// Compute signed point-to-plane deviations and summary metrology stats.
pub fn compute_plane_deviations(
    points: &[[f64; 3]],
    plane_normal: [f64; 3],
    plane_d: f64,
    tolerance_mm: f64,
) -> (Vec<f32>, DeviationStats) {
    let n = normalize(plane_normal);
    let mut devs = Vec::with_capacity(points.len());
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    let mut sum = 0.0;
    let mut sq_sum = 0.0;
    let mut in_tol = 0usize;

    for p in points {
        let d = dot(n, *p) + plane_d;
        devs.push(d as f32);
        min_v = min_v.min(d);
        max_v = max_v.max(d);
        sum += d;
        sq_sum += d * d;
        if d.abs() <= tolerance_mm {
            in_tol += 1;
        }
    }
    let count = points.len().max(1) as f64;
    let stats = DeviationStats {
        min_mm: if points.is_empty() { 0.0 } else { min_v },
        max_mm: if points.is_empty() { 0.0 } else { max_v },
        mean_mm: sum / count,
        rms_mm: (sq_sum / count).sqrt(),
        in_tolerance_ratio: in_tol as f64 / count,
    };
    (devs, stats)
}

/// Slice a point cloud within `half_thickness_mm` of a plane and project onto 2D `(u, v)` slice coordinates.
pub fn slice_cross_section_2d(
    points: &[[f64; 3]],
    plane_normal: [f64; 3],
    plane_offset_mm: f64,
    half_thickness_mm: f64,
) -> Vec<[f64; 2]> {
    let z = normalize(plane_normal);
    if norm(z) < 0.5 {
        return Vec::new();
    }
    let up = if z[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let x = normalize(cross(up, z));
    let y = normalize(cross(z, x));

    let mut out = Vec::new();
    for p in points {
        let dist = dot(*p, z) - plane_offset_mm;
        if dist.abs() <= half_thickness_mm {
            out.push([dot(*p, x), dot(*p, y)]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fits_exact_sphere_and_slices_equator() {
        let c = [10.0, -5.0, 250.0];
        let r = 25.0;
        let mut pts = Vec::new();
        for i in 0..20 {
            let theta = (i as f64 / 20.0) * std::f64::consts::TAU;
            for j in 1..10 {
                let phi = (j as f64 / 10.0) * std::f64::consts::PI;
                pts.push([
                    c[0] + r * phi.sin() * theta.cos(),
                    c[1] + r * phi.sin() * theta.sin(),
                    c[2] + r * phi.cos(),
                ]);
            }
        }
        let fit = fit_sphere_least_squares(&pts).unwrap();
        assert!((fit.radius_mm - r).abs() < 1e-6);
        assert!(fit.rms_mm < 1e-6);

        let slice = slice_cross_section_2d(&pts, [0.0, 0.0, 1.0], 250.0, 1.0);
        assert!(!slice.is_empty());
    }
}
