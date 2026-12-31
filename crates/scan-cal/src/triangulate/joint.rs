//! Two-view refinement with the measured primary scanline held fixed.
use super::*;

pub(crate) fn secondary_hit(
    plane: &LaserPlane,
    cal: &ScannerCalibration,
    u: f64,
    v: f64,
) -> Option<[f64; 3]> {
    let ray = undistort_pixel(u, v, &cal.ir2_intrinsics, &cal.ir2_distortion);
    let inv = cal.ir1_to_ir2.inverse();
    let o = inv.translation;
    let d = inv.rotation.map(|r| r[0] * ray[0] + r[1] * ray[1] + r[2]);
    // Substitute X = o + t*d into the IR1 sheet, including the cross term.
    let local = LaserPlane {
        b: plane.b + 2. * plane.cy2 * o[1],
        d: plane.d + plane.a * o[0] + plane.b * o[1] + plane.c * o[2] + plane.cy2 * o[1] * o[1],
        ..*plane
    };
    let offset = intersect_ray_plane(d, &local)?;
    Some(std::array::from_fn(|i| o[i] + offset[i]))
}

pub(crate) fn refine(
    original: TriangulatedLaserPoint,
    plane: &LaserPlane,
    cal: &ScannerCalibration,
    u1: f64,
    u2: f64,
    v2: f64,
) -> Option<(TriangulatedLaserPoint, [f64; 4])> {
    let v1 = original.row as f64;
    // A coincident centre or a baseline along the primary ray provides
    // no independent parallax. Do not shift such a legacy measurement.
    let o = cal.ir1_to_ir2.inverse().translation;
    let [x, y, z] = original.point_mm;
    if (o[0] - x / z * o[2]).hypot(o[1] - y / z * o[2]) < 1e-6 * z {
        return None;
    }
    let project = |p| {
        let a = project_point(p, &cal.ir1_intrinsics, &cal.ir1_distortion)?;
        let b = project_point(
            cal.ir1_to_ir2.transform_point(p),
            &cal.ir2_intrinsics,
            &cal.ir2_distortion,
        )?;
        Some([a.0, a.1, b.0, b.1])
    };
    let second = secondary_hit(plane, cal, u2, v2)?;
    // Near grazing incidence, even subpixel agreement can conceal a
    // different depth branch. Only fit locally consistent intersections.
    if (second[2] - z).abs() > 0.1 * z {
        return None;
    }
    let end = project(second)?;
    let delta = end[0] - u1;
    if !(1e-7..=1.5).contains(&delta.abs()) || (end[1] - v1).abs() > 0.5 {
        return None;
    }
    let target = [u1, v1, u2, v2];
    let errors = |pixels: [f64; 4]| -> [f64; 4] { std::array::from_fn(|i| pixels[i] - target[i]) };
    let norm2 = |r: [f64; 4]| r.iter().map(|x| x * x).sum::<f64>();
    let start = project(original.point_mm)?;
    let on_row = |t: f64| {
        triangulate_laser_pixel(
            u1 + t * delta,
            v1,
            &cal.ir1_intrinsics,
            &cal.ir1_distortion,
            plane,
        )
    };
    // The second hit need not be exactly on the primary scanline. Project
    // the constrained endpoint for the Jacobian, not the unconstrained hit.
    let end = project(on_row(1.)?)?;
    // Bound the fit by the range explored by Huber IRLS. Ranking discrete
    // iterates by unweighted SSE jumps when two scores cross. Instead solve
    // the secant least-squares problem continuously inside that range.
    let j: [f64; 4] = std::array::from_fn(|i| end[i] - start[i]);
    let curvature = norm2(j);
    if curvature < 1e-14 {
        return None;
    }
    let optimum = -j.iter().zip(errors(start)).map(|(a, b)| a * b).sum::<f64>() / curvature;
    let mut t = 0.5_f64;
    let (mut lo, mut hi) = (t, t);
    for _ in 0..3 {
        let residual = errors(project(on_row(t)?)?);
        let mut gradient = 0.;
        let mut weighted = 0.;
        for i in 0..4 {
            let weight = 0.35 / residual[i].abs().max(0.35);
            gradient += weight * j[i] * residual[i];
            weighted += weight * j[i] * j[i];
        }
        if weighted < 1e-14 {
            break;
        }
        t = (t - gradient / weighted).clamp(0., 1.);
        lo = lo.min(t);
        hi = hi.max(t);
    }
    // Re-intersect the actual curved sheet and retain the original guard.
    let p = on_row(optimum.clamp(lo, hi))?;
    let pixels = project(p)?;
    let score = norm2(errors(pixels));
    let fit = TriangulatedLaserPoint {
        point_mm: p,
        match_error_px: (score * 0.5).sqrt() as f32,
        ..original
    };
    (score < norm2(errors(start))).then_some((fit, pixels))
}
