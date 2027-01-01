//! Pro metrology & reverse-engineering algorithms: CAD primitive fitting (plane, sphere),
//! 3-2-1 datum alignment, signed deviation statistics, and 2D cross-section slicing.

use crate::math::{
    Pose3, add, cross, dot, exp_so3, mat3_mul, mat3_mul_vec, norm, normalize, scale, solve_linear,
    sub,
};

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
    let proj = sub(
        secondary_dir,
        crate::math::scale(z_axis, dot(secondary_dir, z_axis)),
    );
    let x_axis = normalize(proj);
    if norm(x_axis) < 0.5 {
        return None;
    }
    let y_axis = normalize(cross(z_axis, x_axis));

    let r = [x_axis, y_axis, z_axis];
    let t = scale(mat3_mul_vec(&r, origin_point), -1.0);
    Some(Pose3 { r, t })
}

/// Symmetric 3×3 Jacobi eigendecomposition returning eigenvalues and unit eigenvectors
/// sorted in **descending** eigenvalue order `[(lambda_0, v_0), (lambda_1, v_1), (lambda_2, v_2)]`.
pub(crate) fn eigen_sym3_desc(mut a: [[f64; 3]; 3]) -> [(f64, [f64; 3]); 3] {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..20 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let apq = a[p][q];
            if apq.abs() < 1e-12 {
                continue;
            }
            let tau = (a[q][q] - a[p][p]) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;

            let app = a[p][p];
            let aqq = a[q][q];
            a[p][p] = app - t * apq;
            a[q][q] = aqq + t * apq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;

            for r in 0..3 {
                if r != p && r != q {
                    let arp = a[r][p];
                    let arq = a[r][q];
                    a[r][p] = c * arp - s * arq;
                    a[p][r] = a[r][p];
                    a[r][q] = s * arp + c * arq;
                    a[q][r] = a[r][q];
                }
            }
            for row in &mut v {
                let vp = row[p];
                let vq = row[q];
                row[p] = c * vp - s * vq;
                row[q] = s * vp + c * vq;
            }
        }
    }
    let mut eigs = [
        (a[0][0], normalize([v[0][0], v[1][0], v[2][0]])),
        (a[1][1], normalize([v[0][1], v[1][1], v[2][1]])),
        (a[2][2], normalize([v[0][2], v[1][2], v[2][2]])),
    ];
    eigs.sort_by(|x, y| y.0.total_cmp(&x.0));
    eigs
}

fn principal_axes(points: &[[f64; 3]]) -> Option<[(f64, [f64; 3]); 3]> {
    if points.len() < 3 {
        return None;
    }
    let mut mean = [0.0; 3];
    for p in points {
        mean = add(mean, *p);
    }
    mean = scale(mean, 1.0 / points.len() as f64);

    let mut cov = [[0.0f64; 3]; 3];
    for p in points {
        let d = sub(*p, mean);
        for i in 0..3 {
            for j in 0..3 {
                cov[i][j] += d[i] * d[j];
            }
        }
    }

    Some(eigen_sym3_desc(cov))
}

fn rotated_bounds(points: &[[f64; 3]], r: [[f64; 3]; 3]) -> ([f64; 3], [f64; 3]) {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for p in points {
        let rp = mat3_mul_vec(&r, *p);
        for k in 0..3 {
            mn[k] = mn[k].min(rp[k]);
            mx[k] = mx[k].max(rp[k]);
        }
    }

    (mn, mx)
}

/// CAD frame: longest principal axis along X, thinnest along Z.
pub fn auto_align_to_xy(points: &[[f64; 3]], place_on_xy: bool, center_xy: bool) -> Option<Pose3> {
    let eigs = principal_axes(points)?;
    let mut x = eigs[0].1;
    let mut z = eigs[2].1;
    if x[0] < 0. {
        x = scale(x, -1.);
    }
    if z[2] < 0. {
        z = scale(z, -1.);
    }
    let y = normalize(cross(z, x));
    let r = [normalize(cross(y, z)), y, z];
    let (mn, mx) = rotated_bounds(points, r);
    let mut t = [0.; 3];
    if center_xy {
        t[0] = -0.5 * (mn[0] + mx[0]);
        t[1] = -0.5 * (mn[1] + mx[1]);
    }
    t[2] = if place_on_xy {
        -mn[2]
    } else {
        -0.5 * (mn[2] + mx[2])
    };
    Some(Pose3 { r, t })
}

/// P0→P1 defines X. Orient the normal toward world +Z (vertical: use pick
/// winding), then apply the explicit flip. Never infer up from the cloud.
pub fn align_plane_to_xy(
    points: &[[f64; 3]],
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    flip_up: bool,
    center_xy: bool,
) -> Option<Pose3> {
    let edge = sub(p1, p0);
    let n = cross(edge, sub(p2, p0));
    if !norm(n).is_finite() || norm(n) < 1e-6 || norm(edge) < 1e-6 {
        return None;
    }
    let mut z = normalize(n);
    if (z[2] < 0.) != flip_up {
        z = scale(z, -1.);
    }
    let y = normalize(cross(z, normalize(edge)));
    let r = [normalize(cross(y, z)), y, z];
    let mut t = scale(mat3_mul_vec(&r, p0), -1.);
    if center_xy && !points.is_empty() {
        let (mn, mx) = rotated_bounds(points, r);
        t[0] = -0.5 * (mn[0] + mx[0]);
        t[1] = -0.5 * (mn[1] + mx[1]);
    }
    Some(Pose3 { r, t })
}

/// Automatically align a scanned object into the world CAD coordinate system via PCA:
/// - Largest extent along `+X`, second largest along `+Z`, thinnest (height) along `+Y`.
/// - If `center_xz` is true, centers the object so the Y axis passes through its X/Z midpoint.
/// - If `place_on_xz` is true, translates Y so the lowest point rests flush on the X-Z plane (`Y = 0`);
///   otherwise centers Y at `0`.
pub fn auto_align_to_coord_system(
    points: &[[f64; 3]],
    place_on_xz: bool,
    center_xz: bool,
) -> Option<Pose3> {
    let eigs = principal_axes(points)?;
    let mut x_axis = eigs[0].1;
    let mut y_axis = eigs[2].1;

    // Keep +Y in the upper hemisphere when possible to avoid unnecessary 180° flips.
    if y_axis[1] < 0.0 {
        y_axis = scale(y_axis, -1.0);
    }
    // Keep +X pointing generally toward +X when possible for deterministic orientation.
    if x_axis[0] < 0.0 {
        x_axis = scale(x_axis, -1.0);
    }
    // Enforce right-handed orthonormal basis: x × y = z.
    let z_axis = normalize(cross(x_axis, y_axis));
    x_axis = normalize(cross(y_axis, z_axis));

    let r = [x_axis, y_axis, z_axis];

    let (mn, mx) = rotated_bounds(points, r);

    let tx = if center_xz {
        -0.5 * (mn[0] + mx[0])
    } else {
        0.0
    };
    let ty = if place_on_xz {
        -mn[1]
    } else {
        -0.5 * (mn[1] + mx[1])
    };
    let tz = if center_xz {
        -0.5 * (mn[2] + mx[2])
    } else {
        0.0
    };

    Some(Pose3 { r, t: [tx, ty, tz] })
}

/// Align an object so the plane defined by 3 picked points `(p0, p1, p2)` sits flat on the
/// world X-Z plane (`Y = 0`), with `+X` aligned along `p0 -> p1` and the object optionally
/// centered on the Y axis (`center_x = 0, center_z = 0`).
///
/// Automatically orients `+Y` toward the side containing the bulk of `points`; set `flip_up`
/// to invert `+Y` / `-Y`.
pub fn align_plane_to_xz(
    points: &[[f64; 3]],
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    flip_up: bool,
    center_xz: bool,
) -> Option<Pose3> {
    let raw_n = cross(sub(p1, p0), sub(p2, p0));
    if norm(raw_n) < 1e-6 {
        return None;
    }
    let mut y_axis = normalize(raw_n);

    // Orient y_axis toward the side where the object's centroid lies.
    if !points.is_empty() {
        let mut mean = [0.0; 3];
        for p in points {
            mean = add(mean, *p);
        }
        mean = scale(mean, 1.0 / points.len() as f64);
        if dot(sub(mean, p0), y_axis) < 0.0 {
            y_axis = scale(y_axis, -1.0);
        }
    }
    if flip_up {
        y_axis = scale(y_axis, -1.0);
    }

    let edge = sub(p1, p0);
    let edge_proj = sub(edge, scale(y_axis, dot(edge, y_axis)));
    let x_axis = if norm(edge_proj) > 1e-6 {
        normalize(edge_proj)
    } else {
        let fallback = if y_axis[0].abs() < 0.9 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        normalize(sub(fallback, scale(y_axis, dot(fallback, y_axis))))
    };
    let z_axis = normalize(cross(x_axis, y_axis));
    let r = [x_axis, y_axis, z_axis];

    let rp0 = mat3_mul_vec(&r, p0);
    let (mn, mx) = rotated_bounds(points, r);

    let (tx, tz) = if center_xz && !points.is_empty() {
        (-0.5 * (mn[0] + mx[0]), -0.5 * (mn[2] + mx[2]))
    } else {
        (-rp0[0], -rp0[2])
    };
    let ty = -rp0[1];

    Some(Pose3 { r, t: [tx, ty, tz] })
}

/// Build an SE(3) rigid transform rotating by Euler angles `rot_deg` `(rx, ry, rz)` around
/// `pivot`, followed by translation `translate_mm`.
pub fn pose_from_euler_deg_and_translation(
    rot_deg: [f64; 3],
    translate_mm: [f64; 3],
    pivot: [f64; 3],
) -> Pose3 {
    let rx = exp_so3([rot_deg[0].to_radians(), 0.0, 0.0]);
    let ry = exp_so3([0.0, rot_deg[1].to_radians(), 0.0]);
    let rz = exp_so3([0.0, 0.0, rot_deg[2].to_radians()]);
    let r = mat3_mul(&rz, &mat3_mul(&ry, &rx));
    let r_pivot = mat3_mul_vec(&r, pivot);
    let t = add(sub(pivot, r_pivot), translate_mm);
    Pose3 { r, t }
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

    #[test]
    fn auto_align_places_tilted_box_on_xz_and_centers_y_axis() {
        // Create a controller-like box (150 x 40 x 90 mm) tilted arbitrarily and offset
        let rot = exp_so3([0.5, -0.7, 0.3]);
        let offset = [120.0, -80.0, 300.0];
        let mut pts = Vec::new();
        for ix in 0..8 {
            for iy in 0..4 {
                for iz in 0..6 {
                    let local = [
                        (ix as f64 / 7.0) * 150.0,
                        (iy as f64 / 3.0) * 40.0,
                        (iz as f64 / 5.0) * 90.0,
                    ];
                    let p = add(mat3_mul_vec(&rot, local), offset);
                    pts.push(p);
                }
            }
        }
        let pose = auto_align_to_coord_system(&pts, true, true).unwrap();
        let mut mn = [f64::INFINITY; 3];
        let mut mx = [f64::NEG_INFINITY; 3];
        for p in &pts {
            let q = pose.transform_point(*p);
            for k in 0..3 {
                mn[k] = mn[k].min(q[k]);
                mx[k] = mx[k].max(q[k]);
            }
        }
        assert!(
            mn[1].abs() < 1e-6,
            "min_y should sit on X-Z plane: {}",
            mn[1]
        );
        assert!(
            ((mn[0] + mx[0]) * 0.5).abs() < 1e-6,
            "X should be centered around Y axis"
        );
        assert!(
            ((mn[2] + mx[2]) * 0.5).abs() < 1e-6,
            "Z should be centered around Y axis"
        );
        // Extent along X > Z > Y
        assert!((mx[0] - mn[0]) > (mx[2] - mn[2]));
        assert!((mx[2] - mn[2]) > (mx[1] - mn[1]));
    }

    #[test]
    fn xy_plane_uses_world_up_not_winding_or_centroid() {
        let a = [1., 2., 4.];
        let b = [5., 2., 4.];
        let c = [1., -2., 6.];
        let below = [1., 2., -10.];
        for (u, v) in [(b, c), (c, b)] {
            for flip in [false, true] {
                let pose = align_plane_to_xy(&[a, b, c, below], a, u, v, flip, false).unwrap();
                assert_eq!(pose.r[2][2] < 0., flip);
                assert_eq!(pose.transform_point(below)[2] > 0., flip);
                assert_eq!(pose.transform_point(a), [0.; 3]);
                assert!(pose.transform_point(u)[0] > 3.99);
                assert!(pose.transform_point(v)[2].abs() < 1e-8);
                assert!(dot(cross(pose.r[0], pose.r[1]), pose.r[2]) > 0.99999);
            }
        }
    }

    #[test]
    fn xy_pca_places_shortest_extent_on_z() {
        let pts = [[1., 2., 4.], [9., 2., 4.], [1., 6., 4.], [9., 6., 4.]];
        let pose = auto_align_to_xy(&pts, true, true).unwrap();
        assert_eq!(pose.transform_point(pts[0]), [-4., -2., 0.]);
        assert_eq!(pose.transform_point(pts[3]), [4., 2., 0.]);
    }

    #[test]
    fn align_plane_to_xz_flattens_picked_face_to_y_zero() {
        let rot = exp_so3([0.8, 0.4, -0.5]);
        let p0 = add(mat3_mul_vec(&rot, [0.0, 0.0, 0.0]), [50.0, 30.0, 200.0]);
        let p1 = add(mat3_mul_vec(&rot, [40.0, 0.0, 0.0]), [50.0, 30.0, 200.0]);
        let p2 = add(mat3_mul_vec(&rot, [0.0, 0.0, 30.0]), [50.0, 30.0, 200.0]);
        let top = add(mat3_mul_vec(&rot, [20.0, 25.0, 15.0]), [50.0, 30.0, 200.0]);
        let pts = [p0, p1, p2, top];

        let pose = align_plane_to_xz(&pts, p0, p1, p2, false, true).unwrap();
        for p in [p0, p1, p2] {
            let q = pose.transform_point(p);
            assert!(
                q[1].abs() < 1e-6,
                "base point must lie on Y=0, got {}",
                q[1]
            );
        }
        assert!(pose.transform_point(top)[1] > 24.9);
    }
}
