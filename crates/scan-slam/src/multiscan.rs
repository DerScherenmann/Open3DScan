//! Multi-scan registration and merging:
//! - Local PCA normal estimation for raw point clouds
//! - Global 360° marker-constellation auto-alignment (congruent 3D triangle matching)
//! - Global markerless coarse-to-fine alignment (RANSAC + Point-to-Plane ICP)
//! - Multi-scan merge (voxel-averaged point cloud or unified TSDF fusion)

use rustc_hash::FxHashMap as HashMap;

use crate::math::{Pose3, add, cross, dot, norm, normalize, scale, solve_linear, sub};
use crate::tracker::{IcpConfig, align_correspondences, icp_point_to_plane};
use crate::tsdf::{TsdfMesh, TsdfVolume};

/// Branch selected by [`estimate_normals_diagnostic`].  This is diagnostic metadata;
/// it does not alter the production estimator's normal values.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NormalEstimateKind {
    /// Fewer than three points were in the radius, so the historical `[0, 0, 1]` default remains.
    TooFewNeighbors,
    /// PCA rejected a rank-deficient neighborhood and substituted the optical viewing ray `-p`.
    DegeneratePca,
    /// A locally two-dimensional PCA neighborhood supplied the smallest-eigenvalue vector.
    Pca,
}

/// Per-point branch and covariance evidence from the production normal estimator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NormalEstimateDiagnostic {
    pub normal: [f64; 3],
    pub kind: NormalEstimateKind,
    pub neighbors: usize,
    /// `lambda_mid / lambda_max` before the production 0.05 rank gate, if PCA ran.
    pub mid_to_max: Option<f64>,
}

/// Estimate unit surface normals on a raw point cloud via local 3×3 covariance PCA
/// (smallest eigenvector via 3×3 Jacobi diagonalization).
pub fn estimate_normals(points: &[[f64; 3]], radius_mm: f64) -> Vec<[f64; 3]> {
    if points.is_empty() || radius_mm <= 1e-6 {
        return vec![[0.0, 0.0, 1.0]; points.len()];
    }
    let inv_r = 1.0 / radius_mm;
    let mut grid: HashMap<[i32; 3], Vec<usize>> =
        HashMap::with_capacity_and_hasher(points.len(), Default::default());
    for (i, p) in points.iter().enumerate() {
        grid.entry([
            (p[0] * inv_r).floor() as i32,
            (p[1] * inv_r).floor() as i32,
            (p[2] * inv_r).floor() as i32,
        ])
        .or_default()
        .push(i);
    }
    let r2 = radius_mm * radius_mm;
    let mut normals = vec![[0.0, 0.0, 1.0]; points.len()];
    let compute_chunk = |start: usize, out: &mut [[f64; 3]]| {
        let mut nbs = Vec::with_capacity(64);
        for (offset, dst) in out.iter_mut().enumerate() {
            let p = points[start + offset];
            nbs.clear();
            let (cx, cy, cz) = (
                (p[0] * inv_r).floor() as i32,
                (p[1] * inv_r).floor() as i32,
                (p[2] * inv_r).floor() as i32,
            );
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if let Some(bucket) = grid.get(&[cx + dx, cy + dy, cz + dz]) {
                            for &j in bucket {
                                let d = sub(points[j], p);
                                if dot(d, d) <= r2 {
                                    nbs.push(points[j]);
                                }
                            }
                        }
                    }
                }
            }
            if nbs.len() < 3 {
                continue;
            }
            let mut mean = [0.0; 3];
            for q in &nbs {
                mean = add(mean, *q);
            }
            mean = scale(mean, 1.0 / nbs.len() as f64);
            let mut cov = [[0.0f64; 3]; 3];
            for q in &nbs {
                let d = sub(*q, mean);
                for a in 0..3 {
                    for b in 0..3 {
                        cov[a][b] += d[a] * d[b];
                    }
                }
            }
            let fallback = if norm(p) > 1e-6 {
                normalize([-p[0], -p[1], -p[2]])
            } else {
                [0.0, 0.0, -1.0]
            };
            *dst = smallest_eigenvector_sym3(cov).unwrap_or(fallback);
        }
    };
    let workers = crate::tsdf::parallel_worker_count();
    if workers <= 1 || points.len() < 1024 {
        compute_chunk(0, &mut normals);
    } else {
        let chunk_len = points.len().div_ceil(workers);
        std::thread::scope(|s| {
            for (wi, slice) in normals.chunks_mut(chunk_len).enumerate() {
                let start = wi * chunk_len;
                let work = &compute_chunk;
                s.spawn(move || work(start, slice));
            }
        });
    }
    normals
}

/// Run the production estimator while retaining the exact branch responsible for each
/// result.  Intended for offline diagnosis; callers must not treat a viewing ray as a
/// measured surface normal.
pub fn estimate_normals_diagnostic(
    points: &[[f64; 3]],
    radius_mm: f64,
) -> Vec<NormalEstimateDiagnostic> {
    if points.is_empty() || radius_mm <= 1e-6 {
        return vec![
            NormalEstimateDiagnostic {
                normal: [0.0, 0.0, 1.0],
                kind: NormalEstimateKind::TooFewNeighbors,
                neighbors: 0,
                mid_to_max: None,
            };
            points.len()
        ];
    }

    let inv_r = 1.0 / radius_mm;
    let mut grid: HashMap<[i32; 3], Vec<usize>> =
        HashMap::with_capacity_and_hasher(points.len(), Default::default());
    for (i, p) in points.iter().enumerate() {
        let k = [
            (p[0] * inv_r).floor() as i32,
            (p[1] * inv_r).floor() as i32,
            (p[2] * inv_r).floor() as i32,
        ];
        grid.entry(k).or_default().push(i);
    }

    let r2 = radius_mm * radius_mm;
    let mut normals = vec![
        NormalEstimateDiagnostic {
            normal: [0.0, 0.0, 1.0],
            kind: NormalEstimateKind::TooFewNeighbors,
            neighbors: 0,
            mid_to_max: None,
        };
        points.len()
    ];

    let compute_chunk = |start: usize, out: &mut [NormalEstimateDiagnostic]| {
        let mut nbs = Vec::with_capacity(64);
        for (offset, dst) in out.iter_mut().enumerate() {
            let p = points[start + offset];
            nbs.clear();
            let cx = (p[0] * inv_r).floor() as i32;
            let cy = (p[1] * inv_r).floor() as i32;
            let cz = (p[2] * inv_r).floor() as i32;
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if let Some(bucket) = grid.get(&[cx + dx, cy + dy, cz + dz]) {
                            for &j in bucket {
                                let d = sub(points[j], p);
                                if dot(d, d) <= r2 {
                                    nbs.push(points[j]);
                                }
                            }
                        }
                    }
                }
            }
            dst.neighbors = nbs.len();
            if nbs.len() < 3 {
                continue;
            }
            let mut mean = [0.0; 3];
            for q in &nbs {
                mean = add(mean, *q);
            }
            mean = scale(mean, 1.0 / nbs.len() as f64);

            let mut cov = [[0.0f64; 3]; 3];
            for q in &nbs {
                let d = sub(*q, mean);
                for a in 0..3 {
                    for b in 0..3 {
                        cov[a][b] += d[a] * d[b];
                    }
                }
            }
            let fallback = if norm(p) > 1e-6 {
                normalize([-p[0], -p[1], -p[2]])
            } else {
                [0.0, 0.0, -1.0]
            };
            let (normal, mid_to_max) = smallest_eigenvector_sym3_diagnostic(cov);
            if let Some(normal) = normal {
                *dst = NormalEstimateDiagnostic {
                    normal,
                    kind: NormalEstimateKind::Pca,
                    neighbors: nbs.len(),
                    mid_to_max: Some(mid_to_max),
                };
            } else {
                *dst = NormalEstimateDiagnostic {
                    normal: fallback,
                    kind: NormalEstimateKind::DegeneratePca,
                    neighbors: nbs.len(),
                    mid_to_max: Some(mid_to_max),
                };
            }
        }
    };

    let workers = crate::tsdf::parallel_worker_count();
    if workers <= 1 || points.len() < 1024 {
        compute_chunk(0, &mut normals);
    } else {
        let chunk_len = points.len().div_ceil(workers);
        std::thread::scope(|s| {
            for (wi, slice) in normals.chunks_mut(chunk_len).enumerate() {
                let start = wi * chunk_len;
                let work = &compute_chunk;
                s.spawn(move || work(start, slice));
            }
        });
    }
    normals
}

/// Smallest eigenvector of a 3×3 symmetric matrix via cyclic Jacobi rotations.
/// Returns `None` for collinear/1D neighborhoods (`lambda_mid / lambda_max < 0.05`)
/// so callers fall back to the viewing ray instead of a random roll normal.
fn smallest_eigenvector_sym3(a: [[f64; 3]; 3]) -> Option<[f64; 3]> {
    smallest_eigenvector_sym3_diagnostic(a).0
}

/// Same Jacobi solver and rank gate as [`smallest_eigenvector_sym3`], retaining the
/// pre-gate ratio for offline branch accounting.
fn smallest_eigenvector_sym3_diagnostic(mut a: [[f64; 3]; 3]) -> (Option<[f64; 3]>, f64) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..15 {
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
    let mut eigs = [(a[0][0], 0usize), (a[1][1], 1), (a[2][2], 2)];
    eigs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let lambda_mid = eigs[1].0.max(0.0);
    let lambda_max = eigs[2].0.max(0.0);
    if lambda_max <= 1e-9 || lambda_mid < 0.05 * lambda_max {
        return (
            None,
            if lambda_max <= 1e-9 {
                0.0
            } else {
                lambda_mid / lambda_max
            },
        );
    }
    let min_col = eigs[0].1;
    (
        Some(normalize([v[0][min_col], v[1][min_col], v[2][min_col]])),
        lambda_mid / lambda_max,
    )
}

/// Fit a local plane `(centroid, unit_normal)` via 3×3 covariance PCA, rejecting
/// collinear neighborhoods and non-planar corners/edges (`lambda_min > max_thickness_ratio * lambda_mid`).
pub fn fit_planar_patch(
    points: &[[f64; 3]],
    max_thickness_ratio: f64,
) -> Option<([f64; 3], [f64; 3])> {
    if points.len() < 6 {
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
        for a in 0..3 {
            for b in 0..3 {
                cov[a][b] += d[a] * d[b];
            }
        }
    }
    let n = smallest_eigenvector_sym3(cov)?;
    // Verify planarity: variance along normal must be much smaller than tangential spread.
    let mut var_n = 0.0f64;
    let mut var_total = 0.0f64;
    for p in points {
        let d = sub(*p, mean);
        let dn = dot(d, n);
        var_n += dn * dn;
        var_total += dot(d, d);
    }
    let var_tan = (var_total - var_n).max(0.0);
    if var_tan <= 1e-6 || var_n > max_thickness_ratio * (var_tan * 0.5) {
        return None;
    }
    Some((mean, n))
}

/// Estimate a marker's surface normal from nearby coplanar markers (4+ points including
/// `center` lying within `1.5 mm` of a common plane).
///
/// Uses trimmed pair-plane RANSAC over the nearest neighbors so 4-5 coplanar markers at
/// scan start (or a flat table next to a 3D object) snap flat onto the surface instead of
/// tilting toward the scanner, while rejecting non-coplanar 3D constellations.
pub fn estimate_coplanar_marker_normal(
    center: [f64; 3],
    view_dir: [f64; 3],
    markers: &[[f64; 3]],
    radius_mm: f64,
) -> Option<[f64; 3]> {
    let r2 = radius_mm * radius_mm;
    let mut nearby: Vec<(f64, [f64; 3])> = markers
        .iter()
        .filter_map(|&q| {
            let d = sub(q, center);
            let d2 = dot(d, d);
            (d2 > 1.0 && d2 <= r2).then_some((d2, q))
        })
        .collect();
    if nearby.len() < 3 {
        return None;
    }
    nearby.sort_by(|a, b| a.0.total_cmp(&b.0));
    nearby.truncate(12);

    let mut best_inliers: Vec<[f64; 3]> = Vec::new();
    let mut best_rms = f64::INFINITY;
    let mut scratch: Vec<[f64; 3]> = Vec::with_capacity(nearby.len() + 1);

    for i in 0..nearby.len() {
        let e1 = sub(nearby[i].1, center);
        for j in (i + 1)..nearby.len() {
            let e2 = sub(nearby[j].1, center);
            let c = cross(e1, e2);
            if norm(c) < 150.0 {
                continue;
            }
            let mut n = normalize(c);
            if dot(n, view_dir) < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            if dot(n, view_dir) <= 0.25 {
                continue;
            }
            scratch.clear();
            scratch.push(center);
            let mut sum_d2 = 0.0;
            for &(_, q) in &nearby {
                let dist = dot(sub(q, center), n).abs();
                if dist <= 1.5 {
                    scratch.push(q);
                    sum_d2 += dist * dist;
                }
            }
            if scratch.len() >= 4 {
                let rms = (sum_d2 / scratch.len() as f64).sqrt();
                if scratch.len() > best_inliers.len()
                    || (scratch.len() == best_inliers.len() && rms < best_rms)
                {
                    best_inliers.clone_from(&scratch);
                    best_rms = rms;
                }
            }
        }
    }

    if best_inliers.len() < 4 {
        return None;
    }

    let mut mean = [0.0; 3];
    for &p in &best_inliers {
        mean = add(mean, p);
    }
    mean = scale(mean, 1.0 / best_inliers.len() as f64);
    let mut cov = [[0.0f64; 3]; 3];
    for &p in &best_inliers {
        let d = sub(p, mean);
        for a in 0..3 {
            for b in 0..3 {
                cov[a][b] += d[a] * d[b];
            }
        }
    }
    let mut n = smallest_eigenvector_sym3(cov)?;
    if dot(n, view_dir) < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    let plane_dist = dot(sub(center, mean), n).abs();
    if dot(n, view_dir) > 0.25 && plane_dist <= 1.5 {
        Some(n)
    } else {
        None
    }
}

/// Deterministic tangent basis `(u_axis, v_axis)` matching `vs_marker` in `shaders.wgsl`.
pub fn marker_tangent_basis(normal: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_up = if normal[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u_axis = normalize(cross(ref_up, normal));
    let v_axis = cross(normal, u_axis);
    (u_axis, v_axis)
}

/// Weighted least-squares quadratic height fit `z(x, y) = c0 + gx*x + gy*y + a*x^2 + b*x*y + c*y^2`.
fn fit_quadratic_6(samples: &[(f64, f64, f64, f64)], quad_reg: f64) -> Option<[f64; 6]> {
    if samples.len() < 8 {
        return None;
    }
    let mut h = [[0.0f64; 6]; 6];
    let mut rhs = [0.0f64; 6];
    for &(x, y, z, w) in samples {
        let b = [1.0, x, y, x * x, x * y, y * y];
        for i in 0..6 {
            rhs[i] += w * b[i] * z;
            for j in 0..6 {
                h[i][j] += w * b[i] * b[j];
            }
        }
    }
    h[0][0] += 1e-4;
    h[1][1] += 1e-3;
    h[2][2] += 1e-3;
    h[3][3] += quad_reg;
    h[4][4] += quad_reg;
    h[5][5] += quad_reg;
    solve_linear(h, rhs)
}

/// Fit a marker's local surface normal and quadratic curvature `[a, b, c]` in the
/// deterministic tangent basis `(u_axis, v_axis)` from nearby scanned surface vertices
/// and optional vertex normals.
///
/// Works on flat planes, curved/bent surfaces (cylinders, domes, fillets), and partially
/// scanned neighborhoods where planar PCA alone would fail and leave the marker facing the camera.
pub fn fit_marker_surface(
    center: [f64; 3],
    view_dir: [f64; 3],
    points: &[[f64; 3]],
    normals: &[[f64; 3]],
    outer_radius_mm: f64,
) -> Option<([f64; 3], [f32; 3])> {
    if points.len() < 4 {
        return None;
    }
    let r_scale = outer_radius_mm.max(2.0);
    let r2_scale = r_scale * r_scale;

    // 1. Estimate initial surface normal: prefer trimmed planar patch, fall back to
    // inverse-distance-weighted trimmed mean of vertex normals on curved or partial patches.
    let mut n0 = fit_planar_patch(points, 0.30).and_then(|(c0, n_init)| {
        let inliers: Vec<[f64; 3]> = points
            .iter()
            .copied()
            .filter(|p| dot(sub(*p, c0), n_init).abs() <= 2.0)
            .collect();
        fit_planar_patch(&inliers, 0.16).map(|(_, n)| n)
    });

    if n0.is_none() && normals.len() == points.len() {
        let mut sum = [0.0; 3];
        let mut count = 0usize;
        for (p, &vn) in points.iter().zip(normals.iter()) {
            if norm(vn) < 0.5 || dot(vn, view_dir) <= -0.15 {
                continue;
            }
            let d = sub(*p, center);
            let w = 1.0 / (1.0 + dot(d, d) / r2_scale);
            sum = add(sum, scale(vn, w));
            count += 1;
        }
        if count >= 4 && norm(sum) > 1e-4 {
            let mut mean_n = normalize(sum);
            if dot(mean_n, view_dir) < 0.0 {
                mean_n = [-mean_n[0], -mean_n[1], -mean_n[2]];
            }
            // Second pass: drop outlier normals (e.g. adjacent perpendicular walls).
            let mut sum2 = [0.0; 3];
            let mut count2 = 0usize;
            for (p, &vn) in points.iter().zip(normals.iter()) {
                let vnu = normalize(vn);
                if norm(vnu) < 0.5 || dot(vnu, mean_n) < 0.5 {
                    continue;
                }
                let d = sub(*p, center);
                let w = 1.0 / (1.0 + dot(d, d) / r2_scale);
                sum2 = add(sum2, scale(vnu, w));
                count2 += 1;
            }
            if count2 >= 4 && norm(sum2) > 1e-4 {
                n0 = Some(normalize(sum2));
            }
        }
    }

    let mut n = n0?;
    if dot(n, view_dir) < 0.0 {
        n = [-n[0], -n[1], -n[2]];
    }
    if dot(n, view_dir) <= 0.15 {
        return None;
    }

    // Verify that the nearby surface actually passes close to the marker center.
    let mut dists: Vec<f64> = points
        .iter()
        .map(|p| dot(sub(*p, center), n).abs())
        .collect();
    dists.sort_by(|a, b| a.total_cmp(b));
    let median_dist = dists[dists.len() / 2];
    if median_dist > 2.5 {
        return None;
    }

    // 2. Refine tangent normal at center via weighted quadratic fit, then extract curvature
    // in the final `(u_axis, v_axis)` tangent basis.
    let z_clip = r_scale * 1.25;
    let project_samples = |normal: [f64; 3]| -> Vec<(f64, f64, f64, f64)> {
        let (u, v) = marker_tangent_basis(normal);
        points
            .iter()
            .filter_map(|p| {
                let d = sub(*p, center);
                let z = dot(d, normal);
                if z.abs() > z_clip {
                    return None;
                }
                let x = dot(d, u);
                let y = dot(d, v);
                let w = 1.0 / (1.0 + (x * x + y * y) / r2_scale);
                Some((x, y, z, w))
            })
            .collect()
    };

    let samples0 = project_samples(n);
    if let Some(params) = fit_quadratic_6(&samples0, 0.05) {
        let gx = params[1];
        let gy = params[2];
        if gx.hypot(gy) <= 0.75 {
            let (u0, v0) = marker_tangent_basis(n);
            let n_ref = normalize([
                n[0] - gx * u0[0] - gy * v0[0],
                n[1] - gx * u0[1] - gy * v0[1],
                n[2] - gx * u0[2] - gy * v0[2],
            ]);
            if dot(n_ref, view_dir) > 0.15 {
                n = n_ref;
            }
        }
    }

    let mut curvature = [0.0f32; 3];
    let samples1 = project_samples(n);
    if let Some(params) = fit_quadratic_6(&samples1, 0.05) {
        let (mut a, mut b, mut c) = (params[3], params[4], params[5]);
        // Clamp principal curvatures of the quadratic form `a*x^2 + b*x*y + c*y^2`
        // so minimum bend radius stays physically plausible (~>= outer_radius_mm).
        let trace = a + c;
        let diff = a - c;
        let disc = (diff * diff + b * b).sqrt();
        let max_eig = 0.5 * (trace.abs() + disc);
        let max_k = 0.45 / r_scale;
        if max_eig > max_k && max_eig.is_finite() {
            let s = max_k / max_eig;
            a *= s;
            b *= s;
            c *= s;
        }
        if a.is_finite() && b.is_finite() && c.is_finite() && max_eig >= 0.002 {
            curvature = [a as f32, b as f32, c as f32];
        }
    }

    Some((n, curvature))
}

#[derive(Debug, Clone)]
pub struct MultiScanAlignResult {
    pub pose: Pose3,
    pub inliers: usize,
    pub rms_mm: f64,
}

/// Global 360° auto-alignment of two scans using shared 3D marker constellations.
///
/// Works at arbitrary rotation/translation (even 180° flips) by matching congruent
/// 3D marker triangles by edge length, verifying all marker inliers, and refining via SE(3) fit.
pub fn auto_align_by_markers(
    src_markers: &[[f64; 3]],
    dst_markers: &[[f64; 3]],
    edge_tol_mm: f64,
    inlier_tol_mm: f64,
) -> Option<MultiScanAlignResult> {
    auto_align_by_markers_oriented(src_markers, dst_markers, None, edge_tol_mm, inlier_tol_mm)
}

/// Global 360° marker auto-alignment with optional front-hemisphere normal filtering.
/// When `dst_normals` is provided (pointing from each marker toward the camera that observed it),
/// candidate poses viewing the matched markers from behind (`dot(-cam_z, n) < -0.15`) are rejected
/// to prevent 180° underside flips on planar or symmetric constellations.
pub fn auto_align_by_markers_oriented(
    src_markers: &[[f64; 3]],
    dst_markers: &[[f64; 3]],
    dst_normals: Option<&[[f64; 3]]>,
    edge_tol_mm: f64,
    inlier_tol_mm: f64,
) -> Option<MultiScanAlignResult> {
    auto_align_by_markers_typed(
        src_markers,
        None,
        dst_markers,
        None,
        dst_normals,
        edge_tol_mm,
        inlier_tol_mm,
        false,
    )
}

/// Global 360° marker auto-alignment with optional marker-diameter typing, front-hemisphere
/// normal filtering, strict 1-to-1 inlier verification, and optional ambiguity rejection.
#[allow(clippy::too_many_arguments)]
pub fn auto_align_by_markers_typed(
    src_markers: &[[f64; 3]],
    src_diameters: Option<&[f64]>,
    dst_markers: &[[f64; 3]],
    dst_diameters: Option<&[f64]>,
    dst_normals: Option<&[[f64; 3]]>,
    edge_tol_mm: f64,
    inlier_tol_mm: f64,
    reject_ambiguous: bool,
) -> Option<MultiScanAlignResult> {
    auto_align_by_markers_constrained(
        src_markers,
        src_diameters,
        dst_markers,
        dst_diameters,
        dst_normals,
        None,
        edge_tol_mm,
        inlier_tol_mm,
        reject_ambiguous,
    )
}

/// Global 360° marker auto-alignment with optional diameter typing, front-hemisphere
/// normal filtering, IMU gravity-up prior `(cam_up_opt, world_up_opt, min_cos_angle)`,
/// coarse-to-fine inlier refinement, and ambiguity rejection.
#[allow(clippy::too_many_arguments)]
pub fn auto_align_by_markers_constrained(
    src_markers: &[[f64; 3]],
    src_diameters: Option<&[f64]>,
    dst_markers: &[[f64; 3]],
    dst_diameters: Option<&[f64]>,
    dst_normals: Option<&[[f64; 3]]>,
    gravity_prior: Option<([f64; 3], [f64; 3], f64)>,
    edge_tol_mm: f64,
    inlier_tol_mm: f64,
    reject_ambiguous: bool,
) -> Option<MultiScanAlignResult> {
    if src_markers.len() < 3 || dst_markers.len() < 3 {
        return None;
    }

    let diameter_ok = |si: usize, di: usize| -> bool {
        match (
            src_diameters.and_then(|d| d.get(si).copied()),
            dst_diameters.and_then(|d| d.get(di).copied()),
        ) {
            (Some(sd), Some(dd)) => (sd - dd).abs() <= 1.5,
            _ => true,
        }
    };

    let gravity_ok = |pose: &Pose3| -> bool {
        let Some((cam_up, world_up, min_cos)) = gravity_prior else {
            return true;
        };
        let mapped = [
            pose.r[0][0] * cam_up[0] + pose.r[0][1] * cam_up[1] + pose.r[0][2] * cam_up[2],
            pose.r[1][0] * cam_up[0] + pose.r[1][1] * cam_up[1] + pose.r[1][2] * cam_up[2],
            pose.r[2][0] * cam_up[0] + pose.r[2][1] * cam_up[1] + pose.r[2][2] * cam_up[2],
        ];
        dot(mapped, world_up) >= min_cos
    };

    // Seed hypotheses from up to 12 well-spread source markers, but always score inliers
    // against every visible source marker and every map marker.
    let seed_count = src_markers.len().min(12);
    let src_seed_indices: Vec<usize> = (0..seed_count)
        .map(|i| i * src_markers.len() / seed_count)
        .collect();

    // Bound destination triangle edge lengths by the min/max edges present in the visible
    // constellation so large global maps (up to 256 markers) need no lossy striding.
    let mut min_src_edge = f64::INFINITY;
    let mut max_src_edge = 0.0f64;
    for a in 0..src_seed_indices.len() {
        for b in (a + 1)..src_seed_indices.len() {
            let d = norm(sub(
                src_markers[src_seed_indices[a]],
                src_markers[src_seed_indices[b]],
            ));
            if d >= 3.0 {
                min_src_edge = min_src_edge.min(d);
                max_src_edge = max_src_edge.max(d);
            }
        }
    }
    let min_dst_edge = (min_src_edge - edge_tol_mm).max(3.0);
    let max_dst_edge = max_src_edge + edge_tol_mm;
    if max_src_edge < 3.0 {
        return None;
    }

    // Precompute pairwise destination distances once and adjacency lists within the source edge range.
    let n_dst = dst_markers.len();
    let mut dst_dist = vec![0.0f64; n_dst * n_dst];
    let mut dst_adj: Vec<Vec<usize>> = vec![Vec::new(); n_dst];
    for i in 0..n_dst {
        for j in (i + 1)..n_dst {
            let dij = norm(sub(dst_markers[i], dst_markers[j]));
            dst_dist[i * n_dst + j] = dij;
            dst_dist[j * n_dst + i] = dij;
            if dij >= min_dst_edge && dij <= max_dst_edge {
                dst_adj[i].push(j);
            }
        }
    }

    // Build all non-degenerate destination marker triangles within the source FOV span,
    // storing both raw edge lengths `[d01, d12, d20]` and sorted edge lengths `[e0 <= e1 <= e2]`
    // so we can binary-search by `e2` instead of scanning every destination triangle.
    #[derive(Clone, Copy)]
    struct DstTri {
        idx: [usize; 3],
        edges: [f64; 3],
        sorted: [f64; 3],
    }
    let sort3 = |mut e: [f64; 3]| -> [f64; 3] {
        if e[0] > e[1] {
            e.swap(0, 1);
        }
        if e[1] > e[2] {
            e.swap(1, 2);
        }
        if e[0] > e[1] {
            e.swap(0, 1);
        }
        e
    };

    let mut dst_tris: Vec<DstTri> = Vec::new();
    for i in 0..n_dst {
        let adj_i = &dst_adj[i];
        for (aj, &j) in adj_i.iter().enumerate() {
            let dij = dst_dist[i * n_dst + j];
            for &k in &adj_i[(aj + 1)..] {
                let djk = dst_dist[j * n_dst + k];
                if djk < min_dst_edge || djk > max_dst_edge {
                    continue;
                }
                let dki = dst_dist[i * n_dst + k];
                let area = norm(cross(
                    sub(dst_markers[j], dst_markers[i]),
                    sub(dst_markers[k], dst_markers[i]),
                ));
                if area < 3.0 {
                    continue;
                }
                let edges = [dij, djk, dki];
                dst_tris.push(DstTri {
                    idx: [i, j, k],
                    edges,
                    sorted: sort3(edges),
                });
            }
        }
    }
    dst_tris.sort_unstable_by(|a, b| a.sorted[2].total_cmp(&b.sorted[2]));

    // Build well-conditioned source triangles sorted by geometric conditioning (area * min_altitude)
    // descending so large equilateral triangles are tested first and an outlier at index 0
    // cannot starve the hypothesis budget.
    #[derive(Clone, Copy)]
    struct SrcTri {
        idx: [usize; 3],
        edges: [f64; 3],
        sorted: [f64; 3],
        quality: f64,
    }
    let mut src_tris: Vec<SrcTri> = Vec::new();
    for ai in 0..src_seed_indices.len() {
        let a = src_seed_indices[ai];
        for bi in (ai + 1)..src_seed_indices.len() {
            let b = src_seed_indices[bi];
            let dab = norm(sub(src_markers[a], src_markers[b]));
            if dab < 3.0 {
                continue;
            }
            for &c in &src_seed_indices[(bi + 1)..] {
                let dbc = norm(sub(src_markers[b], src_markers[c]));
                let dca = norm(sub(src_markers[c], src_markers[a]));
                if dbc < 3.0 || dca < 3.0 {
                    continue;
                }
                let src_area = norm(cross(
                    sub(src_markers[b], src_markers[a]),
                    sub(src_markers[c], src_markers[a]),
                ));
                if src_area < 15.0 {
                    continue;
                }
                let sorted = sort3([dab, dbc, dca]);
                let min_alt = src_area / sorted[2].max(1e-6);
                if src_markers.len() > 3 && min_alt < 3.0 {
                    continue;
                }
                src_tris.push(SrcTri {
                    idx: [a, b, c],
                    edges: [dab, dbc, dca],
                    sorted,
                    quality: src_area * min_alt,
                });
            }
        }
    }
    src_tris.sort_unstable_by(|a, b| b.quality.total_cmp(&a.quality));
    // Interleave vertex-diverse triangles to the front of `src_tris` so 1–2 unmapped or noisy
    // outer-rim markers cannot monopolize the first 50 largest triangles and starve the 6 ms
    // relocalization budget before interior triangles are tested.
    if src_tris.len() > 24 {
        let mut vertex_hits = vec![0u32; src_markers.len()];
        let mut diverse: Vec<SrcTri> = Vec::with_capacity(src_tris.len());
        let mut remainder: Vec<SrcTri> = Vec::with_capacity(src_tris.len());
        for tri in src_tris.drain(..) {
            let max_h = vertex_hits[tri.idx[0]]
                .max(vertex_hits[tri.idx[1]])
                .max(vertex_hits[tri.idx[2]]);
            if diverse.len() < 48 && max_h < 3 {
                vertex_hits[tri.idx[0]] += 1;
                vertex_hits[tri.idx[1]] += 1;
                vertex_hits[tri.idx[2]] += 1;
                diverse.push(tri);
            } else {
                remainder.push(tri);
            }
        }
        diverse.extend(remainder);
        src_tris = diverse;
    }

    let inlier_r2 = inlier_tol_mm * inlier_tol_mm;
    let coarse_r = (inlier_tol_mm * 2.5).max(3.0);
    let coarse_r2 = coarse_r * coarse_r;
    let mut best_pose: Option<Pose3> = None;
    let mut best_pairs: Vec<([f64; 3], [f64; 3])> = Vec::new();
    let mut best_rms = f64::INFINITY;
    let mut second_inliers = 0usize;
    let mut second_rms = f64::INFINITY;

    let poses_distinct = |a: &Pose3, b: &Pose3| -> bool {
        if norm(sub(a.t, b.t)) > 10.0 {
            return true;
        }
        let trace_rel = (0..3)
            .map(|r| a.r[r][0] * b.r[r][0] + a.r[r][1] * b.r[r][1] + a.r[r][2] * b.r[r][2])
            .sum::<f64>();
        let cos_angle = ((trace_rel - 1.0) * 0.5).clamp(-1.0, 1.0);
        cos_angle < 10.0_f64.to_radians().cos()
    };

    const PERMS: [[usize; 3]; 6] = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];

    let mut edges_buf: Vec<(f64, usize, usize)> = Vec::new();
    let mut used_src = vec![false; src_markers.len()];
    let mut used_dst = vec![false; dst_markers.len()];
    let mut coarse_src: Vec<[f64; 3]> = Vec::with_capacity(src_markers.len());
    let mut coarse_dst: Vec<[f64; 3]> = Vec::with_capacity(src_markers.len());

    // Bound per-triangle and total hypothesis scoring on highly symmetric grids while
    // ensuring every well-conditioned source triangle gets tested without stalling 50 fps.
    // Lower per-triangle cap spreads the budget across many source triangles so 1–2 noisy or
    // partially-occluded outer-rim markers cannot starve clean interior triangles.
    const MAX_HYPOTHESES: usize = 4000;
    const MAX_HYPOTHESES_PER_TRI: usize = 16;
    let mut scored_hypotheses = 0usize;
    let mut tested_candidates = 0usize;
    let mut truncated = false;
    let search_start = std::time::Instant::now();

    'outer: for st in &src_tris {
        if cfg!(not(debug_assertions))
            && search_start.elapsed() >= std::time::Duration::from_millis(15)
        {
            truncated = true;
            break 'outer;
        }
        let [a, b, c] = st.idx;
        let [dab, dbc, dca] = st.edges;
        let src_tri = [src_markers[a], src_markers[b], src_markers[c]];
        let s_sorted = st.sorted;
        let lo = dst_tris.partition_point(|t| t.sorted[2] < s_sorted[2] - edge_tol_mm);
        let hi = dst_tris.partition_point(|t| t.sorted[2] <= s_sorted[2] + edge_tol_mm);
        let mut tri_scored = 0usize;

        'tri: for dt in &dst_tris[lo..hi] {
            if (dt.sorted[0] - s_sorted[0]).abs() > edge_tol_mm
                || (dt.sorted[1] - s_sorted[1]).abs() > edge_tol_mm
            {
                continue;
            }
            let d_idx = dt.idx;
            // Precomputed edge lengths for `(idx[0], idx[1], idx[2])`:
            // edge(0,1)=edges[0], edge(1,2)=edges[1], edge(2,0)=edges[2].
            let edge_len = |p: usize, q: usize| -> f64 {
                match (p, q) {
                    (0, 1) | (1, 0) => dt.edges[0],
                    (1, 2) | (2, 1) => dt.edges[1],
                    _ => dt.edges[2],
                }
            };
            for perm in PERMS {
                let di0 = d_idx[perm[0]];
                let di1 = d_idx[perm[1]];
                let di2 = d_idx[perm[2]];
                if !diameter_ok(a, di0) || !diameter_ok(b, di1) || !diameter_ok(c, di2) {
                    continue;
                }
                if (edge_len(perm[0], perm[1]) - dab).abs() > edge_tol_mm
                    || (edge_len(perm[1], perm[2]) - dbc).abs() > edge_tol_mm
                    || (edge_len(perm[2], perm[0]) - dca).abs() > edge_tol_mm
                {
                    continue;
                }
                tested_candidates += 1;
                if cfg!(not(debug_assertions))
                    && tested_candidates.is_multiple_of(32)
                    && search_start.elapsed() >= std::time::Duration::from_millis(15)
                {
                    truncated = true;
                    break 'outer;
                }
                let d0 = dst_markers[di0];
                let d1 = dst_markers[di1];
                let d2 = dst_markers[di2];
                let Some(mut cand) = align_correspondences(&src_tri, &[d0, d1, d2]) else {
                    continue;
                };
                if !gravity_ok(&cand) {
                    continue;
                }
                let mut cam_back = [-cand.r[0][2], -cand.r[1][2], -cand.r[2][2]];
                if let Some(normals) = dst_normals {
                    let front_ok = [di0, di1, di2]
                        .into_iter()
                        .all(|idx| normals.get(idx).is_none_or(|&n| dot(cam_back, n) > 0.10));
                    if !front_ok {
                        continue;
                    }
                }
                scored_hypotheses += 1;
                tri_scored += 1;
                if scored_hypotheses > MAX_HYPOTHESES
                    || (cfg!(not(debug_assertions))
                        && scored_hypotheses.is_multiple_of(64)
                        && search_start.elapsed() >= std::time::Duration::from_millis(15))
                {
                    truncated = true;
                    break 'outer;
                }
                if src_tris.len() > 1 && tri_scored > MAX_HYPOTHESES_PER_TRI {
                    break 'tri;
                }

                // Stage 1: Coarse 1-to-1 inlier gathering + pose refinement so 3-point
                // angular leverage noise does not drop distant true inliers.
                edges_buf.clear();
                for (si, &sp) in src_markers.iter().enumerate() {
                    let tp = cand.transform_point(sp);
                    for (di, &dp) in dst_markers.iter().enumerate() {
                        if !diameter_ok(si, di) {
                            continue;
                        }
                        if let Some(normals) = dst_normals
                            && let Some(&n) = normals.get(di)
                            && dot(cam_back, n) <= 0.10
                        {
                            continue;
                        }
                        let dd = sub(tp, dp);
                        let d2 = dot(dd, dd);
                        if d2 < coarse_r2 {
                            edges_buf.push((d2, si, di));
                        }
                    }
                }
                if edges_buf.len() < 3 || edges_buf.len() + 1 < best_pairs.len() {
                    continue;
                }
                edges_buf.sort_by(|x, y| x.0.total_cmp(&y.0));
                used_src.fill(false);
                used_dst.fill(false);
                coarse_src.clear();
                coarse_dst.clear();
                for &(_, si, di) in &edges_buf {
                    if !used_src[si] && !used_dst[di] {
                        used_src[si] = true;
                        used_dst[di] = true;
                        coarse_src.push(src_markers[si]);
                        coarse_dst.push(dst_markers[di]);
                    }
                }
                if coarse_src.len() < 3 || coarse_src.len() + 1 < best_pairs.len() {
                    continue;
                }
                if coarse_src.len() >= 4
                    && let Some(refined) = align_correspondences(&coarse_src, &coarse_dst)
                    && gravity_ok(&refined)
                {
                    cand = refined;
                    cam_back = [-cand.r[0][2], -cand.r[1][2], -cand.r[2][2]];
                }

                // Stage 2: Strict 1-to-1 tight inlier verification at `inlier_tol_mm`.
                edges_buf.clear();
                for (si, &sp) in src_markers.iter().enumerate() {
                    let tp = cand.transform_point(sp);
                    for (di, &dp) in dst_markers.iter().enumerate() {
                        if !diameter_ok(si, di) {
                            continue;
                        }
                        if let Some(normals) = dst_normals
                            && let Some(&n) = normals.get(di)
                            && dot(cam_back, n) <= 0.10
                        {
                            continue;
                        }
                        let dd = sub(tp, dp);
                        let d2 = dot(dd, dd);
                        if d2 < inlier_r2 {
                            edges_buf.push((d2, si, di));
                        }
                    }
                }
                edges_buf.sort_by(|x, y| x.0.total_cmp(&y.0));
                used_src.fill(false);
                used_dst.fill(false);
                let mut pairs = Vec::new();
                let mut sum_d2 = 0.0;
                for &(d2, si, di) in &edges_buf {
                    if !used_src[si] && !used_dst[di] {
                        used_src[si] = true;
                        used_dst[di] = true;
                        pairs.push((src_markers[si], dst_markers[di]));
                        sum_d2 += d2;
                    }
                }
                if !pairs.is_empty() {
                    let rms = (sum_d2 / pairs.len() as f64).sqrt();
                    let is_better = pairs.len() > best_pairs.len()
                        || (pairs.len() == best_pairs.len() && rms < best_rms);
                    if is_better {
                        if let Some(prev_best) = best_pose
                            && poses_distinct(&cand, &prev_best)
                            && (best_pairs.len() > second_inliers
                                || (best_pairs.len() == second_inliers && best_rms < second_rms))
                        {
                            second_inliers = best_pairs.len();
                            second_rms = best_rms;
                        }
                        best_pairs = pairs;
                        best_pose = Some(cand);
                        best_rms = rms;
                        // Early exit once we have an unambiguous 6+ marker lock with tight RMS
                        // and clear margin over any runner-up hypothesis.
                        if best_pairs.len() >= 6
                            && best_rms <= 0.60
                            && best_pairs.len() >= second_inliers + 2
                            && (!reject_ambiguous || best_pairs.len() >= src_markers.len().min(8))
                        {
                            break 'outer;
                        }
                    } else if let Some(cur_best) = best_pose
                        && poses_distinct(&cand, &cur_best)
                        && (pairs.len() > second_inliers
                            || (pairs.len() == second_inliers && rms < second_rms))
                    {
                        second_inliers = pairs.len();
                        second_rms = rms;
                    }
                }
            }
        }
    }

    let mut pose = best_pose?;
    // If an ambiguous-rejecting search truncated early on a symmetric grid with an equal-inlier
    // competing hypothesis, refuse to gamble on a shifted partial match.
    if reject_ambiguous
        && truncated
        && best_pairs.len() < src_markers.len()
        && second_inliers >= best_pairs.len()
    {
        return None;
    }
    if reject_ambiguous && second_inliers > 0 {
        let ambiguous_triple =
            best_pairs.len() <= 3 && second_inliers >= 3 && second_rms <= best_rms * 2.5 + 0.50;
        let ambiguous_tie =
            second_inliers == best_pairs.len() && second_rms <= best_rms * 2.5 + 0.50;
        let ambiguous_near_tie = best_pairs.len() <= 5
            && second_inliers + 1 == best_pairs.len()
            && best_rms > 0.15
            && second_rms < best_rms * 0.70;
        let ambiguous_grid_shift = best_pairs.len() >= 5
            && best_pairs.len() < src_markers.len()
            && second_inliers + 1 >= best_pairs.len()
            && second_rms <= best_rms;
        if ambiguous_triple || ambiguous_tie || ambiguous_near_tie || ambiguous_grid_shift {
            return None;
        }
    }
    if best_pairs.len() >= 3 {
        let s_in: Vec<[f64; 3]> = best_pairs.iter().map(|p| p.0).collect();
        let d_in: Vec<[f64; 3]> = best_pairs.iter().map(|p| p.1).collect();
        if let Some(refined) = align_correspondences(&s_in, &d_in) {
            pose = refined;
        }
    }
    let rms_mm = (best_pairs
        .iter()
        .map(|(s, d)| {
            let e = sub(pose.transform_point(*s), *d);
            dot(e, e)
        })
        .sum::<f64>()
        / best_pairs.len().max(1) as f64)
        .sqrt();

    Some(MultiScanAlignResult {
        pose,
        inliers: best_pairs.len(),
        rms_mm,
    })
}

/// Align `src` onto `dst` using optional marker constellation init followed by Point-to-Plane ICP.
pub fn auto_align_scans(
    src_pts: &[[f64; 3]],
    dst_pts: &[[f64; 3]],
    dst_normals: &[[f64; 3]],
    src_markers: Option<&[[f64; 3]]>,
    dst_markers: Option<&[[f64; 3]]>,
    icp_cfg: IcpConfig,
) -> Option<MultiScanAlignResult> {
    let init_pose = match (src_markers, dst_markers) {
        (Some(sm), Some(dm)) => auto_align_by_markers(sm, dm, 1.0, 2.0)
            .map(|r| r.pose)
            .unwrap_or_else(Pose3::identity),
        _ => Pose3::identity(),
    };

    let icp = icp_point_to_plane(src_pts, dst_pts, dst_normals, init_pose, icp_cfg)?;
    Some(MultiScanAlignResult {
        pose: icp.pose,
        inliers: icp.inliers,
        rms_mm: icp.rms_error_mm,
    })
}

/// Borrowed view of one aligned scan ready for multi-scan merging or TSDF fusion.
pub struct AlignedScanRef<'a> {
    pub points: &'a [[f64; 3]],
    pub normals: &'a [[f64; 3]],
    pub colors: Option<&'a [[u8; 3]]>,
    pub pose: Pose3,
}

/// Merge N aligned scans into a single voxel-deduplicated point cloud (`(positions, normals)`).
pub fn merge_point_clouds(
    scans: &[AlignedScanRef<'_>],
    voxel_mm: f64,
) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let vs = voxel_mm.max(0.02);
    let mut grid: HashMap<[i32; 3], ([f64; 3], [f64; 3], usize)> = HashMap::default();

    for scan in scans {
        for (p, n) in scan.points.iter().zip(scan.normals.iter()) {
            let pw = scan.pose.transform_point(*p);
            let nw = scan.pose.transform_normal(*n);
            let key = [
                (pw[0] / vs).floor() as i32,
                (pw[1] / vs).floor() as i32,
                (pw[2] / vs).floor() as i32,
            ];
            let e = grid.entry(key).or_insert(([0.0; 3], [0.0; 3], 0));
            e.0 = add(e.0, pw);
            e.1 = add(e.1, nw);
            e.2 += 1;
        }
    }

    let mut out_pts = Vec::with_capacity(grid.len());
    let mut out_nrms = Vec::with_capacity(grid.len());
    for (sp, sn, count) in grid.into_values() {
        out_pts.push(scale(sp, 1.0 / count as f64));
        out_nrms.push(normalize(sn));
    }
    (out_pts, out_nrms)
}

/// Merge N aligned scans into a single voxel-deduplicated point cloud with averaged RGB colors.
#[allow(clippy::type_complexity)]
pub fn merge_point_clouds_with_colors(
    scans: &[AlignedScanRef<'_>],
    voxel_mm: f64,
) -> (Vec<[f64; 3]>, Vec<[f64; 3]>, Vec<[u8; 3]>) {
    let m = merge_supported(scans, voxel_mm, None).expect("uniform merge");
    (m.points, m.normals, m.colors)
}

pub struct MergedDisplay {
    pub points: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub quality: Option<Vec<f32>>,
    /// Ownership is determined before averaging: floating point means can round across boundaries.
    pub cells: Vec<[i32; 3]>,
}

/// A merged display cell has at most its best source's relative confidence.
/// No claim of independent acquisition across nested aliases. RGB uses a separate mean.
pub fn merge_supported(
    scans: &[AlignedScanRef<'_>],
    voxel_mm: f64,
    quality: Option<&[&[f32]]>,
) -> Result<MergedDisplay, &'static str> {
    if quality.is_some_and(|qs| {
        qs.len() != scans.len()
            || qs.iter().zip(scans).any(|(q, s)| {
                q.len() != s.points.len() || q.iter().any(|v| !(0.0..=1.0).contains(v))
            })
    }) {
        return Err("invalid merge evidence");
    }
    let vs = voxel_mm.max(0.02);
    let mut grid: HashMap<[i32; 3], ([f64; 3], [f64; 3], [f64; 3], usize, f64, f32)> =
        HashMap::default();

    for (s, scan) in scans.iter().enumerate() {
        let default_col = [200u8, 214, 232];
        for (i, (p, n)) in scan.points.iter().zip(scan.normals.iter()).enumerate() {
            let pw = scan.pose.transform_point(*p);
            let nw = scan.pose.transform_normal(*n);
            let c = scan
                .colors
                .and_then(|cols| cols.get(i).copied())
                .unwrap_or(default_col);
            let key = [
                (pw[0] / vs).floor() as i32,
                (pw[1] / vs).floor() as i32,
                (pw[2] / vs).floor() as i32,
            ];
            let e = grid.entry(key).or_default();
            let q = quality.map_or(1., |qs| qs[s][i]);
            // Zero-support patches may display alone, never bias measured neighbors.
            if q > 0. && e.5 == 0. {
                e.0 = [0.; 3];
                e.1 = [0.; 3];
                e.4 = 0.;
            }
            let w = if q == 0. && e.5 == 0. {
                1.
            } else {
                f64::from(q)
            };
            e.0 = add(e.0, scale(pw, w));
            e.1 = add(e.1, scale(nw, w));
            e.4 += w;
            e.5 = e.5.max(q);
            e.2[0] += c[0] as f64;
            e.2[1] += c[1] as f64;
            e.2[2] += c[2] as f64;
            e.3 += 1;
        }
    }

    let mut out_pts = Vec::with_capacity(grid.len());
    let mut out_nrms = Vec::with_capacity(grid.len());
    let mut out_cols = Vec::with_capacity(grid.len());
    let mut out_quality = quality.map(|_| Vec::with_capacity(grid.len()));
    let mut cells = Vec::with_capacity(grid.len());
    for (key, (sp, sn, sc, count, weight, best)) in grid {
        cells.push(key);
        let inv = 1.0 / count as f64;
        out_pts.push(scale(sp, 1. / weight));
        if let Some(q) = &mut out_quality {
            q.push(best);
        }
        out_nrms.push(normalize(sn));
        out_cols.push([
            (sc[0] * inv).round().clamp(0.0, 255.0) as u8,
            (sc[1] * inv).round().clamp(0.0, 255.0) as u8,
            (sc[2] * inv).round().clamp(0.0, 255.0) as u8,
        ]);
    }
    Ok(MergedDisplay {
        points: out_pts,
        normals: out_nrms,
        colors: out_cols,
        quality: out_quality,
        cells,
    })
}

/// Fuse N aligned scans directly into a single unified TSDF volume and extract a seamless mesh.
pub fn merge_scans_to_mesh(scans: &[AlignedScanRef<'_>], voxel_size_mm: f32) -> TsdfMesh {
    let mut vol = TsdfVolume::new(voxel_size_mm);
    for scan in scans {
        vol.integrate_points(scan.points, scan.normals, scan.colors, &scan.pose);
    }
    vol.extract_mesh(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::exp_so3;

    #[test]
    fn marker_constellation_auto_align_recovers_150_degree_flip() {
        // Large 150° rotation + 120 mm translation (impossible for ICP alone)
        let gt = Pose3 {
            r: exp_so3([0.6, 2.2, -1.1]),
            t: [85.0, -42.0, 120.0],
        };
        let src_m = vec![
            [0.0, 0.0, 0.0],
            [35.0, 4.0, 2.0],
            [12.0, 48.0, -5.0],
            [62.0, 55.0, 18.0],
            [-18.0, 25.0, 31.0],
        ];
        // Shuffled destination order + extra unrelated marker
        let mut dst_m: Vec<[f64; 3]> = src_m.iter().rev().map(|p| gt.transform_point(*p)).collect();
        dst_m.push([500.0, -300.0, 200.0]);

        let res = auto_align_by_markers(&src_m, &dst_m, 0.5, 1.0).expect("aligned");
        assert_eq!(res.inliers, 5);
        assert!(res.rms_mm < 1e-4, "rms={}", res.rms_mm);
    }

    #[test]
    fn pca_normal_estimation_recovers_plane_normal() {
        let mut pts = Vec::new();
        for x in 0..6 {
            for y in 0..6 {
                pts.push([x as f64 * 2.0, y as f64 * 2.0, 0.0]);
            }
        }
        let nrms = estimate_normals(&pts, 5.0);
        for n in nrms {
            assert!(n[2].abs() > 0.99, "expected ±Z normal, got {n:?}");
        }
    }

    #[test]
    fn normal_diagnostic_distinguishes_sparse_and_view_ray_fallbacks() {
        // A singleton takes the historical <3-neighbour default, while a collinear
        // cluster reaches PCA and is deliberately rejected as 1D.
        let sparse = estimate_normals_diagnostic(&[[4.0, 0.0, 0.0]], 9.0);
        assert_eq!(sparse[0].kind, NormalEstimateKind::TooFewNeighbors);
        assert_eq!(sparse[0].neighbors, 1);

        let line = [[1.0, 0.0, 10.0], [2.0, 0.0, 10.0], [3.0, 0.0, 10.0]];
        let diagnostics = estimate_normals_diagnostic(&line, 9.0);
        assert!(
            diagnostics
                .iter()
                .all(|d| d.kind == NormalEstimateKind::DegeneratePca)
        );
        assert!(
            diagnostics
                .iter()
                .zip(line)
                .all(|(d, p)| dot(d.normal, normalize([-p[0], -p[1], -p[2]])) > 0.999_999)
        );
    }

    #[test]
    fn normal_diagnostic_preserves_estimator_values() {
        let points = vec![
            [0.0, 0.0, 10.0],
            [1.0, 0.0, 10.0],
            [2.0, 0.0, 10.0],
            [0.0, 2.0, 10.0],
            [2.0, 2.0, 10.0],
            [80.0, 80.0, 80.0],
        ];
        let normal = estimate_normals(&points, 5.0);
        let diagnostic = estimate_normals_diagnostic(&points, 5.0);
        assert_eq!(
            normal,
            diagnostic.iter().map(|x| x.normal).collect::<Vec<_>>(),
            "diagnostic surface must not change the production normal values"
        );
    }

    #[test]
    fn fit_planar_patch_recovers_plane_and_rejects_corner() {
        let mut plane = Vec::new();
        for i in -3..=3 {
            for j in -3..=3 {
                let x = i as f64 * 2.0;
                let y = j as f64 * 2.0;
                if x * x + y * y >= 16.0 {
                    plane.push([x, y, 0.0]);
                }
            }
        }
        let (_, n) = fit_planar_patch(&plane, 0.08).expect("planar ring fits");
        assert!(n[2].abs() > 0.99, "expected ±Z normal, got {n:?}");

        // 90° L-corner has large out-of-plane variance -> must be rejected.
        let mut corner = Vec::new();
        for i in 0..5 {
            for j in 0..5 {
                corner.push([i as f64 * 2.0, j as f64 * 2.0, 0.0]);
                corner.push([0.0, j as f64 * 2.0, (i + 1) as f64 * 2.0]);
            }
        }
        assert!(
            fit_planar_patch(&corner, 0.08).is_none(),
            "90-deg corner must not produce a planar marker normal"
        );
    }

    #[test]
    fn fit_marker_surface_snaps_flat_and_bends_on_cylinder() {
        // Cylinder of radius R = 20 mm along Y axis, marker at top (0, 0, 20),
        // true outward normal = [0, 0, 1], camera viewing from 50 deg tilted angle.
        let r = 20.0f64;
        let center = [0.0, 0.0, r];
        let view_dir = normalize([0.75, 0.25, 0.61]);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for ix in -5..=5 {
            for iy in -5..=5 {
                let x = ix as f64 * 1.6;
                let y = iy as f64 * 1.6;
                if x * x + y * y > 9.5 * 9.5 {
                    continue;
                }
                let z = (r * r - x * x).sqrt();
                pts.push([x, y, z]);
                nrms.push(normalize([x, 0.0, z]));
            }
        }
        let (n, curv) = fit_marker_surface(center, view_dir, &pts, &nrms, 5.0)
            .expect("curved cylinder patch must fit");
        // Must snap flat to cylinder normal [0, 0, 1], not stay tilted toward view_dir.
        assert!(n[2] > 0.99, "expected flat cylinder normal +Z, got {n:?}");
        // Curvature along X (u_axis = ±X for normal +Z) should be ~ -1/(2R) = -0.025 mm^-1,
        // and ~0 along Y (cylinder axis).
        assert!(
            curv[0] < -0.015 && curv[0] > -0.04,
            "expected negative bend curvature along X, got {curv:?}"
        );
        assert!(
            curv[2].abs() < 0.005,
            "expected near-zero curvature along straight cylinder axis, got {curv:?}"
        );
    }

    #[test]
    fn fit_marker_surface_uses_vertex_normals_on_partial_strip() {
        // Only a narrow 1D strip of scanned vertices on one side of a tilted plane (normal [0, 0, 1]),
        // where planar PCA fails (collinear), while camera viewed from 55 deg tilt.
        let center = [0.0, 0.0, 0.0];
        let view_dir = normalize([0.8, 0.0, 0.6]);
        let pts: Vec<[f64; 3]> = (-4..=4).map(|i| [4.5, i as f64 * 1.2, 0.0]).collect();
        let nrms = vec![[0.0, 0.0, 1.0]; pts.len()];
        let (n, curv) = fit_marker_surface(center, view_dir, &pts, &nrms, 5.0)
            .expect("partial strip with vertex normals must still orient marker flat");
        assert!(n[2] > 0.99, "expected flat +Z normal, got {n:?}");
        assert_eq!(curv, [0.0, 0.0, 0.0]);
    }
}
