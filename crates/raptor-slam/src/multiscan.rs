//! Multi-scan registration and merging:
//! - Local PCA normal estimation for raw point clouds
//! - Global 360° marker-constellation auto-alignment (congruent 3D triangle matching)
//! - Global markerless coarse-to-fine alignment (RANSAC + Point-to-Plane ICP)
//! - Multi-scan merge (voxel-averaged point cloud or unified TSDF fusion)

use std::collections::HashMap;

use crate::math::{Pose3, add, cross, dot, norm, normalize, scale, sub};
use crate::tracker::{IcpConfig, align_correspondences, icp_point_to_plane};
use crate::tsdf::{TsdfMesh, TsdfVolume};

/// Estimate unit surface normals on a raw point cloud via local 3×3 covariance PCA
/// (smallest eigenvector via 3×3 Jacobi diagonalization).
pub fn estimate_normals(points: &[[f64; 3]], radius_mm: f64) -> Vec<[f64; 3]> {
    if points.is_empty() || radius_mm <= 1e-6 {
        return vec![[0.0, 0.0, 1.0]; points.len()];
    }

    let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::new();
    for (i, p) in points.iter().enumerate() {
        let k = [
            (p[0] / radius_mm).floor() as i32,
            (p[1] / radius_mm).floor() as i32,
            (p[2] / radius_mm).floor() as i32,
        ];
        grid.entry(k).or_default().push(i);
    }

    let r2 = radius_mm * radius_mm;
    let mut normals = vec![[0.0, 0.0, 1.0]; points.len()];
    let mut nbs = Vec::with_capacity(64);

    for (i, p) in points.iter().enumerate() {
        nbs.clear();
        let cx = (p[0] / radius_mm).floor() as i32;
        let cy = (p[1] / radius_mm).floor() as i32;
        let cz = (p[2] / radius_mm).floor() as i32;
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(bucket) = grid.get(&[cx + dx, cy + dy, cz + dz]) {
                        for &j in bucket {
                            let d = sub(points[j], *p);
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
        normals[i] = smallest_eigenvector_sym3(cov);
    }
    normals
}

/// Smallest eigenvector of a 3×3 symmetric matrix via cyclic Jacobi rotations.
fn smallest_eigenvector_sym3(mut a: [[f64; 3]; 3]) -> [f64; 3] {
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
    let mut min_col = 0;
    if a[1][1] < a[min_col][min_col] {
        min_col = 1;
    }
    if a[2][2] < a[min_col][min_col] {
        min_col = 2;
    }
    normalize([v[0][min_col], v[1][min_col], v[2][min_col]])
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
    if src_markers.len() < 3 || dst_markers.len() < 3 {
        return None;
    }

    // Build all non-degenerate destination marker triangles
    let mut dst_tris: Vec<([usize; 3], [f64; 3])> = Vec::new();
    for i in 0..dst_markers.len() {
        for j in (i + 1)..dst_markers.len() {
            let dij = norm(sub(dst_markers[i], dst_markers[j]));
            if dij < 5.0 {
                continue;
            }
            for k in (j + 1)..dst_markers.len() {
                let djk = norm(sub(dst_markers[j], dst_markers[k]));
                let dki = norm(sub(dst_markers[k], dst_markers[i]));
                if djk < 5.0 || dki < 5.0 {
                    continue;
                }
                let area = norm(cross(
                    sub(dst_markers[j], dst_markers[i]),
                    sub(dst_markers[k], dst_markers[i]),
                ));
                if area < 10.0 {
                    continue;
                }
                dst_tris.push(([i, j, k], [dij, djk, dki]));
            }
        }
    }

    let inlier_r2 = inlier_tol_mm * inlier_tol_mm;
    let mut best_pose: Option<Pose3> = None;
    let mut best_pairs: Vec<([f64; 3], [f64; 3])> = Vec::new();

    const PERMS: [[usize; 3]; 6] = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];

    for a in 0..src_markers.len() {
        for b in (a + 1)..src_markers.len() {
            let dab = norm(sub(src_markers[a], src_markers[b]));
            if dab < 5.0 {
                continue;
            }
            for c in (b + 1)..src_markers.len() {
                let dbc = norm(sub(src_markers[b], src_markers[c]));
                let dca = norm(sub(src_markers[c], src_markers[a]));
                if dbc < 5.0 || dca < 5.0 {
                    continue;
                }
                let src_tri = [src_markers[a], src_markers[b], src_markers[c]];

                for &(d_idx, _d_edges) in &dst_tris {
                    for perm in PERMS {
                        let d0 = dst_markers[d_idx[perm[0]]];
                        let d1 = dst_markers[d_idx[perm[1]]];
                        let d2 = dst_markers[d_idx[perm[2]]];
                        if (norm(sub(d0, d1)) - dab).abs() > edge_tol_mm
                            || (norm(sub(d1, d2)) - dbc).abs() > edge_tol_mm
                            || (norm(sub(d2, d0)) - dca).abs() > edge_tol_mm
                        {
                            continue;
                        }
                        let Some(cand) = align_correspondences(&src_tri, &[d0, d1, d2]) else {
                            continue;
                        };
                        let mut pairs = Vec::new();
                        for &sp in src_markers {
                            let tp = cand.transform_point(sp);
                            let mut nearest = None;
                            let mut best_d2 = inlier_r2;
                            for &dp in dst_markers {
                                let dd = sub(tp, dp);
                                let d2 = dot(dd, dd);
                                if d2 < best_d2 {
                                    best_d2 = d2;
                                    nearest = Some(dp);
                                }
                            }
                            if let Some(dp) = nearest {
                                pairs.push((sp, dp));
                            }
                        }
                        if pairs.len() > best_pairs.len() {
                            best_pairs = pairs;
                            best_pose = Some(cand);
                        }
                    }
                }
            }
        }
    }

    let mut pose = best_pose?;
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
    let mut grid: HashMap<[i32; 3], ([f64; 3], [f64; 3], usize)> = HashMap::new();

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
}
