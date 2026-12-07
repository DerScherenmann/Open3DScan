//! Point cloud editing operations: voxel downsampling, RANSAC floor removal,
//! statistical outlier filtering, and isolated component removal.

use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};

use crate::math::{cross, dot, norm, normalize, sub};

/// Downsample a point cloud by averaging points inside each `voxel_mm` cube.
pub fn voxel_downsample(points: &[[f64; 3]], voxel_mm: f64) -> Vec<[f64; 3]> {
    if voxel_mm <= 1e-6 {
        return points.to_vec();
    }
    let mut grid: HashMap<[i32; 3], ([f64; 3], usize)> = HashMap::default();
    for &p in points {
        let key = [
            (p[0] / voxel_mm).floor() as i32,
            (p[1] / voxel_mm).floor() as i32,
            (p[2] / voxel_mm).floor() as i32,
        ];
        let e = grid.entry(key).or_insert(([0.0; 3], 0));
        e.0[0] += p[0];
        e.0[1] += p[1];
        e.0[2] += p[2];
        e.1 += 1;
    }
    grid.into_values()
        .map(|(s, c)| [s[0] / c as f64, s[1] / c as f64, s[2] / c as f64])
        .collect()
}

/// Fit the dominant plane via deterministic RANSAC and return `(plane_abcd, remaining_indices)`.
pub fn remove_dominant_plane(
    points: &[[f64; 3]],
    distance_threshold_mm: f64,
    iterations: usize,
) -> Option<([f64; 4], Vec<usize>)> {
    let n = points.len();
    if n < 3 {
        return None;
    }
    let mut best_plane = None;
    let mut best_inliers = 0usize;
    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_idx = || -> usize {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 33) as usize) % n
    };

    for _ in 0..iterations {
        let i0 = next_idx();
        let i1 = next_idx();
        let i2 = next_idx();
        if i0 == i1 || i1 == i2 || i0 == i2 {
            continue;
        }
        let normal = cross(sub(points[i1], points[i0]), sub(points[i2], points[i0]));
        let nl = norm(normal);
        if nl < 1e-6 {
            continue;
        }
        let u = [normal[0] / nl, normal[1] / nl, normal[2] / nl];
        let d = -dot(u, points[i0]);

        let mut inliers = 0usize;
        for p in points {
            if (dot(u, *p) + d).abs() <= distance_threshold_mm {
                inliers += 1;
            }
        }
        if inliers > best_inliers {
            best_inliers = inliers;
            best_plane = Some([u[0], u[1], u[2], d]);
        }
    }

    let plane = best_plane?;
    let u = normalize([plane[0], plane[1], plane[2]]);
    let d = plane[3];
    let keep: Vec<usize> = points
        .iter()
        .enumerate()
        .filter(|(_, p)| (dot(u, **p) + d).abs() > distance_threshold_mm)
        .map(|(i, _)| i)
        .collect();
    Some((plane, keep))
}

/// Compute a unit plane `(normal, d)` passing through three non-collinear 3D points (`dot(n, p) + d = 0`).
pub fn plane_from_three_points(
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
) -> Option<([f64; 3], f64)> {
    let normal = cross(sub(p1, p0), sub(p2, p0));
    let nl = norm(normal);
    if nl < 1e-6 {
        return None;
    }
    let u = [normal[0] / nl, normal[1] / nl, normal[2] / nl];
    let d = -dot(u, p0);
    Some((u, d))
}

/// Remove points on a specified plane `dot(normal, p) + d = 0`.
///
/// - When `remove_below` is `false`, removes points within `±distance_threshold_mm` of the plane.
/// - When `remove_below` is `true`, removes the plane band AND all points on the negative-normal side
///   (`dot(u, p) + d <= distance_threshold_mm`).
pub fn remove_plane(
    points: &[[f64; 3]],
    normal: [f64; 3],
    d: f64,
    distance_threshold_mm: f64,
    remove_below: bool,
) -> Vec<usize> {
    let u = normalize(normal);
    if norm(u) < 0.5 {
        return (0..points.len()).collect();
    }
    let tol = distance_threshold_mm.max(0.0);
    points
        .iter()
        .enumerate()
        .filter(|(_, p)| {
            let signed = dot(u, **p) + d;
            if remove_below {
                signed > tol
            } else {
                signed.abs() > tol
            }
        })
        .map(|(i, _)| i)
        .collect()
}

/// Remove sparse floating noise points using a spatial-hash neighborhood density filter.
pub fn remove_sparse_outliers(
    points: &[[f64; 3]],
    radius_mm: f64,
    min_neighbors: usize,
) -> Vec<usize> {
    if radius_mm <= 1e-6 || points.is_empty() {
        return (0..points.len()).collect();
    }
    let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::default();
    for (idx, p) in points.iter().enumerate() {
        let key = [
            (p[0] / radius_mm).floor() as i32,
            (p[1] / radius_mm).floor() as i32,
            (p[2] / radius_mm).floor() as i32,
        ];
        grid.entry(key).or_default().push(idx);
    }

    let r2 = radius_mm * radius_mm;
    let mut keep = Vec::with_capacity(points.len());
    for (idx, p) in points.iter().enumerate() {
        let cx = (p[0] / radius_mm).floor() as i32;
        let cy = (p[1] / radius_mm).floor() as i32;
        let cz = (p[2] / radius_mm).floor() as i32;
        let mut count = 0usize;
        'outer: for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    if let Some(bucket) = grid.get(&[cx + dx, cy + dy, cz + dz]) {
                        for &j in bucket {
                            if j == idx {
                                continue;
                            }
                            let diff = sub(*p, points[j]);
                            if dot(diff, diff) <= r2 {
                                count += 1;
                                if count >= min_neighbors {
                                    break 'outer;
                                }
                            }
                        }
                    }
                }
            }
        }
        if count >= min_neighbors {
            keep.push(idx);
        }
    }
    keep
}

/// Keep only connected voxel clusters with at least `min_ratio` of the largest cluster's size.
pub fn remove_isolated_components(
    points: &[[f64; 3]],
    voxel_mm: f64,
    min_ratio: f64,
) -> Vec<usize> {
    if points.is_empty() || voxel_mm <= 1e-6 {
        return (0..points.len()).collect();
    }
    let mut cells: HashMap<[i32; 3], Vec<usize>> = HashMap::default();
    for (i, p) in points.iter().enumerate() {
        let k = [
            (p[0] / voxel_mm).floor() as i32,
            (p[1] / voxel_mm).floor() as i32,
            (p[2] / voxel_mm).floor() as i32,
        ];
        cells.entry(k).or_default().push(i);
    }

    let mut visited: HashSet<[i32; 3]> = HashSet::default();
    let mut clusters: Vec<Vec<usize>> = Vec::new();
    for &start in cells.keys() {
        if visited.contains(&start) {
            continue;
        }
        visited.insert(start);
        let mut stack = vec![start];
        let mut members = Vec::new();
        while let Some(c) = stack.pop() {
            if let Some(pts) = cells.get(&c) {
                members.extend_from_slice(pts);
            }
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let nb = [c[0] + dx, c[1] + dy, c[2] + dz];
                        if cells.contains_key(&nb) && visited.insert(nb) {
                            stack.push(nb);
                        }
                    }
                }
            }
        }
        clusters.push(members);
    }

    let max_size = clusters.iter().map(Vec::len).max().unwrap_or(0);
    let cutoff = ((max_size as f64) * min_ratio).max(1.0) as usize;
    let mut keep = Vec::new();
    for c in clusters {
        if c.len() >= cutoff {
            keep.extend(c);
        }
    }
    keep.sort_unstable();
    keep
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floor_removal_strips_plane_and_keeps_object() {
        let mut pts = Vec::new();
        // 100 floor points at z = 0
        for x in 0..10 {
            for y in 0..10 {
                pts.push([x as f64 * 5.0, y as f64 * 5.0, 0.0]);
            }
        }
        // 15 object points at z = 25
        for x in 0..5 {
            for y in 0..3 {
                pts.push([x as f64 * 2.0, y as f64 * 2.0, 25.0]);
            }
        }
        let (_plane, keep) = remove_dominant_plane(&pts, 0.5, 60).unwrap();
        assert_eq!(keep.len(), 15);
    }

    #[test]
    fn three_point_plane_removes_floor_and_below() {
        let mut pts = Vec::new();
        // Floor at y = 10
        for x in 0..5 {
            for z in 0..5 {
                pts.push([x as f64 * 10.0, 10.0, z as f64 * 10.0]);
            }
        }
        // Noise below floor at y = 2
        pts.push([10.0, 2.0, 10.0]);
        // Object above floor at y = 25
        pts.push([10.0, 25.0, 10.0]);
        pts.push([20.0, 30.0, 20.0]);

        let (n, d) =
            plane_from_three_points([0.0, 10.0, 0.0], [0.0, 10.0, 40.0], [40.0, 10.0, 0.0])
                .unwrap();
        // Orient normal upward (+Y)
        let (n, d) = if n[1] < 0.0 {
            ([-n[0], -n[1], -n[2]], -d)
        } else {
            (n, d)
        };
        let keep_band = remove_plane(&pts, n, d, 1.0, false);
        assert_eq!(keep_band.len(), 3); // noise below + 2 object pts
        let keep_above = remove_plane(&pts, n, d, 1.0, true);
        assert_eq!(keep_above.len(), 2); // only 2 object pts
    }
}
