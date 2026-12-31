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
    dominant_plane(points, distance_threshold_mm, iterations, None)
}

/// Only floor removal constrains RANSAC; metrology still fits arbitrary planes.
/// `up` is world +Z in the same rigid frame as the points.
pub fn remove_floor_plane(
    points: &[[f64; 3]],
    distance_threshold_mm: f64,
    iterations: usize,
    up: [f64; 3],
) -> Option<([f64; 4], Vec<usize>)> {
    if !norm(up).is_finite() || norm(up) < 1e-6 {
        return None;
    }
    dominant_plane(points, distance_threshold_mm, iterations, Some(normalize(up)))
}

fn dominant_plane(
    points: &[[f64; 3]],
    distance_threshold_mm: f64,
    iterations: usize,
    floor_up: Option<[f64; 3]>,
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
        let mut u = [normal[0] / nl, normal[1] / nl, normal[2] / nl];
        if let Some(up) = floor_up {
            let vertical = dot(u, up);
            if vertical.abs() < 15_f64.to_radians().cos() {
                continue;
            }
            if vertical < 0.0 {
                u = u.map(|v| -v);
            }
        }
        let d = -dot(u, points[i0]);

        let mut inliers = 0usize;
        let mut below = 0;
        for p in points {
            let distance = dot(u, *p) + d;
            if distance.abs() <= distance_threshold_mm {
                inliers += 1;
            } else if floor_up.is_some() && distance < -distance_threshold_mm {
                below += 1;
            }
        }
        // A broad top face is not a floor. Allow up to 5% noise below
        // the band when fitting; those samples are NOT deleted by auto.
        if below > n / 20 {
            continue;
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

/// Remove statistical outliers using k-nearest-neighbor mean distance filtering (SOR).
///
/// For each point, computes the mean Euclidean distance to its `nb_neighbors` nearest
/// neighbors using an adaptive 3D spatial hash grid. Points whose mean distance exceeds
/// `global_mean + std_ratio * global_std` are candidates for removal. A scan edge
/// with three neighbors inside the typical mean distance still has local support.
pub fn remove_statistical_outliers(
    points: &[[f64; 3]],
    nb_neighbors: usize,
    std_ratio: f64,
) -> Vec<usize> {
    let n = points.len();
    if n <= 2 || nb_neighbors == 0 {
        return (0..n).collect();
    }
    let k = nb_neighbors.min(n - 1);
    let std_ratio = std_ratio.max(0.0);

    // Estimate surface point spacing from the two largest bounding-box extents so the
    // spatial hash cell size adapts cleanly across dense (0.2 mm) and coarse (5 mm) scans.
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for p in points {
        for a in 0..3 {
            min_p[a] = min_p[a].min(p[a]);
            max_p[a] = max_p[a].max(p[a]);
        }
    }
    let mut ext = [
        (max_p[0] - min_p[0]).max(0.0),
        (max_p[1] - min_p[1]).max(0.0),
        (max_p[2] - min_p[2]).max(0.0),
    ];
    ext.sort_by(|a, b| a.total_cmp(b));
    let area = (ext[1] * ext[2]).max(1e-6);
    // A single scan line has zero bounding-box area. Its endpoints need a
    // one-sided search horizon large enough to reach k samples, not half of k.
    let spacing = (area / n as f64).sqrt().max(ext[2] / n as f64 * k as f64 / 9.0);
    let cell = (spacing * 3.0).clamp(0.5, 50.0);
    let inv_cell = 1.0 / cell;

    let mut grid: HashMap<[i32; 3], Vec<usize>> = HashMap::default();
    grid.reserve(n / 4 + 16);
    for (idx, p) in points.iter().enumerate() {
        let key = [
            (p[0] * inv_cell).floor() as i32,
            (p[1] * inv_cell).floor() as i32,
            (p[2] * inv_cell).floor() as i32,
        ];
        grid.entry(key).or_default().push(idx);
    }

    let mut distances = vec![(f64::INFINITY, f64::INFINITY); n];
    let mut d2_buf: Vec<f64> = Vec::with_capacity(64);
    let mut valid_sum = 0.0f64;
    let mut valid_count = 0usize;

    for (idx, p) in points.iter().enumerate() {
        let cx = (p[0] * inv_cell).floor() as i32;
        let cy = (p[1] * inv_cell).floor() as i32;
        let cz = (p[2] * inv_cell).floor() as i32;
        d2_buf.clear();

        for ring in 1..=3i32 {
            for dz in -ring..=ring {
                for dy in -ring..=ring {
                    for dx in -ring..=ring {
                        if ring > 1 && dx.abs().max(dy.abs()).max(dz.abs()) != ring {
                            continue;
                        }
                        if let Some(bucket) = grid.get(&[cx + dx, cy + dy, cz + dz]) {
                            for &j in bucket {
                                if j == idx {
                                    continue;
                                }
                                let diff = sub(*p, points[j]);
                                d2_buf.push(dot(diff, diff));
                            }
                        }
                    }
                }
            }
            if d2_buf.len() >= k {
                break;
            }
        }

        if d2_buf.len() >= k {
            d2_buf.select_nth_unstable_by(k - 1, |a, b| a.total_cmp(b));
            let mean_d = d2_buf[..k].iter().map(|&d2| d2.sqrt()).sum::<f64>() / k as f64;
            distances[idx].0 = mean_d;
            valid_sum += mean_d;
            valid_count += 1;
        }
        if k >= 3 && d2_buf.len() >= 3 {
            let count = k.min(d2_buf.len());
            distances[idx].1 = *d2_buf[..count].select_nth_unstable_by(2, f64::total_cmp).1;
        }
    }

    if valid_count < 2 {
        return (0..n).collect();
    }
    let global_mean = valid_sum / valid_count as f64;
    let variance = distances
        .iter()
        .filter(|(d, _)| d.is_finite())
        .map(|&(d, _)| {
            let diff = d - global_mean;
            diff * diff
        })
        .sum::<f64>()
        / valid_count as f64;
    let threshold = global_mean + std_ratio * variance.sqrt();

    let mut keep = Vec::with_capacity(n);
    for (idx, (mean, third_squared)) in distances.into_iter().enumerate() {
        if mean <= threshold || third_squared <= global_mean * global_mean {
            keep.push(idx);
        }
    }
    keep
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

/// Flood the Euclidean radius graph. Cells only accelerate lookup; a cell
/// contact is never enough to join two surfaces. Remove hits on discovery.
pub fn connected_body(points: &[[f32; 3]], seed: u32, gap_mm: f32) -> Option<Vec<u32>> {
    let finite = |p: &[f32; 3]| p.iter().all(|v| v.is_finite());
    if !gap_mm.is_finite() || gap_mm <= 0. || !finite(points.get(seed as usize)?) {
        return None;
    }
    let gap = f64::from(gap_mm);
    let key = |p: [f32; 3]| p.map(|x| (f64::from(x) / gap).floor() as i32);
    let mut grid: HashMap<[i32; 3], Vec<u32>> = HashMap::default();
    for (i, &p) in points.iter().enumerate() {
        if i != seed as usize && finite(&p) {
            grid.entry(key(p)).or_default().push(u32::try_from(i).ok()?);
        }
    }
    let mut ids = vec![seed];
    let mut cursor = 0;
    while cursor < ids.len() {
        let p = points[ids[cursor] as usize];
        cursor += 1;
        let [a, b, c] = key(p);
        let adjacent = |v: i32| v.saturating_sub(1)..=v.saturating_add(1);
        for x in adjacent(a) {
            for y in adjacent(b) {
                for z in adjacent(c) {
                    let Some(bucket) = grid.get_mut(&[x, y, z]) else { continue };
                    bucket.retain(|&id| {
                        let q = points[id as usize];
                        let d2: f64 = (0..3).map(|k| (f64::from(p[k]) - f64::from(q[k])).powi(2)).sum();
                        if d2 <= gap * gap {
                            ids.push(id);
                            false
                        } else {
                            true
                        }
                    });
                }
            }
        }
    }
    Some(ids)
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

/// SOR proposes removals; strong geometric evidence can veto, never cause, deletion.
/// The legacy path without relative scores is unchanged.
pub fn supported_inliers(
    points: &[[f64; 3]],
    k: usize,
    ratio: f64,
    quality: Option<&[f32]>,
) -> Result<Vec<usize>, &'static str> {
    if !ratio.is_finite()
        || quality
            .is_some_and(|q| q.len() != points.len() || q.iter().any(|v| !(0.0..=1.0).contains(v)))
    {
        return Err("invalid outlier ratio or geometric quality");
    }
    let mut keep = remove_statistical_outliers(points, k, ratio);
    if let Some(q) = quality {
        keep.extend(
            q.iter()
                .enumerate()
                .filter_map(|(i, &v)| (v >= 0.5).then_some(i)),
        );
        keep.sort_unstable();
        keep.dedup();
    }
    Ok(keep)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn connected_body_uses_exact_3d_edges_not_seed_radius_or_voxel_contacts() {
        let p = [[-0.5, 0., 0.], [0.; 3], [0., 0., 0.5], [0., 0., 1.],
            [0.4, 0.4, 1.], [f32::NAN; 3], [0.; 3]];
        let mut ids = connected_body(&p, 0, 0.5).unwrap();
        ids.sort_unstable();
        assert_eq!(ids, [0, 1, 2, 3, 6]);
        assert_eq!(connected_body(&p, 0, 0.49).unwrap(), [0]);
        assert_eq!(connected_body(&p, 0, 0.6).unwrap().len(), 6);
        assert!(connected_body(&p, 5, 1.).is_none());
        assert!(connected_body(&p, 8, 1.).is_none());
        assert!(connected_body(&p, 0, f32::INFINITY).is_none());
        assert!(connected_body(&p, 0, 0.).is_none());
    }

    #[test]
    fn auto_floor_rejects_walls_and_a_larger_top_face() {
        let wall: Vec<_> = (0..100).map(|i| [0., (i%10) as f64, (i/10) as f64]).collect();
        let up = [0., 0., 1.];
        assert!(remove_floor_plane(&wall, 0.2, 120, up).is_none());
        assert!(remove_dominant_plane(&wall, 0.2, 120).is_some());
        let mut points: Vec<_> = (0..100).map(|i| [(i%10) as f64, (i/10) as f64, 3.]).collect();
        points.extend((0..150).map(|i| [(i%10) as f64, (i/10) as f64, 15.]));
        let (plane, keep) = remove_floor_plane(&points, 0.2, 120, up).unwrap();
        assert_eq!(plane, [0., 0., 1., -3.]);
        assert_eq!(keep, (100..250).collect::<Vec<_>>());
    }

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

    #[test]
    fn supported_outlier_is_protected_without_promoting_unknowns() {
        let mut p: Vec<_> = (0..100)
            .map(|i| [(i % 10) as f64, (i / 10) as f64, 0.])
            .collect();
        p.push([100., 0., 0.]);
        let mut q = vec![0.1; 101];
        assert!(
            !supported_inliers(&p, 16, 2., Some(&q))
                .unwrap()
                .contains(&100)
        );
        q[100] = 0.95;
        assert!(
            supported_inliers(&p, 16, 2., Some(&q))
                .unwrap()
                .contains(&100)
        );
        assert_eq!(
            supported_inliers(&p, 16, 2., None).unwrap(),
            remove_statistical_outliers(&p, 16, 2.)
        );
        q[0] = f32::NAN;
        assert!(supported_inliers(&p, 16, 2., Some(&q)).is_err());
    }

    #[test]
    fn outlier_filter_keeps_supported_endpoints_but_rejects_isolated_noise() {
        for spacing in [0.1, 1.0] {
            let mut line: Vec<_> = (0..100).map(|i| [i as f64 * spacing, 0., 0.]).collect();
            let all = (0..100).collect::<Vec<_>>();
            assert_eq!(supported_inliers(&line, 16, 2., None).unwrap(), all);
            line.push([125. * spacing, 0., 0.]);
            assert_eq!(supported_inliers(&line, 16, 2., None).unwrap(), all);
        }
    }

    #[test]
    fn statistical_outlier_removal_strips_floating_noise_and_respects_sigma() {
        let mut pts = Vec::new();
        // Dense 20x20 grid at 0.5 mm spacing (400 surface points)
        for x in 0..20 {
            for y in 0..20 {
                pts.push([x as f64 * 0.5, y as f64 * 0.5, 0.0]);
            }
        }
        // 5 floating outliers 3..20 mm above the surface
        let outlier_start = pts.len();
        pts.push([5.0, 5.0, 3.0]);
        pts.push([5.5, 5.0, 4.5]);
        pts.push([2.0, 8.0, 10.0]);
        pts.push([7.0, 3.0, 15.0]);
        pts.push([9.0, 9.0, 20.0]);

        let keep_loose = remove_statistical_outliers(&pts, 16, 2.0);
        let keep_strict = remove_statistical_outliers(&pts, 16, 1.0);

        // Every floating outlier must be removed at 2.0 sigma
        for idx in outlier_start..pts.len() {
            assert!(
                !keep_loose.contains(&idx),
                "floating outlier {idx} should have been removed"
            );
        }
        // Almost all surface points survive at 2.0 sigma
        assert!(keep_loose.len() >= 380, "kept={}", keep_loose.len());
        // Tighter sigma removes at least as many points as looser sigma
        assert!(keep_strict.len() <= keep_loose.len());
    }
}
