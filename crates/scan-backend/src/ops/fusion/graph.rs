use super::*;
use scan_slam::{
    math::{add, cross, dot, norm, scale, sub},
    tracker::{SpatialPointGrid, align_correspondences},
};
type V = [f64; 3];
// Require actual three-dimensional spread of the matched observations.
fn spans(p: &[V]) -> bool {
    let c = scale(p.iter().copied().fold([0.; 3], add), 1. / p.len() as f64);
    let mut h = [[0.; 3]; 3];
    for &x in p {
        let d = sub(x, c);
        for i in 0..3 {
            h[i] = add(h[i], scale(d, d[i]));
        }
    }
    let trace = h[0][0] + h[1][1] + h[2][2];
    dot(h[0], cross(h[1], h[2])) > 1e-5 * trace.powi(3)
}
// Block coordinate minimisation of the sum of squared distances over all
// accepted reciprocal pairs. First block fixed, no sequential accumulation.
pub(in crate::ops) fn solve(
    frames: &[Vec<V>],
    stop: &AtomicBool,
) -> Result<(Vec<Pose3>, Option<f64>, usize), String> {
    let n = frames.len();
    if !(2..=64).contains(&n) {
        return Err("Optimierung benötigt 2–64 Messschritte".into());
    }
    let grids: Vec<_> = frames
        .iter()
        .map(|p| SpatialPointGrid::build(p, 0.6))
        .collect();
    let mut links = vec![Vec::new(); n];
    for i in 0..n {
        for j in 0..i {
            check(stop)?;
            let mut a = vec![];
            let mut b = vec![];
            for (k, &p) in frames[i].iter().enumerate() {
                if let Some((l, _)) = grids[j].nearest_within(&frames[j], p, 0.36) {
                    let q = frames[j][l];
                    if grids[i].nearest_within(&frames[i], q, 0.36).map(|v| v.0) == Some(k) {
                        a.push(p);
                        b.push(q);
                    }
                }
            }
            let min = 32.max(frames[i].len().max(frames[j].len()) / 2);
            if a.len() < min {
                continue;
            }
            // Median displacement rejects isolated cross-surface associations before fitting.
            let median = std::array::from_fn(|k| {
                let mut d: Vec<_> = a.iter().zip(&b).map(|(x, y)| y[k] - x[k]).collect();
                d.sort_by(f64::total_cmp);
                d[d.len() / 2]
            });
            let (a, b): (Vec<_>, Vec<_>) = a
                .into_iter()
                .zip(b)
                .filter(|(p, q)| norm(sub(sub(*q, *p), median)) < 0.12)
                .unzip();
            if a.len() < min || !spans(&a) || !spans(&b) {
                continue;
            }
            for (p, q) in a.into_iter().zip(b) {
                links[i].push((p, j, q));
                links[j].push((q, i, p));
            }
        }
    }
    let mut seen = vec![false; n];
    seen[0] = true;
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        for &(_, j, _) in &links[i] {
            if !seen[j] {
                seen[j] = true;
                stack.push(j);
            }
        }
    }
    if seen.contains(&false) {
        return Err(format!(
            "Zu wenig eindeutige räumliche Überlappung: {} von {n} Frames ohne Referenz",
            seen.iter().filter(|x| !**x).count()
        ));
    }
    let mut poses = vec![Pose3::identity(); n];
    for _ in 0..128 {
        check(stop)?;
        let mut delta = 0f64;
        for i in 1..n {
            let (src, dst): (Vec<_>, Vec<_>) = links[i]
                .iter()
                .map(|&(p, j, q)| (p, poses[j].transform_point(q)))
                .unzip();
            let pose = align_correspondences(&src, &dst).ok_or("Singuläre Zuordnung")?;
            for &p in &src {
                delta = delta.max(norm(sub(
                    pose.transform_point(p),
                    poses[i].transform_point(p),
                )));
            }
            poses[i] = pose;
        }
        if delta < 1e-6 {
            let (mut sum, mut count) = (0., 0);
            for (i, row) in links.iter().enumerate() {
                for &(p, j, q) in row {
                    let d = norm(sub(
                        poses[i].transform_point(p),
                        poses[j].transform_point(q),
                    ));
                    if !d.is_finite() || d > 0.15 {
                        return Err("Inkonsistente Zuordnungen".into());
                    }
                    sum += d * d;
                    count += 1;
                }
            }
            return Ok((poses, Some((sum / count as f64).sqrt()), count / 2));
        }
    }
    Err("Keine Konvergenz im Pose-Graph".into())
}
