use super::Pose3;
use scan_slam::math::{add, cross, dot, norm, normalize, scale, sub};
use std::collections::{HashSet, VecDeque};
type Point = [f64; 3];
type Cell = [i32; 3];
fn cell(x: Point) -> Cell {
    x.map(|v| v.floor() as i32)
}
fn grid(points: impl Iterator<Item = Point>) -> HashSet<Cell> {
    points.map(cell).collect()
}
fn support(g: &HashSet<Cell>, pose: Pose3, p: &[Point]) -> usize {
    p.iter()
        .filter(|&&q| {
            let [x, y, z] = cell(pose.transform_point(q));
            for i in -1..=1 {
                for j in -1..=1 {
                    for k in -1..=1 {
                        if g.contains(&[x + i, y + j, z + k]) {
                            return true;
                        }
                    }
                }
            }
            false
        })
        .count()
}
#[derive(Default)]
pub(crate) struct Guard {
    history: VecDeque<(i64, Pose3, Vec<Point>)>,
}
pub(crate) fn decode(a: [f64; 12]) -> Pose3 {
    Pose3 {
        r: std::array::from_fn(|r| std::array::from_fn(|c| a[c * 3 + r])),
        t: [a[9], a[10], a[11]],
    }
}
pub(super) fn angle(a: [Point; 3], b: [Point; 3]) -> f64 {
    let trace: f64 = a.into_iter().zip(b).map(|(x, y)| dot(x, y)).sum();
    ((trace - 1.) * 0.5).clamp(-1., 1.).acos().to_degrees()
}
fn adjacent(a: i64, b: i64) -> bool {
    (12000..=30000).contains(&b.saturating_sub(a))
}
impl Guard {
    pub(crate) fn remember(&mut self, t: i64, pose: Pose3, p: &[Point]) {
        if self.history.back().is_some_and(|h| !adjacent(h.0, t)) {
            self.history.clear();
        }
        if self.history.len() == 8 {
            self.history.pop_front();
        }
        self.history.push_back((
            t,
            pose,
            p.iter()
                .step_by(p.len().div_ceil(4096).max(1))
                .copied()
                .collect(),
        ));
    }
    pub(crate) fn suspicious(&self, t: i64, pose: Pose3, imu: Option<f64>) -> bool {
        self.history.back().is_some_and(|(prev, a, _)| {
            let turn = angle(a.r, pose.r);
            adjacent(*prev, t)
                && norm(sub(a.t, pose.t)) > 20.
                && turn > 5.
                && imu.is_none_or(|v| v < turn * 0.5)
        })
    }
    // Compare the same world samples under two rigid transforms. Never feed an
    // interpolated frame back into the reference used for the next decision.
    pub(crate) fn resolve(
        &mut self,
        t: i64,
        pose: Pose3,
        p: &[Point],
        imu: Option<f64>,
        next: Option<(i64, Pose3, &[Point])>,
    ) -> Option<(Pose3, usize, usize)> {
        let (end, b, q) = next?;
        if !self.suspicious(t, pose, imu) || !adjacent(t, end) || p.len() < 100 || q.len() < 100 {
            return None;
        }
        let &(start, a, _) = self.history.back()?;
        if norm(sub(a.t, b.t)) > 0.5 * norm(sub(a.t, pose.t))
            || angle(a.r, b.r) > 0.5 * angle(a.r, pose.r)
        {
            return None;
        }
        let u = (t - start) as f64 / (end - start) as f64;
        let mix = |x, y| add(scale(x, 1. - u), scale(y, u));
        let x = normalize(mix(a.r[0], b.r[0]));
        let z = normalize(cross(x, mix(a.r[1], b.r[1])));
        let candidate = Pose3 {
            r: [x, cross(z, x), z],
            t: mix(a.t, b.t),
        };
        let g = grid(
            self.history
                .iter()
                .flat_map(|h| h.2.iter())
                .chain(q)
                .copied(),
        );
        let old = support(&g, Pose3::identity(), p);
        if old * 100 > 25 * p.len() {
            return None;
        }
        let new = support(&g, candidate.compose(&pose.inverse()), p);
        if new * 100 < 55 * p.len() || new * 100 < old * 100 + 35 * p.len() {
            return None;
        }
        self.history.clear();
        Some((candidate, old * 100 / p.len(), new * 100 / p.len()))
    }
}
#[cfg(test)]
mod tests;
