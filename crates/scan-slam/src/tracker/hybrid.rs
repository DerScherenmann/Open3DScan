//! Short-range laser bridge. Never seeds the map or grows its own reference.
use super::*;
use crate::multiscan::{NormalEstimateKind, estimate_normals_diagnostic};
use std::collections::VecDeque;

type Point = [f64; 3];

#[derive(Default)]
pub struct HybridReference {
    frames: VecDeque<Vec<Point>>,
    last_anchor: Option<i64>,
    surface: Option<Surface>,
}

struct Surface {
    points: Vec<Point>,
    normals: Vec<Point>,
    grid: SpatialPointGrid,
}

impl Surface {
    fn new(frames: &VecDeque<Vec<Point>>) -> Self {
        // A single laser stripe is normally rank deficient. Accumulate recent
        // measured stripes in optical world coordinates; exclude ray fallbacks.
        let all: Vec<_> = frames.iter().flatten().copied().collect();
        let normals = estimate_normals_diagnostic(&all, 8.0);
        let (points, normals): (Vec<_>, Vec<_>) = all
            .into_iter()
            .zip(normals)
            .filter(|(_, n)| n.kind == NormalEstimateKind::Pca && n.neighbors >= 6)
            .map(|(p, n)| (p, n.normal))
            .unzip();
        let grid = SpatialPointGrid::build(&points, 6.);
        Self {
            points,
            normals,
            grid,
        }
    }

    fn overlap(&self, sample: &[Point], pose: Pose3) -> Option<f64> {
        let mut errors: Vec<_> = sample
            .iter()
            .filter_map(|&p| {
                let q = pose.transform_point(p);
                let (j, _) = self.grid.nearest_within(&self.points, q, 36.)?;
                Some(dot(sub(q, self.points[j]), self.normals[j]).abs())
            })
            .collect();
        if errors.len() < 36 || errors.len() * 2 < sample.len() {
            return None;
        }
        let rank = errors.len() * 3 / 4;
        Some(*errors.select_nth_unstable_by(rank, f64::total_cmp).1)
    }
}

impl HybridReference {
    pub fn anchor(&mut self, time: i64, points: &[Point], pose: Pose3) {
        if points.len() < 36 {
            return;
        }
        if self
            .last_anchor
            .is_some_and(|last| !(1..=200_000).contains(&time.saturating_sub(last)))
        {
            self.frames.clear();
        }
        if self.frames.len() == 12 {
            self.frames.pop_front();
        }
        let step = points.len().div_ceil(128);
        let sample = points
            .iter()
            .skip(self.frames.len() % step)
            .step_by(step)
            .map(|&p| pose.transform_point(p))
            .collect();
        self.frames.push_back(sample);
        self.last_anchor = Some(time);
        self.surface = None;
    }

    /// An independent check for a global marker solution. Non-overlap is
    /// unknown, not a contradiction: the scanner may have moved elsewhere.
    pub fn check_pose(&mut self, points: &[Point], pose: Pose3) -> Option<bool> {
        if self.frames.len() < 3 || points.len() < 36 {
            return None;
        }
        let sample: Vec<_> = points
            .iter()
            .step_by(points.len().div_ceil(256))
            .copied()
            .collect();
        self.surface
            .get_or_insert_with(|| Surface::new(&self.frames))
            .overlap(&sample, pose)
            .map(|q| q <= 1.5)
    }

    /// Independent marker validation, not a two-point pose fit. The full
    /// surface Hessian must constrain the pose before anchors are consulted.
    pub fn bridge(
        &mut self,
        time: i64,
        points: &[Point],
        prior: Pose3,
        map: &GlobalMarkerMap,
        markers: &[Point],
        diameters: &[f64],
    ) -> Option<Pose3> {
        if !(1..=160_000).contains(&time.saturating_sub(self.last_anchor?))
            || self.frames.len() < 3
            || markers.len() < 2
            || markers.len() != diameters.len()
            || points.len() < 36
            || points
                .iter()
                .chain(markers)
                .flatten()
                .any(|v| !v.is_finite())
            || diameters.iter().any(|d| !matches!(*d, 3.0 | 6.0))
        {
            return None;
        }
        let sample: Vec<_> = points
            .iter()
            .step_by(points.len().div_ceil(256))
            .copied()
            .collect();
        let surface = self
            .surface
            .get_or_insert_with(|| Surface::new(&self.frames));
        let result = icp_point_to_plane_with_grid(
            &sample,
            &surface.points,
            &surface.normals,
            &surface.grid,
            prior,
            IcpConfig {
                max_iterations: 6,
                max_correspondence_dist_mm: 6.,
                convergence_eps: 1e-5,
            },
        )?;
        let pose = result.pose;
        if result.rms_error_mm > 0.85
            || surface.overlap(&sample, pose)? > 0.75
            || norm(sub(pose.t, prior.t)) > 12.
            || norm(sub(
                pose.transform_point([0., 0., 275.]),
                prior.transform_point([0., 0., 275.]),
            )) > 8.
            || !is_correspondence_hessian_constrained(
                &sample,
                None,
                &surface.points,
                &surface.normals,
                &surface.grid,
                pose,
                6.,
                -1.,
            )
        {
            return None;
        }
        let pairs = map.unique_pairs_typed(markers, Some(diameters), &pose, 0.8, true);
        if pairs.len() < 2 || pairs.len() * 3 < markers.len() * 2 {
            return None;
        }
        let anchors: Vec<_> = pairs
            .iter()
            .filter_map(|&(_, i)| {
                (map.obs_counts[i] == u32::MAX
                    || map
                        .marker_quality(i)
                        .is_some_and(|q| q.score >= 65 && q.samples >= 5))
                .then_some(map.markers_world[i])
            })
            .collect();
        anchors
            .iter()
            .any(|&a| anchors.iter().any(|&b| norm(sub(a, b)) >= 20.))
            .then_some(pose)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hybrid_bridges_corner_with_two_markers_but_not_one_or_a_flat_patch() {
        let mut map = GlobalMarkerMap::new();
        let marks = [[0., 0., 300.], [35., 0., 300.]];
        for p in marks {
            map.insert_frozen(p, [0., 0., -1.], 6.);
        }
        let mut points = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                let (x, y) = (i as f64 * 2., j as f64 * 2.);
                points.extend([[x, y, 300.], [50., x, 300. + y], [x, 50., 300. + y]]);
            }
        }
        let mut cache = HybridReference::default();
        for t in 0..8 {
            cache.anchor(t * 20_000, &points, Pose3::identity());
        }
        let mut prior = Pose3::identity();
        prior.t = [0.35, -0.4, 0.5];
        let fit =
            |cache: &mut HybridReference, t, pts: &[[f64; 3]], markers: &[[f64; 3]], ds: &[f64]| {
                cache.bridge(t, pts, prior, &map, markers, ds)
            };
        let pose = fit(&mut cache, 160_000, &points, &marks, &[6.; 2]).unwrap();
        assert!(norm(pose.t) < 0.05);
        assert!(fit(&mut cache, 170_000, &points, &marks[..1], &[6.]).is_none());
        assert!(fit(&mut cache, 180_000, &points, &marks, &[3.; 2]).is_none());
        assert!(
            fit(
                &mut cache,
                190_000,
                &points,
                &[[0., 0., 300.], [30., 0., 300.]],
                &[6.; 2]
            )
            .is_none()
        );
        assert!(fit(&mut cache, 600_000, &points, &marks, &[6.; 2]).is_none());
        let flat: Vec<_> = points.into_iter().step_by(3).collect();
        let mut cache = HybridReference::default();
        for t in 0..8 {
            cache.anchor(t * 20_000, &flat, Pose3::identity());
        }
        assert_eq!(cache.check_pose(&flat, Pose3::identity()), Some(true));
        let mut displaced = Pose3::identity();
        displaced.t[2] = 3.;
        assert_eq!(cache.check_pose(&flat, displaced), Some(false));
        displaced.t[2] = 30.;
        assert_eq!(cache.check_pose(&flat, displaced), None);
        assert!(fit(&mut cache, 160_000, &flat, &marks, &[6.; 2]).is_none());
    }
}
