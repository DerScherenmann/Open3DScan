#[path = "mesh.rs"]
mod mesh;
use scan_slam::{Pose3, tracker::align_correspondences};

use scan_slam::math::{add, cross, norm, scale, sub};
use std::collections::BTreeMap;
type Point = [f64; 3];
struct Frame {
    seq: u32,
    archived: bool,
    pose: Pose3,
    obs: Vec<(usize, Point)>,
}

fn spans(points: &[Point]) -> bool {
    points.len() >= 3
        && points[1..].iter().any(|&a| {
            points[1..]
                .iter()
                .any(|&b| norm(cross(sub(a, points[0]), sub(b, points[0]))) > 1e-6)
        })
}

// Offline, unweighted alternating rigid fits. Never refit laser points.
fn solve(seed: &[Point], frames: &[Frame], iterations: usize) -> (Vec<Pose3>, usize) {
    let mut landmarks = seed.to_vec();
    let mut poses: Vec<_> = frames.iter().map(|f| f.pose).collect();
    let mut used = 0;
    for _ in 0..iterations {
        let mut sums = vec![[0.; 3]; seed.len()];
        let mut counts = vec![0usize; seed.len()];
        used = 0;
        for (frame, pose) in frames.iter().zip(&mut poses) {
            let (src, dst): (Vec<_>, Vec<_>) =
                frame.obs.iter().map(|&(i, p)| (p, landmarks[i])).unzip();
            *pose = frame.pose;
            if !spans(&src) || !spans(&dst) {
                continue;
            }
            if used > 0 {
                let Some(fit) = align_correspondences(&src, &dst) else {
                    continue;
                };
                *pose = fit;
            }
            used += 1;
            for &(i, p) in &frame.obs {
                sums[i] = add(sums[i], pose.transform_point(p));
                counts[i] += 1;
            }
        }
        for (i, p) in landmarks.iter_mut().enumerate() {
            if counts[i] > 0 {
                *p = scale(sums[i], 1. / counts[i] as f64);
            }
        }
    }
    (poses, used)
}

#[derive(Default)]
pub(super) struct Audit {
    frames: Vec<Frame>,
    seed: Vec<Point>,
    keys: BTreeMap<[u64; 3], usize>,
    unmatched: usize,
}
impl Audit {
    pub(super) fn record(
        &mut self,
        seq: u32,
        archived: bool,
        m: &scan_slam::MarkerMapMatch,
        world: &[Point],
        xyz: &[Point],
    ) {
        let mut obs = Vec::new();
        // Map pruning renumbers indices. This replay never updates admitted coordinates.
        for &idx in &m.matched_indices {
            let q = world[idx];
            let mut candidates = xyz
                .iter()
                .filter(|&&p| norm(sub(m.pose.transform_point(p), q)) <= 2.5);
            let Some(&p) = candidates.next() else {
                self.unmatched += 1;
                continue;
            };
            if candidates.next().is_some()
                || m.matched_indices
                    .iter()
                    .any(|&j| j != idx && norm(sub(m.pose.transform_point(p), world[j])) <= 2.5)
            {
                self.unmatched += 1;
                continue;
            }
            let id = *self.keys.entry(q.map(f64::to_bits)).or_insert_with(|| {
                self.seed.push(q);
                self.seed.len() - 1
            });
            assert!(!obs.iter().any(|&(i, _)| i == id));
            obs.push((id, p));
        }
        self.frames.push(Frame {
            seq,
            archived,
            pose: m.pose,
            obs,
        });
    }
    pub(super) fn report(
        &self,
        local: &BTreeMap<u32, Vec<[f32; 3]>>,
        candidates: &BTreeMap<u32, super::optical::Probes>,
        trace: bool,
        fit: super::trace::Fit,
        common: &BTreeMap<u32, [Vec<usize>; 2]>,
    ) {
        let (poses, used) = solve(&self.seed, &self.frames, 25);
        if std::env::args_os().any(|a| a == "--mesh-check") {
            mesh::compare(&self.frames, &poses, local);
        }
        let mut check = super::SurfaceCheck::default();
        let mut optical_scores = BTreeMap::<_, super::Overlap>::new();
        let labels = if trace {
            [fit.baseline().0, fit.baseline().1, fit.labels().0]
        } else {
            ["-12", "0", "12"]
        };
        let mut shifts = Vec::new();
        for (f, p) in self.frames.iter().zip(poses) {
            check.observe(f.seq, f.archived, p, &local[&f.seq]);
            if let Some(probes) = candidates.get(&f.seq) {
                let label = match f.seq {
                    1252..=1386 if !f.archived => Some("recovered"),
                    1387..=1414 if f.archived => Some("control"),
                    _ => None,
                };
                if let Some(label) = label {
                    if let Some(pair) = common.get(&f.seq) {
                        for (name, points, ids) in [
                            (fit.baseline().2, &probes[0], &pair[0]),
                            (fit.labels().1, &probes[2], &pair[1]),
                        ] {
                            let world: Vec<_> =
                                ids.iter().map(|&i| p.transform_point(points[i])).collect();
                            optical_scores.entry((label, name)).or_default().add(
                                check.grid.as_ref().unwrap(),
                                &check.reference,
                                &world,
                            );
                        }
                    }
                    for (shift, points) in labels.into_iter().zip(probes) {
                        let world: Vec<_> = points.iter().map(|&q| p.transform_point(q)).collect();
                        optical_scores.entry((label, shift)).or_default().add(
                            check.grid.as_ref().unwrap(),
                            &check.reference,
                            &world,
                        );
                    }
                }
            }
            let probe = [0., 0., 275.];
            shifts.push(norm(sub(
                p.transform_point(probe),
                f.pose.transform_point(probe),
            )));
        }
        if !optical_scores.is_empty() {
            let tag = if trace {
                "TRACE_HOLDOUT"
            } else {
                "OPTICAL_HOLDOUT"
            };
            eprintln!("{tag} {optical_scores:?}");
        }
        shifts.sort_by(f64::total_cmp);
        eprintln!(
            "BUNDLE fits={used}/{} landmarks={} unmatched={} probe_shift_mm_p50_p95_max={:?} ref={} {:?}",
            self.frames.len(),
            self.seed.len(),
            self.unmatched,
            [
                shifts[shifts.len() / 2],
                shifts[shifts.len() * 95 / 100],
                *shifts.last().unwrap()
            ],
            check.reference.len(),
            check.scores
        );
    }
}

#[test]
fn bundle_uses_late_frames_preserves_anchor_and_fallback() {
    let markers = [
        [0., 0., 250.],
        [40., 0., 250.],
        [0., 60., 250.],
        [45., 40., 255.],
    ];
    let mut frames = Vec::new();
    for i in 0..150 {
        let mut pose = Pose3::identity();
        if i == 149 {
            pose.t[0] = 1.;
        }
        frames.push(Frame {
            seq: i,
            archived: true,
            pose,
            obs: markers.iter().copied().enumerate().collect(),
        });
    }
    frames[30].obs.clear();
    let (poses, used) = solve(&markers, &frames, 10);
    assert_eq!(poses.len(), 150);
    assert_eq!(used, 149);
    assert_eq!(poses[0].t, [0.; 3]);
    assert_eq!(poses[30].t, frames[30].pose.t);
    assert!(poses[149].t[0].abs() < 0.01);
    assert_eq!(frames[149].pose.t[0], 1.);
}
