//! Offline-only check of alternative laser assignments against archived CAD poses.
use scan_cal::{
    geometry::{project_point, undistort_pixel},
    model::ScannerCalibration,
    triangulate::{intersect_ray_plane, uncertainty::JointModel},
};
use scan_io::derived::{FrameDerived, LaserEvidence, Registration};
use std::collections::{BTreeMap, HashMap};
type P = [f64; 3];
fn d(a: P, b: P) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum()
}
fn shifted(c: P, p: P, mm: f64) -> P {
    let scale = mm / d(c, p).sqrt();
    std::array::from_fn(|i| p[i] + scale * (p[i] - c[i]))
}
fn cell(p: P) -> [i32; 3] {
    p.map(|x| (x / 10.).floor() as i32)
}
#[derive(Default)]
struct Grid(HashMap<[i32; 3], Vec<(u32, P, P)>>);
impl Grid {
    fn add(&mut self, seq: u32, center: P, p: P) {
        self.0.entry(cell(p)).or_default().push((seq, center, p));
    }
    fn nearby(&self, c: P, p: P) -> impl Iterator<Item = (u32, P, P)> + '_ {
        let base = cell(p);
        (0..27)
            .flat_map(move |i| {
                let n = (i + 13) % 27;
                let key = [
                    base[0] + n % 3 - 1,
                    base[1] + n / 3 % 3 - 1,
                    base[2] + n / 9 - 1,
                ];
                self.0.get(&key).into_iter().flatten().copied()
            })
            .filter(move |&(_, a, b)| d(a, c) >= 400. && d(b, p) <= 100.)
    }
    fn any(&self, c: P, p: P) -> bool {
        self.nearby(c, p).next().is_some()
    }
    fn pair(&self, c: P, p: P, r: f64) -> Option<(u32, u32)> {
        assert!(r > 0. && r <= 10.);
        let mut hits = BTreeMap::new();
        for (i, a, b) in self.nearby(c, p) {
            let dist = d(p, b);
            if dist <= r * r && hits.get(&i).is_none_or(|&(_, q)| dist < d(p, q)) {
                hits.insert(i, (a, b));
            }
        }
        for (&i, &(a, b)) in &hits {
            for (&j, &(x, y)) in hits.range(i..) {
                if d(a, x) >= 400. && d(b, y) <= r * r {
                    return Some((i, j));
                }
            }
        }
        None
    }
}
fn world(pose: &[f32; 12], p: P) -> P {
    std::array::from_fn(|i| {
        f64::from(pose[i + 9])
            + (0..3)
                .map(|j| f64::from(pose[j * 3 + i]) * p[j])
                .sum::<f64>()
    })
}
fn bracket_gap(peaks: &[(f64, f64)], x: f64, y: f64) -> Option<f64> {
    bracket(peaks, x, y).map(|p| p.0)
}

fn bracket(peaks: &[(f64, f64)], x: f64, y: f64) -> Option<(f64, [usize; 2])> {
    let nearest = |below: bool| {
        peaks
            .iter()
            .copied()
            .enumerate()
            .filter(|&(_, (_, r))| (r <= y) == below && (r - y).abs() <= 6.)
            .min_by(|&(_, (a, r)), &(_, (b, s))| {
                (r - y)
                    .abs()
                    .total_cmp(&(s - y).abs())
                    .then_with(|| (a - x).abs().total_cmp(&(b - x).abs()))
            })
    };
    let (i, (a, r)) = nearest(true)?;
    let (j, (b, s)) = nearest(false)?;
    if (a - b).abs() > 4. {
        return None;
    }
    let t = (y - r) / (s - r);
    Some((a * (1. - t) + b * t - x, [i, j]))
}
// Raw horizontal residual, then the calibrated pixels expected by JointModel.
fn joint_pixels(
    peaks: &[(f64, f64)],
    width: u32,
    flip: bool,
    primary: f64,
    (x, y): (f64, f64),
) -> Option<(f64, [f64; 3])> {
    let mirror = |u| if flip { f64::from(width - 1) - u } else { u };
    let raw = mirror(x);
    let gap = bracket_gap(peaks, raw, y)?;
    Some((gap, [mirror(primary), mirror(raw + gap), y]))
}
#[derive(Default)]
pub(super) struct Audit<'a> {
    model: Option<JointModel<'a>>,
    grid: Grid,
    frames: BTreeMap<u32, (FrameDerived, LaserEvidence)>,
    centers: Vec<P>,
    counts: BTreeMap<&'static str, usize>,
    proposals: Vec<String>,
}
impl<'a> Audit<'a> {
    fn count(&mut self, label: &'static str, n: usize) {
        *self.counts.entry(label).or_default() += n;
    }
    pub(super) fn add(&mut self, f: &FrameDerived, e: &LaserEvidence) {
        self.count("frames", 1);
        if e.registration == Registration::Unavailable {
            self.count("no_pose_frames", 1);
            self.count("no_pose_points", f.points.len());
            return;
        }
        assert!(f.pose.iter().all(|v| v.is_finite()));
        let c = world(&f.pose, [0.; 3]);
        self.centers.push(c);
        for &p in &f.points {
            assert!(p.iter().all(|v| v.is_finite()));
            self.grid
                .add(f.frame_seq, c, world(&f.pose, p.map(f64::from)));
        }
        self.count("tracked_points", f.points.len());
        assert!(
            self.frames
                .insert(f.frame_seq, (f.clone(), e.clone()))
                .is_none()
        );
    }
    pub(super) fn observe(
        &mut self,
        seq: u32,
        cal: &'a ScannerCalibration,
        pipe: &scan_compute::DepthPipeline,
        left: &[u8],
        low: &[u8],
        right: &[u8],
    ) {
        let Some((f, e)) = self.frames.remove(&seq) else {
            return;
        };
        let c = world(&f.pose, [0.; 3]);
        if !self.centers.iter().any(|&a| d(a, c) >= 400.) {
            self.count("no_baseline_points", f.points.len());
            return;
        }
        let pending: Vec<_> = f
            .points
            .iter()
            .enumerate()
            .filter(|&(_, &p)| !self.grid.any(c, world(&f.pose, p.map(f64::from))))
            .collect();
        self.count("supported_original", f.points.len() - pending.len());
        if pending.is_empty() {
            return;
        }
        assert!(cal.frame_mapping.swap_cameras);
        let flip = cal.frame_mapping.flip_x;
        let mirror = |x: f64| if flip { 1919. - x } else { x };
        let mut rows = pipe
            .extract_stripes_stereo(left, right, 1920, 1200)
            .unwrap();
        pipe.refine_ir1_10bit(&mut rows[0], left, low, 1920, 1200)
            .unwrap();
        let peaks: Vec<_> = rows[0]
            .iter()
            .flatten()
            .map(|p| (p.subpixel_col, f64::from(p.row)))
            .collect();
        for (i, &p) in pending {
            let s = e.samples[i];
            let Some((u, v)) =
                project_point(p.map(f64::from), &cal.ir1_intrinsics, &cal.ir1_distortion)
            else {
                self.count("projection_failed", 1);
                continue;
            };
            let mut primary = rows[1]
                .iter()
                .flatten()
                .filter(|a| a.row == s.row && (mirror(a.subpixel_col) - u).abs() <= 0.25);
            let Some(a) = primary
                .next()
                .filter(|_| (v - f64::from(s.row)).abs() <= 0.25)
            else {
                self.count("peak_unmatched", 1);
                continue;
            };
            if primary.next().is_some() {
                self.count("peak_ambiguous", 1);
                continue;
            }
            let ray = undistort_pixel(
                mirror(a.subpixel_col),
                f64::from(s.row),
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            );
            let mut candidates = Vec::new();
            for plane in &cal.laser_planes {
                if plane.index == s.plane_index {
                    continue;
                }
                let Some(q) =
                    intersect_ray_plane(ray, plane).filter(|q| (135.0..=520.).contains(&q[2]))
                else {
                    continue;
                };
                let Some(uv) = project_point(
                    cal.ir1_to_ir2.transform_point(q),
                    &cal.ir2_intrinsics,
                    &cal.ir2_distortion,
                ) else {
                    continue;
                };
                let Some((gap, pixels)) = joint_pixels(&peaks, 1920, flip, a.subpixel_col, uv)
                else {
                    continue;
                };
                if gap.abs() <= 1.5 && self.grid.any(c, world(&f.pose, q)) {
                    candidates.push((plane, gap, pixels));
                }
            }
            let [(plane, gap, pixels)] = candidates.as_slice() else {
                self.count(
                    if candidates.is_empty() {
                        "no_alternative"
                    } else {
                        "ambiguous"
                    },
                    1,
                );
                continue;
            };
            let Some((fit, _)) = self
                .model
                .get_or_insert_with(|| JointModel::new(cal))
                .response(plane, s.row, *pixels)
                .filter(|(fit, _)| (135.0..=520.).contains(&fit.point_mm[2]))
            else {
                self.count("failed_joint", 1);
                continue;
            };
            let q = world(&f.pose, fit.point_mm);
            let Some((a, b)) = self.grid.pair(c, q, 10.) else {
                self.count("unconfirmed", 1);
                continue;
            };
            let tight = self.grid.pair(c, q, 1.).is_some();
            self.count(if tight { "pair_1mm" } else { "pair_10mm_only" }, 1);
            let [near, far] =
                [-2., 2.].map(|mm| self.grid.pair(c, shifted(c, q, mm), 1.).is_some());
            let delta = d(world(&f.pose, p.map(f64::from)), q).sqrt();
            self.proposals.push(format!(
                "{seq},{i},{},{},{},{gap},{a},{b},{tight},{},{},{},{near},{far},{delta}",
                s.row, s.plane_index, plane.index, q[0], q[1], q[2]
            ));
        }
    }
    pub(super) fn finish(self) {
        assert!(
            self.frames.is_empty(),
            "missing tracked RAW pairs: {}",
            self.frames.len()
        );
        for row in self.proposals {
            println!("{row}");
        }
        eprintln!("MULTIVIEW {:?}", self.counts);
    }
}

#[test]
fn control_moves_along_the_ray_not_the_cad_axis() {
    assert_eq!(shifted([1., 2., 3.], [4., 6., 3.], 5.), [7., 10., 3.]);
    assert_eq!(shifted([1., 2., 3.], [4., 6., 3.], -5.), [1., 2., 3.]);
}

#[test]
fn separate_centers_and_mutual_support_are_required() {
    let mut grid = Grid::default();
    let origin = [0.; 3];
    for i in 0..3 {
        grid.add(i, [i as f64 * 20., 0., 0.], [0.1, 0., 0.]);
    }
    assert!(grid.any(origin, origin));
    assert!(grid.pair(origin, origin, 1.).is_some());
    assert!(grid.pair([20., 0., 0.], origin, 1.).is_some());
    assert!(grid.pair([10., 0., 0.], origin, 1.).is_none());
    assert!(grid.pair(origin, [1.2, 0., 0.], 1.).is_none());
    assert!(!grid.any(origin, [-10., 0., 0.]));
    let mut g = Grid::default();
    g.add(1, [20., 0., 0.], [-0.7, 0., 0.]);
    g.add(2, [40., 0., 0.], [0.7, 0., 0.]);
    assert!(g.pair(origin, origin, 1.).is_none());
    g.add(2, [40., 0., 0.], [-0.1, 0., 0.]);
    assert!(g.pair(origin, origin, 1.).is_some());
}
