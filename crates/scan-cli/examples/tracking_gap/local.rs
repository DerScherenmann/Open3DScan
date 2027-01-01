use super::*;
use scan_slam::tracker::SpatialPointGrid;

#[test]
fn bridge_requires_no_multiview_contradiction() {
    let p = [0.; 3];
    let n = [0., 0., 1.];
    let mut pts = vec![];
    for y in [-0.4, 0., 0.4] {
        pts.extend([[0., y, 0.], [0.8, y, 0.]]);
    }
    let mut f = Field::new(&pts);
    let a = [0.4, 0., 1.];
    let b = [0.5, 0., 1.];
    let r = normalize([0.1, 0., 1.]);
    f.observe(0, a, n);
    f.observe(0, b, r);
    assert_eq!(f.radius_for(p, n, Mode::Sight), 0.45);
    f.observe(1, [0.4, 0., 0.1], n);
    f.observe(2, [0.5, 0., -1.], r);
    f.observe(3, [0.9, 0., 1.], r);
    assert_eq!(f.radius_for(p, n, Mode::Sight), 0.45);
    f.observe(4, b, r);
    assert_eq!(f.radius_for(p, n, Mode::Sight), 0.30);
    assert_eq!(f.radius_for(p, n, Mode::Directed), 0.45);
}

#[test]
fn deep_background_requires_two_distinct_views_and_forward_segments() {
    let mut f = Field::new(&[]);
    let mid = [-0.01, 0., 0.];
    let n = [0., 0., 1.];
    let r = normalize([0.1, 0., 1.]);
    f.observe_deep(0, add(mid, scale(n, 32.)), n, 250.);
    f.observe_deep(1, add(mid, scale(r, 33.)), r, 20.);
    f.observe_deep(2, add(mid, scale(r, 41.)), r, 250.);
    f.observe_deep(3, add(mid, scale(n, 30.)), n, 250.);
    assert!(!f.through(mid, n));
    f.observe_deep(4, add(mid, scale(r, 31.9)), r, 250.);
    assert!(f.through(mid, n));
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Mode {
    AnyMiss,
    Directed,
    Sight,
    Deep,
}

// Fixed experimental distances in mm for a 0.30 mm voxel grid.
type Views = std::collections::HashMap<[i32; 3], Vec<(usize, u8)>>;
pub(super) struct Field<'a> {
    points: &'a [Point],
    grid: SpatialPointGrid,
    views: Views,
    rays: Vec<(usize, Point, Point, f64)>,
    pub(super) singles: std::cell::Cell<usize>,
}
impl<'a> Field<'a> {
    fn cell(p: Point) -> [i32; 3] {
        p.map(|x| (x / 2.5).floor() as i32)
    }
    pub(super) fn observe(&mut self, frame: usize, q: Point, ray: Point) {
        let idx = self.rays.len();
        self.rays.push((frame, q, ray, 2.3));
        self.views.entry(Self::cell(q)).or_default().push((idx, 0));
    }
    pub(super) fn observe_deep(&mut self, frame: usize, q: Point, ray: Point, distance: f64) {
        if !distance.is_finite() || distance <= 0.6 {
            return;
        }
        let idx = self.rays.len();
        self.rays.push((frame, q, ray, distance.min(40.)));
        // Half segment + lateral tolerance < cell width. Search all 27 neighbours.
        for s in 0..10u8 {
            let start = 4. * f64::from(s);
            if start >= distance {
                break;
            }
            let center = sub(q, scale(ray, start + 2.));
            self.views
                .entry(Self::cell(center))
                .or_default()
                .push((idx, s));
        }
    }
    // Training rays only. A nearer return or a missing measurement says nothing.
    fn through(&self, mid: Point, n: Point) -> bool {
        let [x, y, z] = Self::cell(mid);
        let mut hits: Vec<(usize, Point)> = Vec::new();
        for i in x - 1..=x + 1 {
            for j in y - 1..=y + 1 {
                for k in z - 1..=z + 1 {
                    let Some(bin) = self.views.get(&[i, j, k]) else {
                        continue;
                    };
                    for &(idx, s) in bin {
                        let (id, q, r, limit) = self.rays[idx];
                        let c = dot(n, r);
                        if c.abs() < 0.5 {
                            continue;
                        }
                        let delta = sub(q, mid);
                        let t = dot(delta, n) / c;
                        if !(0.6..=limit).contains(&t) || ((t / 4.) as u8).min(9) != s {
                            continue;
                        }
                        let err = sub(delta, scale(r, t));
                        if dot(err, err) > 0.15 * 0.15 {
                            continue;
                        }
                        if hits.iter().any(|&(other, v)| {
                            other != id && dot(v, r) > 0. && dot(sub(v, r), sub(v, r)) > 0.02 * 0.02
                        }) {
                            return true;
                        }
                        hits.push((id, r));
                    }
                }
            }
        }
        if !hits.is_empty() {
            self.singles.set(self.singles.get() + 1);
        }
        false
    }
    pub(super) fn new(points: &'a [Point]) -> Self {
        Self {
            points,
            grid: SpatialPointGrid::build(points, 0.18),
            views: Views::new(),
            rays: Vec::new(),
            singles: std::cell::Cell::new(0),
        }
    }
    #[cfg(test)]
    fn radius(&self, p: Point, n: Point) -> f32 {
        self.radius_for(p, n, Mode::AnyMiss)
    }
    pub(super) fn radius_for(&self, p: Point, n: Point, mode: Mode) -> f32 {
        let u = normalize(cross(
            n,
            if n[0].abs() < 0.8 {
                [1., 0., 0.]
            } else {
                [0., 1., 0.]
            },
        ));
        let v = normalize(cross(n, u));
        let hit = |q| {
            self.grid
                .nearest_within(self.points, q, 0.18 * 0.18)
                .is_some_and(|(i, _)| dot(sub(self.points[i], p), n).abs() < 0.10)
        };
        let mut boundary = false;
        for d in [u, v, scale(u, -1.), scale(v, -1.)] {
            let mid = add(p, scale(d, 0.4));
            if hit(mid) {
                continue;
            }
            let side = scale(cross(n, d), 0.4);
            let back = sub(p, scale(d, 0.4));
            // Look for a populated strip behind a void. At a curved rim one
            // flank can already meet the surface again; require a deeper void.
            let offsets = [side, scale(side, -1.)];
            boundary |= mode == Mode::AnyMiss
                || (hit(back)
                    && offsets.iter().all(|&o| hit(add(back, o)))
                    && offsets.iter().any(|&o| hit(add(p, o)) && !hit(add(mid, o)))
                    && !hit(add(p, scale(d, 0.6))));
            let end = add(mid, scale(d, 0.4));
            if !hit(end) {
                continue;
            }
            if [-1., 1.].into_iter().all(|s| {
                let offset = scale(side, s);
                hit(add(p, offset)) && hit(add(end, offset)) && !hit(add(mid, offset))
            }) {
                return if matches!(mode, Mode::Sight | Mode::Deep) && self.through(mid, n) {
                    0.30
                } else {
                    0.45
                };
            }
        }
        if boundary { 0.30 } else { 0.375 }
    }
}

#[test]
fn sparse_returns_are_not_in_themselves_edges() {
    let p = [0.; 3];
    let n = [0., 0., 1.];
    let mut pts = vec![p, [-0.4, 0., 0.]];
    assert_eq!(Field::new(&pts).radius_for(p, n, Mode::Directed), 0.375);
    for y in [-0.4, 0.4] {
        pts.extend([[0., y, 0.], [-0.4, y, 0.]]);
    }
    assert_eq!(Field::new(&pts).radius_for(p, n, Mode::Directed), 0.30);
    pts.extend([[0.4, -0.4, 0.], [0.4, 0.4, 0.]]);
    assert_eq!(Field::new(&pts).radius_for(p, n, Mode::Directed), 0.375);
    pts.extend([[0.4, 0., 0.9]]);
    assert_eq!(Field::new(&pts).radius_for(p, n, Mode::Directed), 0.375);
}

#[test]
fn wider_only_for_supported_coplanar_gap() {
    let p = [0., 0., 0.];
    let n = [0., 0., 1.];
    let mut pts = vec![p];
    for y in [-0.4, 0., 0.4] {
        pts.push([0.8, y, 0.9]);
    }
    assert_eq!(Field::new(&pts).radius(p, n), 0.30);
    pts.push([0.8, 0., 0.]);
    assert_eq!(Field::new(&pts).radius(p, n), 0.30);
    pts.extend([
        [0.8, -0.4, 0.],
        [0.8, 0.4, 0.],
        [0., -0.4, 0.],
        [0., 0.4, 0.],
    ]);
    assert_eq!(Field::new(&pts).radius(p, n), 0.45);
}

#[test]
fn invalid_radii_are_atomic() {
    let mut vol = TsdfVolume::new(0.30);
    let p = [[0., 0., 250.]; 2];
    let n = [[0., 0., 1.]; 2];
    for r in [&[0.3][..], &[0.3, f32::NAN], &[0.3, 1.1]] {
        assert!(
            vol.integrate_frame_local(&p, &n, &n, 3., r, &FusionWeighting::UNIFORM)
                .is_err()
        );
        assert_eq!(vol.voxel_count(), 0);
    }
    vol.integrate_frame_local(&p, &n, &n, 3., &[0.3, 0.45], &FusionWeighting::UNIFORM)
        .unwrap();
    assert!(vol.voxel_count() > 0);
}
