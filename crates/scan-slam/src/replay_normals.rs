//! Offline only. Robust plane fits on neighbouring observations from several frames.
//! All distances in mm; the caller retains original view rays for TSDF evidence.
use crate::math::{add, dot, scale, sub};
use crate::metrology::eigen_sym3_desc;

type Point = [f64; 3];
const K: usize = 32;
const LIMIT: &str = "Speicherbudget für lokale Normalen überschritten";

struct Sample {
    p: Point,
    ray: [f32; 3],
    frame: u32,
}

/// In-place median tree. A query uses only fixed-size stack buffers.
pub struct ReplayNormals {
    samples: Vec<Sample>,
    limit: usize,
    ready: bool,
}

impl ReplayNormals {
    pub fn new(bytes: usize) -> Self {
        Self {
            samples: Vec::new(),
            limit: bytes / size_of::<Sample>(),
            ready: false,
        }
    }

    pub fn push(&mut self, p: Point, ray: Point, frame: usize) -> Result<(), &'static str> {
        if !p.iter().chain(&ray).all(|x| x.is_finite()) || !(0.99..=1.01).contains(&dot(ray, ray)) {
            return Err("Ungültiger Messpunkt oder Sehstrahl");
        }
        let len = self.samples.len();
        if len >= self.limit {
            return Err(LIMIT);
        }
        if len == self.samples.capacity() {
            self.samples
                .try_reserve_exact(len.max(4096).min(self.limit - len))
                .map_err(|_| LIMIT)?;
        }
        self.ready = false;
        self.samples.push(Sample {
            p,
            ray: ray.map(|x| x as f32),
            frame: frame.try_into().map_err(|_| LIMIT)?,
        });
        Ok(())
    }

    pub fn build(&mut self, stop: &mut impl FnMut() -> bool) -> Result<(), &'static str> {
        self.ready = false;
        partition(&mut self.samples, 0, stop)?;
        self.ready = true;
        Ok(())
    }

    pub fn estimate(&self, p: Point, ray: Point) -> Point {
        self.estimate_supported(p, ray).0
    }

    /// Normal and remaining margin to the plane-fit thickness limit, in [0,1].
    /// A fallback retains the measurement with zero support and its original ray.
    /// This is not a calibrated measurement probability.
    pub fn estimate_supported(&self, p: Point, ray: Point) -> (Point, f32) {
        if !self.ready {
            return (ray, 0.);
        }
        let mut hits = [(f64::INFINITY, 0usize); K];
        nearest(&self.samples, 0, 0, p, &mut hits, None);
        self.fit(p, ray, hits)
    }

    /// Experimental single-frame line constraint only when no plane is supported.
    /// The other tilt remains unknown: keep zero plane support and the original ray for evidence.
    pub fn estimate_stripe(&self, p: Point, ray: Point, frame: usize) -> (Point, f32) {
        let plane = self.estimate_supported(p, ray);
        if !self.ready || plane != (ray, 0.) {
            return plane;
        }
        // Frame spacing is much larger than the pooled multiview spacing.
        const LIMIT2: f64 = 3. * 3.;
        let mut hits = [(LIMIT2, 0usize); 7];
        nearest(&self.samples, 0, 0, p, &mut hits, Some(frame));
        let mut cov = [[0.; 3]; 3];
        let mut count = 0;
        for (d, j) in hits {
            if d >= LIMIT2 {
                break;
            }
            let s = &self.samples[j];
            if d < 1e-10 {
                continue;
            }
            let offset = sub(s.p, p);
            for i in 0..3 {
                cov[i] = add(cov[i], scale(offset, offset[i]));
            }
            count += 1;
        }
        if count < 4 {
            return plane;
        }
        let [(a, tangent), (b, _), (c, _)] = eigen_sym3_desc(cov);
        let projected = sub(ray, scale(tangent, dot(tangent, ray)));
        let len = dot(projected, projected).sqrt();
        if a > 0.01 && b + c < 0.05 * a && len > 0.5 {
            (scale(projected, 1. / len), 0.)
        } else {
            plane
        }
    }

    /// Diagnostic retry only for ray fallbacks. Balance support for the plane
    /// fit without changing which measurements enter the volume.
    pub fn estimate_diverse(&self, p: Point, ray: Point) -> Point {
        let first = self.estimate(p, ray);
        if !self.ready || first != ray {
            return first;
        }
        let mut pool = [(0.85 * 0.85, 0usize); 96];
        nearest(&self.samples, 0, 0, p, &mut pool, None);
        let mut hits = [(f64::INFINITY, 0usize); K];
        let mut used = 0;
        for (d, j) in pool {
            if d >= 0.85 * 0.85 {
                break;
            }
            let s = &self.samples[j];
            if dot(s.ray.map(f64::from), ray) <= 0.15
                || hits[..used]
                    .iter()
                    .filter(|(_, idx)| self.samples[*idx].frame == s.frame)
                    .count()
                    >= 6
            {
                continue;
            }
            hits[used] = (d, j);
            used += 1;
            if used == K {
                break;
            }
        }
        self.fit(p, ray, hits).0
    }

    fn fit(&self, p: Point, ray: Point, hits: [(f64, usize); K]) -> (Point, f32) {
        if hits[10].0 >= 0.85 * 0.85 {
            return (ray, 0.);
        }
        let mut weights = [0.; K];
        let mut offsets = [[0.; 3]; K];
        let mut first = None;
        let mut multiple = false;
        for (i, (d, j)) in hits.into_iter().enumerate() {
            if !d.is_finite() {
                break;
            }
            let s = &self.samples[j];
            if dot(s.ray.map(f64::from), ray) <= 0.15 {
                continue;
            }
            weights[i] = (-d / (2. * 0.55 * 0.55)).exp();
            offsets[i] = sub(s.p, p);
            if weights[i] > 1e-4 {
                multiple |= *first.get_or_insert(s.frame) != s.frame;
            }
        }
        if !multiple {
            return (ray, 0.);
        }
        // Two residual reweightings, then a final rank and incidence check.
        for pass in 0..3 {
            let sum = weights.iter().sum::<f64>();
            if sum < 1e-8 {
                return (ray, 0.);
            }
            let mut center = [0.; 3];
            for i in 0..K {
                center = add(center, scale(offsets[i], weights[i] / sum));
            }
            let mut cov = [[0.; 3]; 3];
            for i in 0..K {
                let z = sub(offsets[i], center);
                for j in 0..3 {
                    cov[j] = add(cov[j], scale(z, z[j] * weights[i] / sum));
                }
            }
            let [(a, _), (b, _), (c, n)] = eigen_sym3_desc(cov);
            if pass == 2 {
                let facing = dot(n, ray);
                if b > 0.1 * a && b > 1e-10 && c < 0.35 * b && facing.abs() > 0.2 {
                    let margin = (1. - c / (0.35 * b)).clamp(0., 1.);
                    return (scale(n, facing.signum()), margin as f32);
                }
                return (ray, 0.);
            }
            for i in 0..K {
                let residual = dot(sub(offsets[i], center), n) / 0.14;
                weights[i] /= 1. + residual * residual;
            }
        }
        (ray, 0.)
    }
}

fn partition(
    samples: &mut [Sample],
    axis: usize,
    stop: &mut impl FnMut() -> bool,
) -> Result<(), &'static str> {
    if stop() {
        return Err("Vorschau abgebrochen");
    }
    if samples.len() <= 16 {
        return Ok(());
    }
    let (left, _, right) =
        samples.select_nth_unstable_by(samples.len() / 2, |a, b| a.p[axis].total_cmp(&b.p[axis]));
    partition(left, (axis + 1) % 3, stop)?;
    partition(right, (axis + 1) % 3, stop)
}

fn nearest<const N: usize>(
    samples: &[Sample],
    base: usize,
    axis: usize,
    p: Point,
    hits: &mut [(f64, usize); N],
    frame: Option<usize>,
) {
    let mut visit = |s: &Sample, i: usize| {
        if frame.is_some_and(|id| id != s.frame as usize) {
            return;
        }
        let v = sub(s.p, p);
        let d = dot(v, v);
        if d < hits[N - 1].0 {
            let j = hits.partition_point(|h| h.0 <= d);
            hits.copy_within(j..N - 1, j + 1);
            hits[j] = (d, base + i);
        }
    };
    if samples.len() <= 16 {
        for (i, s) in samples.iter().enumerate() {
            visit(s, i);
        }
        return;
    }
    let mid = samples.len() / 2;
    visit(&samples[mid], mid);
    let dx = p[axis] - samples[mid].p[axis];
    let left = (&samples[..mid], base);
    let right = (&samples[mid + 1..], base + mid + 1);
    let (near, far) = if dx < 0. {
        (left, right)
    } else {
        (right, left)
    };
    nearest(near.0, near.1, (axis + 1) % 3, p, hits, frame);
    if dx * dx < hits[N - 1].0 {
        nearest(far.0, far.1, (axis + 1) % 3, p, hits, frame);
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sparse_stripe_is_not_crowded_out_by_other_frames() {
        let mut field = ReplayNormals::new(1 << 20);
        let ray = [0., 0., 1.];
        for i in -2..=2 {
            let x = i as f64;
            field.push([x, 0., x * 0.5], ray, 7).unwrap();
        }
        for i in 0..120 {
            field.push([0., i as f64 * 0.001, 0.], ray, 8).unwrap();
        }
        field.build(&mut || false).unwrap();
        assert!(field.estimate_stripe([0.; 3], ray, 7).0[0] < -0.44);
    }

    #[test]
    fn stripe_fallback_perpendicular_to_observed_line_only() {
        let ray = [0., 0., 1.];
        for (axis, expected) in [
            ([1., 0., 0.5], [-1. / 5f64.sqrt(), 0., 2. / 5f64.sqrt()]),
            ([0., 0., 1.], ray),
            ([0., 0., 0.], ray),
        ] {
            let mut field = ReplayNormals::new(1 << 20);
            for i in -5..=5 {
                field.push(scale(axis, i as f64 * 0.05), ray, 7).unwrap();
            }
            field.build(&mut || false).unwrap();
            assert_eq!(field.estimate([0.; 3], ray), ray);
            let (n, support) = field.estimate_stripe([0.; 3], ray, 7);
            assert_eq!(support, 0.);
            assert!(dot(n, expected) > 0.999999 && (dot(n, n) - 1.).abs() < 1e-10);
            assert_eq!(field.estimate_stripe([0.; 3], ray, 8), (ray, 0.));
        }
    }

    #[test]
    fn frontal_plane_is_not_a_ray_fallback_and_step_limits_support() {
        let ray = [0., 0., 1.];
        let mut scores = Vec::new();
        for step in [0., 0.1] {
            let mut field = ReplayNormals::new(1 << 20);
            for y in -2..=2 {
                for x in -2..=2 {
                    let z = if x > 0 { step } else { 0. };
                    field
                        .push([x as f64 * 0.1, y as f64 * 0.1, z], ray, (y + 2) as usize)
                        .unwrap();
                }
            }
            field.build(&mut || false).unwrap();
            let (n, score) = field.estimate_supported([0.; 3], ray);
            assert_eq!(field.estimate([0.; 3], ray), n);
            assert_eq!(field.estimate_supported([30.; 3], ray), (ray, 0.));
            scores.push(score);
        }
        assert_eq!(scores[0], 1.);
        assert!((0.0..1.0).contains(&scores[1]));
    }

    #[test]
    fn budget_cancellation_and_degenerate_lines_fall_back_safely() {
        let ray = [0., 0., 1.];
        let mut field = ReplayNormals::new(32 * size_of::<Sample>());
        assert!(field.push([0.; 3], [0.; 3], 0).is_err());
        for i in 0..32 {
            let x = i as f64 * 0.02;
            field.push([x, 0., x], ray, i).unwrap();
        }
        assert_eq!(field.push([0.; 3], ray, 32), Err(LIMIT));
        assert!(field.build(&mut || true).is_err());
        assert_eq!(field.estimate([0.; 3], ray), ray);
        field.build(&mut || false).unwrap();
        assert_eq!(field.estimate([0.; 3], ray), ray);
    }

    #[test]
    fn dense_single_stripe_cannot_hide_adjacent_views() {
        let ray = [0., 0., 1.];
        let mut field = ReplayNormals::new(1 << 20);
        for i in -30..=30 {
            let x = i as f64 * 0.005;
            field.push([x, 0., 0.5 * x], ray, 0).unwrap();
        }
        for y in [-0.2, 0.2, -0.4, 0.4] {
            for i in -2..=2 {
                let x = i as f64 * 0.13;
                field
                    .push([x, y, 0.5 * x], ray, if y < 0. { 1 } else { 2 })
                    .unwrap();
            }
        }
        field.build(&mut || false).unwrap();
        assert_eq!(field.estimate([0.; 3], ray), ray);
        let n = field.estimate_diverse([0.; 3], ray);
        assert!((n[0] + 0.4472135955).abs() < 1e-6 && n[2] > 0.89);
    }

    #[test]
    fn estimates_tilt_only_from_independent_lines() {
        let ray = [0., 0., 1.];
        let mut field = ReplayNormals::new(1 << 20);
        for y in -3i32..=3 {
            for x in -3..=3 {
                field
                    .push(
                        [x as f64 * 0.1, y as f64 * 0.1, x as f64 * 0.05],
                        ray,
                        (y + 3) as usize,
                    )
                    .unwrap();
            }
        }
        let mut stop = || false;
        field.build(&mut stop).unwrap();
        let n = field.estimate([0.; 3], ray);
        assert!((n[0] + 0.4472135955).abs() < 1e-6 && n[2] > 0.89);
        assert_eq!(field.estimate([0.; 3], [0., 0., -1.]), [0., 0., -1.]);
        assert_eq!(field.estimate([30.; 3], ray), ray);
    }
}
