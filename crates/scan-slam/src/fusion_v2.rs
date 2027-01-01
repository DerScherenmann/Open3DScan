//! One-shot geometric checks on the original registered replay observations (mm).

use crate::math::{add, dot, scale, sub};
use crate::metrology::eigen_sym3_desc;

type Point = [f64; 3];
const RADIUS2: f64 = 0.75 * 0.75;
// Reserve one of 64 slots for the query itself, even with coincident samples.
const K: usize = 63;
const LIMIT: &str = "Speicherbudget für lokale Ausreißerprüfung überschritten";
const SUPPORT2: f64 = 0.38 * 0.38;

struct Sample {
    p: Point,
    frame: usize,
}

/// The budget covers sample storage. Building partitions that storage in place.
pub struct Neighborhood {
    samples: Vec<Sample>,
    limit: usize,
    ready: bool,
}

impl Neighborhood {
    pub fn new(budget_bytes: usize) -> Self {
        Self {
            samples: Vec::new(),
            limit: budget_bytes / size_of::<Sample>(),
            ready: false,
        }
    }

    pub fn push(&mut self, p: Point, frame: usize) -> Result<(), &'static str> {
        if !p.iter().all(|x| x.is_finite()) {
            return Err("Ungültiger Messpunkt");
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
        self.samples.push(Sample { p, frame });
        self.ready = false;
        Ok(())
    }

    pub fn build(&mut self, stop: &mut impl FnMut() -> bool) -> Result<(), &'static str> {
        self.ready = false;
        partition(&mut self.samples, 0, stop)?;
        self.ready = true;
        Ok(())
    }

    /// Returns (isolated, local plane outlier) for a previously pushed observation.
    pub fn classify(&self, p: Point, frame: usize) -> (bool, bool) {
        if !self.ready || !p.iter().all(|x| x.is_finite()) {
            return (false, false);
        }
        let mut query = Query {
            p,
            frame,
            skipped_self: false,
            isolated: true,
            hits: [(f64::INFINITY, 0); K],
        };
        query.search(&self.samples, 0, 0);
        (query.isolated, query.plane_outlier(&self.samples))
    }
}

const LEAF: usize = 16;

fn partition(
    samples: &mut [Sample],
    axis: usize,
    stop: &mut impl FnMut() -> bool,
) -> Result<(), &'static str> {
    if stop() {
        return Err("Vorschau abgebrochen");
    }
    // Canonical median and leaf order also fix which equidistant points win ties.
    let compare = |a: &Sample, b: &Sample| {
        a.p[axis]
            .total_cmp(&b.p[axis])
            .then_with(|| a.p[(axis + 1) % 3].total_cmp(&b.p[(axis + 1) % 3]))
            .then_with(|| a.p[(axis + 2) % 3].total_cmp(&b.p[(axis + 2) % 3]))
            .then_with(|| a.frame.cmp(&b.frame))
    };
    if samples.len() <= LEAF {
        samples.sort_unstable_by(compare);
        return Ok(());
    }
    let (left, _, right) = samples.select_nth_unstable_by(samples.len() / 2, compare);
    partition(left, (axis + 1) % 3, stop)?;
    partition(right, (axis + 1) % 3, stop)
}

struct Query {
    p: Point,
    frame: usize,
    skipped_self: bool,
    isolated: bool,
    hits: [(f64, usize); K],
}

impl Query {
    fn visit(&mut self, s: &Sample, index: usize) {
        if !self.skipped_self && s.frame == self.frame && s.p == self.p {
            self.skipped_self = true;
            return;
        }
        let v = sub(s.p, self.p);
        let d2 = dot(v, v);
        if d2 <= SUPPORT2 && s.frame != self.frame {
            self.isolated = false;
        }
        if d2 <= RADIUS2 && d2 < self.hits[K - 1].0 {
            let pos = self.hits.partition_point(|h| h.0 <= d2);
            self.hits.copy_within(pos..K - 1, pos + 1);
            self.hits[pos] = (d2, index);
        }
    }

    fn search(&mut self, samples: &[Sample], base: usize, axis: usize) {
        if samples.len() <= LEAF {
            for (i, s) in samples.iter().enumerate() {
                self.visit(s, base + i);
            }
            return;
        }
        let mid = samples.len() / 2;
        self.visit(&samples[mid], base + mid);
        let dx = self.p[axis] - samples[mid].p[axis];
        let left = (&samples[..mid], base);
        let right = (&samples[mid + 1..], base + mid + 1);
        let (near, far) = if dx < 0. {
            (left, right)
        } else {
            (right, left)
        };
        let next = (axis + 1) % 3;
        self.search(near.0, near.1, next);
        // Isolation is a separate radius query, not limited by the nearest 64.
        let bound = dx * dx;
        if (self.isolated && bound <= SUPPORT2) || (bound <= RADIUS2 && bound < self.hits[K - 1].0)
        {
            self.search(far.0, far.1, next);
        }
    }

    fn plane_outlier(&self, samples: &[Sample]) -> bool {
        // Filter by frame only AFTER selecting the nearest observations.
        let mut offsets = [[0.; 3]; K];
        let mut n = 0;
        let mut center = [0.; 3];
        for &(d2, index) in &self.hits {
            if d2 > RADIUS2 {
                break;
            }
            let s = &samples[index];
            if s.frame != self.frame {
                let offset = sub(s.p, self.p);
                offsets[n] = offset;
                n += 1;
                center = add(center, scale(sub(offset, center), 1. / n as f64));
            }
        }
        if n < 12 {
            return false;
        }
        let mut cov = [[0.; 3]; 3];
        for &offset in &offsets[..n] {
            let v = sub(offset, center);
            for j in 0..3 {
                cov[j] = add(cov[j], scale(v, v[j]));
            }
        }
        let [_, (middle, _), (small, normal)] =
            eigen_sym3_desc(cov.map(|row| scale(row, 1. / n as f64)));
        small < 0.0064
            && middle > 0.025
            && dot(center, normal).abs() > 0.17_f64.max(4. * small.max(0.).sqrt())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn right_angle_edge_is_not_a_single_thin_plane() {
        let mut field = Neighborhood::new(8192);
        field.push([0.; 3], 0).unwrap();
        for i in -3..=3 {
            let x = i as f64 * 0.1;
            for depth in [0.1, 0.3, 0.5] {
                field.push([x, depth, 0.], 1).unwrap();
                field.push([x, 0., depth], 2).unwrap();
            }
        }
        field.build(&mut || false).unwrap();
        assert_eq!(field.classify([0.; 3], 0), (false, false));
    }

    #[test]
    fn tilted_plane_uses_perpendicular_distance_in_either_input_order() {
        for sign in [-1., 1.] {
            let mut field = Neighborhood::new(8192);
            let p = [10.15, 20.15, 30.];
            field.push(p, 0).unwrap();
            for i in -5..=5 {
                for j in -5..=5 {
                    let x = sign * i as f64 * 0.08;
                    let z = sign * j as f64 * 0.12;
                    field.push([10. + x, 20. - x, 30. + z], 1).unwrap();
                }
            }
            field.build(&mut || false).unwrap();
            assert_eq!(field.classify(p, 0), (false, true));
        }
    }

    fn plane(distance: f64, count: usize, same_frame: usize, noise: f64) -> (bool, bool) {
        let mut field = Neighborhood::new(8192);
        let p = [0., distance, 0.];
        field.push(p, 0).unwrap();
        for _ in 0..same_frame {
            field.push(p, 0).unwrap();
        }
        for i in 0..count {
            let x = if i & 1 == 0 { -0.2 } else { 0.2 };
            let z = if i & 2 == 0 { -0.2 } else { 0.2 };
            let y = if i & 4 == 0 { noise } else { -noise };
            field.push([x, y, z], 1).unwrap();
        }
        field.build(&mut || false).unwrap();
        field.classify(p, 0)
    }

    #[test]
    fn plane_needs_twelve_foreign_samples_including_self_in_the_64() {
        assert_eq!(plane(0.2, 12, 51, 0.), (false, true));
        assert_eq!(plane(0.2, 12, 52, 0.), (false, false));
        assert_eq!(plane(0.2, 11, 0, 0.), (false, false));
        assert_eq!(plane(0.17, 12, 0, 0.), (false, false));
        assert_eq!(plane(0.5, 12, 0, 0.), (true, true));
        assert_eq!(plane(0.7, 12, 0, 0.), (true, false));
    }

    #[test]
    fn fit_uses_population_variance_and_rejects_thick_or_linear_support() {
        assert_eq!(plane(0.24, 16, 0, 0.061), (false, false));
        assert_eq!(plane(0.245, 16, 0, 0.061), (false, true));
        assert_eq!(plane(0.4, 16, 0, 0.081), (true, false));
        let mut field = Neighborhood::new(4096);
        field.push([0.; 3], 0).unwrap();
        for i in -10..=10 {
            field.push([i as f64 * 0.04, 0.3, 0.3], 1).unwrap();
        }
        field.build(&mut || false).unwrap();
        assert_eq!(field.classify([0.; 3], 0), (true, false));
    }

    #[test]
    fn budget_and_cancelled_partition_never_expose_partial_results() {
        let mut field = Neighborhood::new(100 * size_of::<Sample>());
        assert!(field.push([f64::NAN; 3], 0).is_err());
        for i in 0..100 {
            field.push([i as f64; 3], 1).unwrap();
        }
        assert!(field.push([0.; 3], 2).is_err());
        assert_eq!(field.classify([0.; 3], 1), (false, false));
        let mut calls = 0;
        assert!(
            field
                .build(&mut || {
                    calls += 1;
                    calls == 3
                })
                .is_err()
        );
        assert_eq!(field.classify([0.; 3], 1), (false, false));
        field.build(&mut || false).unwrap();
        assert_eq!(field.classify([0.; 3], 1), (true, false));
    }

    #[test]
    fn isolation_uses_other_frames_even_beyond_the_first_64() {
        let mut field = Neighborhood::new(8192);
        for i in 0..80 {
            field.push([i as f64 * 0.001, 0., 0.], 0).unwrap();
        }
        field.push([-0.38, 0., 0.], 1).unwrap();
        field.build(&mut || false).unwrap();
        assert_eq!(field.classify([0.; 3], 0), (false, false));
        assert_eq!(field.classify([0.001, 0., 0.], 0), (true, false));
    }
}
