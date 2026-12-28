//! Tangential footprint for one offline, oriented cloud. A laser frame is
//! different: its directions are viewing rays, not surface normals.
use super::{HashMap, cross, dot, normalize, scale, sub};

#[derive(Clone, Copy)]
pub(super) struct Footprint {
    pub radius: f64,
    // Scaled short axis of an ellipse. Zero for circular footprints.
    pub along: [f64; 3],
}

impl Footprint {
    pub fn round(radius: f64) -> Self {
        Self {
            radius,
            along: [0.; 3],
        }
    }
}

pub(super) fn footprints(points: &[[f64; 3]], normals: &[[f64; 3]], voxel: f64) -> Vec<Footprint> {
    // Do not widen support across arbitrary unsampled space. Four cells is
    // the largest local pitch we attempt to resolve on the requested grid.
    let span = 4.0 * voxel;
    let base = 1.25 * voxel;
    let key = |p: [f64; 3]| p.map(|x| (x / span).floor() as i32);
    let mut grid = HashMap::<_, Vec<usize>>::default();
    for (i, &p) in points.iter().enumerate() {
        grid.entry(key(p)).or_default().push(i);
    }
    let mut neighbours = Vec::new();
    points
        .iter()
        .zip(normals)
        .map(|(&p, &n)| {
            let [x, y, z] = key(p);
            neighbours.clear();
            let mut nearest = [f64::INFINITY; 3];
            let mut close = None;
            let mut axis = [0.; 3];
            for dx in [0, -1, 1] {
                for dy in [0, -1, 1] {
                    for dz in [0, -1, 1] {
                        let cell = [
                            x.saturating_add(dx),
                            y.saturating_add(dy),
                            z.saturating_add(dz),
                        ];
                        let Some(bucket) = grid.get(&cell) else {
                            continue;
                        };
                        for &j in bucket {
                            let d = sub(points[j], p);
                            let r2 = dot(d, d);
                            if !r2.is_finite()
                                || r2 <= 1e-16
                                || r2 > span * span
                                || !(0.9..=1.02).contains(&dot(n, normals[j]))
                            {
                                continue;
                            }
                            // Parallel offset sheets must not set one another's pitch.
                            if dot(d, n).abs().max(dot(d, normals[j]).abs()).powi(2) > 0.0625 * r2 {
                                continue;
                            }
                            if r2 < nearest[0] {
                                axis = d;
                            }
                            if r2 < nearest[2] {
                                nearest[2] = r2;
                                nearest.sort_unstable_by(f64::total_cmp);
                            }
                            // Short-circuit only for dense support in two directions.
                            if r2 <= base * base {
                                let first = *close.get_or_insert(d);
                                if nearest[2] <= base * base
                                    && dot(first, d).powi(2) <= 0.25 * dot(first, first) * r2
                                {
                                    return Footprint::round(base);
                                }
                            }
                            neighbours.push((d, r2));
                        }
                    }
                }
            }
            // Third neighbour tolerates close pairs. Cap at a local density
            // transition so an isolated point cannot determine the search scale.
            if !nearest[2].is_finite() {
                return Footprint::round(base);
            }
            let pitch = nearest[2].sqrt().min(1.4 * nearest[1].sqrt());
            let short = (0.9 * pitch).max(base);
            // Three nearest points may all lie on the same scan line. Require
            // a neighbouring line on each side before extending across rows.
            // A missing row on one side must not enlarge the local pitch.
            let transverse = normalize(cross(n, axis));
            let mut sides = [f64::INFINITY; 2];
            for &(d, r2) in &neighbours {
                let offset = dot(d, transverse);
                if offset * offset >= 0.75 * r2 {
                    let i = usize::from(offset > 0.);
                    sides[i] = sides[i].min(offset.abs());
                }
            }
            let radius = 0.9 * sides[0].min(sides[1]);
            if !sides[0].is_finite() || !sides[1].is_finite() || radius <= short {
                return Footprint::round(short);
            }
            Footprint {
                radius,
                along: scale(cross(transverse, n), ((radius / short).powi(2) - 1.).sqrt()),
            }
        })
        .collect()
}
