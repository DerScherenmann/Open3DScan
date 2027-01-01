//! Conservative broad phase only. `transfer_edits` remains the exact owner test.
use super::{HashSet, Request};

pub(super) struct ReplayRegion {
    cells: HashSet<[i64; 3]>,
    width: f64,
    min: [f64; 3],
    max: [f64; 3],
}

impl ReplayRegion {
    pub(super) fn new(support: &[[f32; 3]], pitch: f32, request: Request) -> Self {
        // Source-local millimetres. Include nearest-owner tolerance, the splat
        // band, dual cell, normal and pruning neighbours. Component filtering
        // needs up to another 12 adjacent faces before a component is accepted.
        let halo = if request.filter { 17.0 } else { 5.0 };
        let width = 1.03 * f64::from(pitch.max(request.voxel))
            + f64::from(request.band)
            // V2 needs tangent reach plus context for normal fitting and rejection.
            + request.v2.map_or(0., |v| f64::from(v.radius_mm) + 1.6)
            + halo * f64::from(request.voxel);
        let mut region = Self {
            cells: HashSet::new(),
            width,
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        };
        for p in support {
            let p = p.map(f64::from);
            for (i, x) in p.into_iter().enumerate() {
                region.min[i] = region.min[i].min(x - width);
                region.max[i] = region.max[i].max(x + width);
            }
            region.cells.insert(region.key(p));
        }
        region
    }

    fn key(&self, point: [f64; 3]) -> [i64; 3] {
        point.map(|x| (x / self.width).floor() as i64)
    }

    pub(super) fn contains(&self, point: [f64; 3]) -> bool {
        if (0..3).any(|i| point[i] < self.min[i] || point[i] > self.max[i]) {
            return false;
        }
        let cell = self.key(point);
        if self.cells.contains(&cell) {
            return true;
        }
        let [x, y, z] = cell;
        for i in -1..=1 {
            for j in -1..=1 {
                for k in -1..=1 {
                    if self.cells.contains(&[
                        x.saturating_add(i),
                        y.saturating_add(j),
                        z.saturating_add(k),
                    ]) {
                        return true;
                    }
                }
            }
        }
        false
    }
}
