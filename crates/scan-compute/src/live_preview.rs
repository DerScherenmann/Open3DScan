//! Transient display topology for fixed-grid live scans. The fusion worker moves
//! the original Vecs into the scene; no preview data belongs in the scene API.
use scan_api::PointCloudBuffer;
use std::sync::{Arc, Mutex, OnceLock, Weak};

type Point = [f32; 3];

pub struct PreviewChunk {
    pub positions: Vec<Point>,
    key: [i32; 3],
    cells: Vec<u16>,
    samples: OnceLock<Vec<Point>>,
}

impl PreviewChunk {
    pub fn new(key: [i32; 3], positions: Vec<Point>, cells: Vec<u16>) -> Self {
        Self {
            key,
            positions,
            cells,
            samples: OnceLock::new(),
        }
    }

    // Only the renderer does this work, once per changed chunk, outside the
    // volume lock. Cell records come from TsdfChunkSurface::preview_cells.
    fn sample(&self, pitch: f32) -> Vec<Point> {
        let points = &self.positions;
        if points.len() != self.cells.len() || points.len() > 512 {
            return points.clone();
        }
        let mut lookup = [usize::MAX; 512];
        let mut choices = Vec::with_capacity(points.len());
        let seed = self.key.iter().fold(42, |s, &v| mix(s ^ v as u32));
        for (i, &record) in self.cells.iter().enumerate() {
            let cell = usize::from(record & 511);
            if lookup[cell] != usize::MAX {
                return points.clone();
            }
            lookup[cell] = i;
            choices.push(Choice {
                seed: mix(seed ^ cell as u32),
                ..Default::default()
            });
        }
        for (i, &record) in self.cells.iter().enumerate() {
            let cell = usize::from(record & 511);
            for (axis, (a, b)) in [(8, 64), (64, 1), (1, 8)].into_iter().enumerate() {
                // Same ring and diagonal as TSDF Surface Nets. Never infer a
                // face from proximity or bridge an incomplete chunk boundary.
                if record & (1 << (9 + axis)) == 0 || cell & (7 * a) == 0 || cell & (7 * b) == 0 {
                    continue;
                }
                let [j, k, l] = [cell - a, cell - a - b, cell - b].map(|c| lookup[c]);
                if [j, k, l].contains(&usize::MAX) {
                    continue;
                }
                for [u, v, w] in [[i, j, k], [i, k, l]] {
                    let area = twice_area(points[u], points[v], points[w]);
                    if !area.is_finite() || area <= 0. {
                        continue;
                    }
                    choices[u].offer(u, area, v, w);
                    choices[v].offer(v, area, w, u);
                    choices[w].offer(w, area, u, v);
                }
            }
        }
        let mut samples: Vec<Point> = Vec::with_capacity(points.len());
        let min_sq = (pitch * 0.1).powi(2);
        for (i, mut choice) in choices.into_iter().enumerate() {
            if choice.area == 0. {
                samples.push(points[i]);
                continue;
            }
            // Compare only edge-connected predecessors: a thin opposite sheet
            // never suppresses a sample. Bounded retries keep even a collapsed
            // patch finite; retain its best candidate rather than make a hole.
            let mut best = points[i];
            let mut best_sq = -1.;
            for _ in 0..12 {
                let p = choice.draw(points, i);
                let mut nearest = f32::INFINITY;
                for &j in &choice.neighbors[..choice.count] {
                    let q = samples[usize::from(j)];
                    let d = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2);
                    nearest = nearest.min(d);
                }
                if nearest > best_sq {
                    best = p;
                    best_sq = nearest;
                }
                if nearest >= min_sq {
                    break;
                }
            }
            samples.push(best);
        }
        samples
    }
}

fn twice_area(p: Point, q: Point, r: Point) -> f32 {
    let [x, y, z]: Point = std::array::from_fn(|i| q[i] - p[i]);
    let [a, b, c]: Point = std::array::from_fn(|i| r[i] - p[i]);
    let cross = [y * c - z * b, z * a - x * c, x * b - y * a];
    cross.iter().map(|v| v * v).sum::<f32>().sqrt()
}

fn mix(mut x: u32) -> u32 {
    x = (x ^ (x >> 16)).wrapping_mul(0x7feb352d);
    x = (x ^ (x >> 15)).wrapping_mul(0x846ca68b);
    x ^ (x >> 16)
}

#[derive(Default)]
struct Choice {
    area: f32,
    other: [usize; 2],
    seed: u32,
    neighbors: [u16; 12],
    count: usize,
}
impl Choice {
    // One stratum per original vertex, preserving its attribute index.
    // Fold a uniform triangle sample into the vertex's barycentric third.
    fn draw(&mut self, points: &[Point], i: usize) -> Point {
        let r = self.random().sqrt();
        let s = self.random();
        let mut weights = [1. - r, r * (1. - s), r * s];
        if weights[1] > weights[0] {
            weights.swap(0, 1);
        }
        if weights[2] > weights[0] {
            weights.swap(0, 2);
        }
        let [j, k] = self.other;
        std::array::from_fn(|d| {
            let p = points[i][d];
            p + weights[1] * (points[j][d] - p) + weights[2] * (points[k][d] - p)
        })
    }

    fn random(&mut self) -> f32 {
        self.seed = self.seed.wrapping_add(0x9e3779b9);
        (mix(self.seed) >> 8) as f32 / 16777216.
    }
    // Area-weighted reservoir over incident triangles only. No competition
    // between nearby sheets and no dependence on chunk arrival order.
    fn offer(&mut self, i: usize, area: f32, j: usize, k: usize) {
        // At most six earlier neighbours (three axes, three diagonals),
        // each incident on several triangles. Record each only once.
        for n in [j, k] {
            if n < i && !self.neighbors[..self.count].contains(&(n as u16)) {
                self.neighbors[self.count] = n as u16;
                self.count += 1;
            }
        }
        self.area += area;
        if self.random() * self.area < area {
            self.other = [j, k];
        }
    }
}

pub struct PreviewFrame {
    chunks: Vec<(usize, Arc<PreviewChunk>)>,
    allocations: [usize; 3],
    len: usize,
}

fn allocations(buf: &PointCloudBuffer) -> [usize; 3] {
    [
        buf.positions.as_ptr() as usize,
        buf.normals.as_ptr() as usize,
        buf.colors_rgba.as_ptr() as usize,
    ]
}

// A weak, bounded rendezvous for moved buffers, not a second scene store.
// Addresses are lookup hints only: never dereference them, and verify the
// original coordinates before using a chunk. Contention falls back to raw.
static RECENT: Mutex<[Weak<PreviewFrame>; 4]> = Mutex::new([const { Weak::new() }; 4]);

#[derive(Default)]
pub struct PreviewPublisher {
    frames: [Option<Arc<PreviewFrame>>; 2],
}
impl PreviewPublisher {
    pub fn publish(&mut self, buf: &PointCloudBuffer, chunks: Vec<(usize, Arc<PreviewChunk>)>) {
        let frame = Arc::new(PreviewFrame {
            chunks,
            allocations: allocations(buf),
            len: buf.positions.len(),
        });
        if let Ok(mut recent) = RECENT.try_lock() {
            recent.rotate_right(1);
            recent[0] = Arc::downgrade(&frame);
        }
        self.frames.rotate_right(1);
        self.frames[0] = Some(frame);
    }
}

impl PreviewFrame {
    pub fn lookup(buf: &PointCloudBuffer) -> Option<Arc<Self>> {
        if !buf.selected.is_empty() || buf.deviation_mm.is_some() || buf.positions.is_empty() {
            return None;
        }
        let recent = RECENT.try_lock().ok()?.clone();
        recent
            .iter()
            .filter_map(Weak::upgrade)
            .find(|f| f.allocations == allocations(buf) && f.len == buf.positions.len())
    }

    pub fn positions(
        &self,
        buf: &PointCloudBuffer,
        range: std::ops::Range<usize>,
        mut set: impl FnMut(usize, Point),
    ) {
        let first = self
            .chunks
            .partition_point(|(start, c)| *start + c.positions.len() <= range.start);
        for (start, chunk) in &self.chunks[first..] {
            if *start >= range.end {
                break;
            }
            let end = *start + chunk.positions.len();
            if buf.positions.get(*start..end) != Some(chunk.positions.as_slice()) {
                continue;
            }
            let samples = chunk
                .samples
                .get_or_init(|| chunk.sample(buf.point_spacing_mm));
            for i in range.start.max(*start)..range.end.min(end) {
                set(i, samples[i - *start]);
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_ring_or_crossing_and_degenerate_faces_keep_originals() {
        let square = vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.]];
        for cells in [vec![0, 1, 8, 9], vec![0, 1, 7, 9 | (1 << 11)], vec![]] {
            let chunk = PreviewChunk::new([0; 3], square.clone(), cells);
            assert_eq!(chunk.sample(1.), square);
        }
        let line = vec![[0.; 3], [1.; 3], [2.; 3], [3.; 3]];
        let chunk = PreviewChunk::new([0; 3], line.clone(), vec![0, 1, 8, 9 | (1 << 11)]);
        assert_eq!(chunk.sample(1.), line);
    }

    #[test]
    fn nearby_disconnected_sheets_do_not_compete() {
        let points = vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.]];
        let cells = vec![0, 1, 8, 9 | (1 << 11)];
        let first = PreviewChunk::new([0; 3], points.clone(), cells.clone()).sample(1.);
        let pair = PreviewChunk::new(
            [0; 3],
            points
                .iter()
                .copied()
                .chain(points.iter().map(|p| [p[0], p[1], 0.001]))
                .collect(),
            cells
                .iter()
                .copied()
                .chain(cells.iter().map(|c| c + 64))
                .collect(),
        );
        let samples = pair.sample(1.);
        assert_eq!(first, samples[..4]);
        assert!(samples[4..].iter().all(|p| p[2] == 0.001));
    }

    #[test]
    fn narrow_supported_strip_avoids_clusters_and_is_repeatable() {
        let points = vec![[0., 0., 0.], [0.02, 0., 0.], [0., 1., 0.], [0.02, 1., 0.]];
        let cells = vec![0, 1, 8, 9 | (1 << 11)];
        for x in 0..16 {
            let chunk = PreviewChunk::new([x, 0, 0], points.clone(), cells.clone());
            let samples = chunk.sample(1.);
            assert_eq!(samples, chunk.sample(1.));
            for i in [0, 2] {
                let a = samples[i];
                let b = samples[i + 1];
                assert!((a[0] - b[0]).hypot(a[1] - b[1]) >= 0.1, "{x}: {samples:?}");
            }
        }
    }
}
