//! Incremental dirty-chunk TSDF surface cache for instant live scan display.
use scan_api::PointCloudBuffer;
use scan_slam::tsdf::TsdfVolume;
use std::collections::HashMap;
use std::time::{Duration, Instant};

struct ChunkEntry {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    colors_rgba: Vec<[u8; 4]>,
    quality: Vec<f32>,
    bounds_mm: [[f32; 3]; 2],
}

#[derive(Default)]
pub(super) struct LiveSurfaceCache {
    chunks: HashMap<[i32; 3], ChunkEntry>,
    total_vertices: usize,
}

impl LiveSurfaceCache {
    pub fn clear(&mut self) {
        self.chunks.clear();
        self.total_vertices = 0;
    }

    pub fn is_empty(&self) -> bool {
        self.total_vertices == 0
    }

    /// Re-extract only chunks dirtied since the previous call.
    /// Returns `Some(elapsed)` when at least one chunk was processed.
    pub fn update_dirty(
        &mut self,
        volume: &mut TsdfVolume,
        min_weight: f32,
        min_obs_frames: u16,
    ) -> Option<Duration> {
        let dirty = volume.take_dirty_chunks();
        if dirty.is_empty() {
            return None;
        }
        let start = Instant::now();
        let extracted = volume.extract_chunks_surface(&dirty, min_weight, min_obs_frames);
        for (chunk, surface) in extracted {
            if let Some(prev) = self.chunks.remove(&chunk) {
                self.total_vertices -= prev.positions.len();
            }
            if surface.vertices.is_empty() {
                continue;
            }
            let mut bmin = [f32::INFINITY; 3];
            let mut bmax = [f32::NEG_INFINITY; 3];
            for p in &surface.vertices {
                for k in 0..3 {
                    bmin[k] = bmin[k].min(p[k]);
                    bmax[k] = bmax[k].max(p[k]);
                }
            }
            let colors_rgba = surface
                .colors
                .iter()
                .map(|c| [c[0], c[1], c[2], 255])
                .collect();
            self.total_vertices += surface.vertices.len();
            self.chunks.insert(
                chunk,
                ChunkEntry {
                    positions: surface.vertices,
                    normals: surface.normals,
                    colors_rgba,
                    quality: surface.quality,
                    bounds_mm: [bmin, bmax],
                },
            );
        }
        Some(start.elapsed())
    }

    /// Flatten all cached chunks into `buf`, reusing existing vector allocations.
    pub fn write_to_buffer(&self, buf: &mut PointCloudBuffer) -> (usize, [[f32; 3]; 2]) {
        buf.positions.clear();
        buf.normals.clear();
        buf.colors_rgba.clear();
        let mut quality = buf.quality.take().unwrap_or_default();
        quality.clear();

        buf.positions.reserve(self.total_vertices);
        buf.normals.reserve(self.total_vertices);
        buf.colors_rgba.reserve(self.total_vertices);
        quality.reserve(self.total_vertices);

        let mut bmin = [f32::INFINITY; 3];
        let mut bmax = [f32::NEG_INFINITY; 3];
        for entry in self.chunks.values() {
            buf.positions.extend_from_slice(&entry.positions);
            buf.normals.extend_from_slice(&entry.normals);
            buf.colors_rgba.extend_from_slice(&entry.colors_rgba);
            quality.extend_from_slice(&entry.quality);
            for k in 0..3 {
                bmin[k] = bmin[k].min(entry.bounds_mm[0][k]);
                bmax[k] = bmax[k].max(entry.bounds_mm[1][k]);
            }
        }
        buf.quality = Some(quality);
        buf.revision += 1;

        let bounds = if self.total_vertices == 0 {
            [[0.0; 3], [0.0; 3]]
        } else {
            [bmin, bmax]
        };
        (self.total_vertices, bounds)
    }

    /// Collect cached surface vertices inside an annular ring around `center` whose normals
    /// face `view_dir` (`dot > 0.15`), visiting only chunks overlapping the ring AABB.
    #[allow(dead_code)]
    pub fn collect_ring_points(
        &self,
        voxel_size_mm: f32,
        center: [f64; 3],
        view_dir: [f64; 3],
        ring_min_sq: f64,
        ring_max_sq: f64,
        out: &mut Vec<[f64; 3]>,
    ) {
        out.clear();
        if self.chunks.is_empty() {
            return;
        }
        let chunk_mm = (f64::from(voxel_size_mm) * f64::from(scan_slam::tsdf::CHUNK_SIZE)).max(0.1);
        let r = ring_max_sq.sqrt() + chunk_mm;
        let cmin = [
            ((center[0] - r) / chunk_mm).floor() as i32,
            ((center[1] - r) / chunk_mm).floor() as i32,
            ((center[2] - r) / chunk_mm).floor() as i32,
        ];
        let cmax = [
            ((center[0] + r) / chunk_mm).floor() as i32,
            ((center[1] + r) / chunk_mm).floor() as i32,
            ((center[2] + r) / chunk_mm).floor() as i32,
        ];
        for cz in cmin[2]..=cmax[2] {
            for cy in cmin[1]..=cmax[1] {
                for cx in cmin[0]..=cmax[0] {
                    let Some(entry) = self.chunks.get(&[cx, cy, cz]) else {
                        continue;
                    };
                    for (vi, vp) in entry.positions.iter().enumerate() {
                        let dx = f64::from(vp[0]) - center[0];
                        let dy = f64::from(vp[1]) - center[1];
                        let dz = f64::from(vp[2]) - center[2];
                        let d2 = dx * dx + dy * dy + dz * dz;
                        if (ring_min_sq..=ring_max_sq).contains(&d2) {
                            if let Some(vn) = entry.normals.get(vi) {
                                let vn_dot = f64::from(vn[0]) * view_dir[0]
                                    + f64::from(vn[1]) * view_dir[1]
                                    + f64::from(vn[2]) * view_dir[2];
                                if vn_dot <= 0.15 {
                                    continue;
                                }
                            }
                            out.push([f64::from(vp[0]), f64::from(vp[1]), f64::from(vp[2])]);
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn patch_samples(x_offset: i32) -> Vec<[f32; 4]> {
        (0..6)
            .flat_map(|x| {
                (0..6).flat_map(move |y| {
                    (-2..=2).map(move |z| {
                        [
                            (x + x_offset) as f32,
                            y as f32,
                            z as f32,
                            (z as f32 + 0.5) / 3.0,
                        ]
                    })
                })
            })
            .collect()
    }

    #[test]
    fn incremental_updates_accumulate_and_evict_chunks() {
        let mut vol = TsdfVolume::new(1.0);
        let mut cache = LiveSurfaceCache::default();
        let mut buf = PointCloudBuffer {
            positions: Vec::new(),
            normals: Vec::new(),
            colors_rgba: Vec::new(),
            deviation_mm: None,
            quality: None,
            selected: Vec::new(),
            revision: 0,
        };

        vol.integrate_samples(&patch_samples(0));
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_some());
        let (n1, _) = cache.write_to_buffer(&mut buf);
        assert!(n1 > 0);
        assert_eq!(buf.revision, 1);

        // No new dirty chunks -> no work
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_none());

        // Integrate second disjoint patch in another chunk
        vol.integrate_samples(&patch_samples(32));
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_some());
        let (n2, _) = cache.write_to_buffer(&mut buf);
        assert_eq!(n2, n1 * 2);
        assert_eq!(buf.revision, 2);

        // Clearing resets cache
        cache.clear();
        assert!(cache.is_empty());
        let (n3, bounds) = cache.write_to_buffer(&mut buf);
        assert_eq!(n3, 0);
        assert_eq!(bounds, [[0.0; 3], [0.0; 3]]);
    }
}
