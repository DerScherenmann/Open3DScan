//! Incremental dirty-chunk TSDF surface cache for instant live scan display.
use scan_api::PointCloudBuffer;
use scan_compute::live_preview::{PreviewChunk, PreviewPublisher};
use scan_slam::tsdf::TsdfVolume;
use std::collections::HashMap;
use std::sync::Arc;
use std::time::{Duration, Instant};

struct ChunkEntry {
    preview: Arc<PreviewChunk>,
    normals: Vec<[f32; 3]>,
    colors_rgba: Vec<[u8; 4]>,
    quality: Vec<f32>,
    bounds_mm: [[f32; 3]; 2],
}

#[derive(Default)]
pub(super) struct LiveSurfaceCache {
    publisher: PreviewPublisher,
    chunks: HashMap<[i32; 3], ChunkEntry>,
    /// Stable insertion order of active non-empty chunks so unchanged prefixes stay aligned.
    chunk_order: Vec<[i32; 3]>,
    chunk_index: HashMap<[i32; 3], usize>,
    /// Lowest index in `chunk_order` modified since the previous `write_to_buffer`.
    dirty_from_chunk: usize,
    total_vertices: usize,
}

impl LiveSurfaceCache {
    pub fn clear(&mut self) {
        self.publisher = PreviewPublisher::default();
        self.chunks.clear();
        self.chunk_order.clear();
        self.chunk_index.clear();
        self.dirty_from_chunk = 0;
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
                self.total_vertices -= prev.preview.positions.len();
            }
            if surface.vertices.is_empty() {
                if let Some(idx) = self.chunk_index.remove(&chunk) {
                    self.chunk_order.swap_remove(idx);
                    if let Some(&moved) = self.chunk_order.get(idx) {
                        self.chunk_index.insert(moved, idx);
                    }
                    self.dirty_from_chunk = self.dirty_from_chunk.min(idx);
                }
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
            let idx = if let Some(&existing_idx) = self.chunk_index.get(&chunk) {
                existing_idx
            } else {
                let new_idx = self.chunk_order.len();
                self.chunk_order.push(chunk);
                self.chunk_index.insert(chunk, new_idx);
                new_idx
            };
            self.dirty_from_chunk = self.dirty_from_chunk.min(idx);
            self.chunks.insert(
                chunk,
                ChunkEntry {
                    preview: Arc::new(PreviewChunk::new(
                        chunk,
                        surface.vertices,
                        surface.preview_cells,
                    )),
                    normals: surface.normals,
                    colors_rgba,
                    quality: surface.quality,
                    bounds_mm: [bmin, bmax],
                },
            );
        }
        Some(start.elapsed())
    }

    /// Flatten all cached chunks into `buf` in stable chunk order, reusing existing allocations
    /// and recording `unchanged_prefix_len` so the GPU renderer skips unchanged leading points.
    pub fn write_to_buffer(
        &mut self,
        buf: &mut PointCloudBuffer,
        voxel_size_mm: f32,
    ) -> (usize, [[f32; 3]; 2]) {
        buf.positions.clear();
        buf.normals.clear();
        buf.colors_rgba.clear();
        let mut quality = buf.quality.take().unwrap_or_default();
        quality.clear();

        buf.positions.reserve(self.total_vertices);
        buf.normals.reserve(self.total_vertices);
        buf.colors_rgba.reserve(self.total_vertices);
        quality.reserve(self.total_vertices);

        let dirty_start = self.dirty_from_chunk.min(self.chunk_order.len());
        let mut unchanged_prefix_len = 0usize;
        let mut bmin = [f32::INFINITY; 3];
        let mut bmax = [f32::NEG_INFINITY; 3];
        let mut chunks = Vec::with_capacity(self.chunk_order.len());
        for (i, chunk_key) in self.chunk_order.iter().enumerate() {
            let Some(entry) = self.chunks.get(chunk_key) else {
                continue;
            };
            if i < dirty_start {
                unchanged_prefix_len += entry.preview.positions.len();
            }
            chunks.push((buf.positions.len(), Arc::clone(&entry.preview)));
            buf.positions.extend_from_slice(&entry.preview.positions);
            buf.normals.extend_from_slice(&entry.normals);
            buf.colors_rgba.extend_from_slice(&entry.colors_rgba);
            quality.extend_from_slice(&entry.quality);
            for k in 0..3 {
                bmin[k] = bmin[k].min(entry.bounds_mm[0][k]);
                bmax[k] = bmax[k].max(entry.bounds_mm[1][k]);
            }
        }
        self.dirty_from_chunk = self.chunk_order.len();

        buf.quality = Some(quality);
        buf.point_spacing_mm = voxel_size_mm;
        buf.unchanged_prefix_len = unchanged_prefix_len;
        buf.revision += 1;
        self.publisher.publish(buf, chunks);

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
                    for (vi, vp) in entry.preview.positions.iter().enumerate() {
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
    fn live_preview_resamples_supported_surface_without_editing_cloud() {
        let mut vol = TsdfVolume::new(1.0);
        vol.integrate_samples(&patch_samples(0));
        let mut cache = LiveSurfaceCache::default();
        let mut buf = PointCloudBuffer::default();
        cache.update_dirty(&mut vol, 1.0, 1).unwrap();
        cache.write_to_buffer(&mut buf, 1.0);
        let original = vol.extract_chunk_surface([0, 0, -1], 1.0, 1);
        assert_eq!(buf.positions, original.vertices);
        let mut drawn = buf.positions.clone();
        let preview = scan_compute::live_preview::PreviewFrame::lookup(&buf).unwrap();
        preview.positions(&buf, 0..drawn.len(), |i, p| drawn[i] = p);
        assert_eq!(drawn.len(), original.vertices.len());
        assert!(drawn.iter().zip(&original.vertices).all(|(p, q)| p != q));
        for (i, &[x, y, z]) in drawn.iter().enumerate() {
            assert!((1.0..=5.0).contains(&x) && (1.0..=5.0).contains(&y));
            assert!(z.abs() < 1e-6);
            for &[u, v, _] in &drawn[..i] {
                assert!((x - u).hypot(y - v) >= 0.1);
            }
        }
        assert_eq!(buf.positions, original.vertices);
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
            markers: Vec::new(),
            point_spacing_mm: 0.0,
            unchanged_prefix_len: 0,
            revision: 0,
        };

        vol.integrate_samples(&patch_samples(0));
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_some());
        let (n1, _) = cache.write_to_buffer(&mut buf, 1.0);
        assert!(n1 > 0);
        assert_eq!(buf.revision, 1);
        assert_eq!(buf.point_spacing_mm, 1.0);
        assert_eq!(buf.unchanged_prefix_len, 0);

        // No new dirty chunks -> no work
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_none());

        // Integrate second disjoint patch in another chunk -> leading chunk stays unchanged
        vol.integrate_samples(&patch_samples(32));
        assert!(cache.update_dirty(&mut vol, 1.0, 1).is_some());
        let (n2, _) = cache.write_to_buffer(&mut buf, 1.0);
        assert_eq!(n2, n1 * 2);
        assert_eq!(buf.revision, 2);
        assert_eq!(buf.unchanged_prefix_len, n1);

        // Clearing resets cache
        cache.clear();
        assert!(cache.is_empty());
        let (n3, bounds) = cache.write_to_buffer(&mut buf, 1.0);
        assert_eq!(n3, 0);
        assert_eq!(buf.unchanged_prefix_len, 0);
        assert_eq!(bounds, [[0.0; 3], [0.0; 3]]);
    }
}
