//! Sparse Voxel-Hash TSDF volume fusion and Surface Nets triangle mesh extraction.

use std::collections::HashMap;

use crate::math::{Pose3, add, dot, normalize, scale, sub};

#[derive(Debug, Clone, Copy, Default)]
struct Voxel {
    sdf: f32,
    weight: f32,
    rgb: [f32; 3],
}

/// Extracted triangle mesh from a [`TsdfVolume`].
#[derive(Debug, Clone, Default)]
pub struct TsdfMesh {
    pub vertices: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[u8; 3]>,
    pub indices: Vec<[u32; 3]>,
}

/// Sparse voxel-hashed Truncated Signed Distance Field for real-time 60 fps volumetric fusion.
pub struct TsdfVolume {
    pub voxel_size_mm: f32,
    pub trunc_dist_mm: f32,
    voxels: HashMap<[i32; 3], Voxel>,
}

impl TsdfVolume {
    pub fn new(voxel_size_mm: f32) -> Self {
        let vs = voxel_size_mm.max(0.02);
        Self {
            voxel_size_mm: vs,
            trunc_dist_mm: vs * 3.0,
            voxels: HashMap::new(),
        }
    }

    pub fn voxel_count(&self) -> usize {
        self.voxels.len()
    }

    /// Integrate oriented surface points (with normals & RGB) into the sparse TSDF volume.
    ///
    /// Updates voxels along a `±trunc_dist_mm` band around each point along its surface normal.
    pub fn integrate_points(
        &mut self,
        points_local: &[[f64; 3]],
        normals_local: &[[f64; 3]],
        colors: Option<&[[u8; 3]]>,
        pose: &Pose3,
    ) {
        let vs = self.voxel_size_mm as f64;
        let trunc = self.trunc_dist_mm as f64;
        let band_steps = (trunc / vs).ceil() as i32;

        for (idx, (p_loc, n_loc)) in points_local.iter().zip(normals_local.iter()).enumerate() {
            let pw = pose.transform_point(*p_loc);
            let nw = pose.transform_normal(*n_loc);
            let col = colors.map(|c| c[idx]).unwrap_or([200, 210, 220]);

            let cx = (pw[0] / vs).floor() as i32;
            let cy = (pw[1] / vs).floor() as i32;
            let cz = (pw[2] / vs).floor() as i32;

            for dz in -band_steps..=band_steps {
                for dy in -band_steps..=band_steps {
                    for dx in -band_steps..=band_steps {
                        let key = [cx + dx, cy + dy, cz + dz];
                        let vc = [
                            (key[0] as f64 + 0.5) * vs,
                            (key[1] as f64 + 0.5) * vs,
                            (key[2] as f64 + 0.5) * vs,
                        ];
                        let d_vec = sub(vc, pw);
                        if dot(d_vec, d_vec) > trunc * trunc * 1.5 {
                            continue;
                        }
                        let signed_d = dot(d_vec, nw);
                        if signed_d.abs() > trunc {
                            continue;
                        }
                        let tsdf = (signed_d / trunc).clamp(-1.0, 1.0) as f32;
                        let entry = self.voxels.entry(key).or_default();
                        let w_old = entry.weight;
                        let w_new = (w_old + 1.0).min(128.0);
                        entry.sdf = (entry.sdf * w_old + tsdf) / w_new;
                        for k in 0..3 {
                            entry.rgb[k] = (entry.rgb[k] * w_old + col[k] as f32) / w_new;
                        }
                        entry.weight = w_new;
                    }
                }
            }
        }
    }

    /// Extract a clean triangle mesh from the zero-crossing iso-surface using Surface Nets.
    pub fn extract_mesh(&self, min_weight: f32) -> TsdfMesh {
        let vs = self.voxel_size_mm;
        let mut cell_vertex: HashMap<[i32; 3], u32> = HashMap::new();
        let mut mesh = TsdfMesh::default();

        let sample = |k: [i32; 3]| -> Option<Voxel> {
            self.voxels.get(&k).copied().filter(|v| v.weight >= min_weight)
        };

        // 1. Place one dual vertex per sign-changing 2x2x2 voxel cell
        for &[x, y, z] in self.voxels.keys() {
            let mut corners = [Voxel::default(); 8];
            let mut all_present = true;
            let mut pos_count = 0usize;
            for (ci, slot) in corners.iter_mut().enumerate() {
                let k = [x + (ci & 1) as i32, y + ((ci >> 1) & 1) as i32, z + ((ci >> 2) & 1) as i32];
                match sample(k) {
                    Some(v) => {
                        *slot = v;
                        if v.sdf >= 0.0 {
                            pos_count += 1;
                        }
                    }
                    None => {
                        all_present = false;
                        break;
                    }
                }
            }
            if !all_present || pos_count == 0 || pos_count == 8 {
                continue;
            }

            // Average zero-crossing positions across the 12 cell edges
            const EDGES: [(usize, usize); 12] = [
                (0, 1), (2, 3), (4, 5), (6, 7),
                (0, 2), (1, 3), (4, 6), (5, 7),
                (0, 4), (1, 5), (2, 6), (3, 7),
            ];
            let mut sum_p = [0.0f64; 3];
            let mut sum_c = [0.0f32; 3];
            let mut crossings = 0usize;
            for (a, b) in EDGES {
                let sa = corners[a].sdf;
                let sb = corners[b].sdf;
                if (sa < 0.0) == (sb < 0.0) {
                    continue;
                }
                let t = (sa / (sa - sb)).clamp(0.0, 1.0) as f64;
                let pa = [
                    (x + (a & 1) as i32) as f64 + 0.5,
                    (y + ((a >> 1) & 1) as i32) as f64 + 0.5,
                    (z + ((a >> 2) & 1) as i32) as f64 + 0.5,
                ];
                let pb = [
                    (x + (b & 1) as i32) as f64 + 0.5,
                    (y + ((b >> 1) & 1) as i32) as f64 + 0.5,
                    (z + ((b >> 2) & 1) as i32) as f64 + 0.5,
                ];
                let p = add(scale(pa, 1.0 - t), scale(pb, t));
                sum_p = add(sum_p, p);
                for ch in 0..3 {
                    sum_c[ch] += corners[a].rgb[ch] * (1.0 - t as f32) + corners[b].rgb[ch] * t as f32;
                }
                crossings += 1;
            }
            if crossings == 0 {
                continue;
            }
            let avg_p = scale(sum_p, vs as f64 / crossings as f64);
            let gx = (corners[1].sdf - corners[0].sdf)
                + (corners[3].sdf - corners[2].sdf)
                + (corners[5].sdf - corners[4].sdf)
                + (corners[7].sdf - corners[6].sdf);
            let gy = (corners[2].sdf - corners[0].sdf)
                + (corners[3].sdf - corners[1].sdf)
                + (corners[6].sdf - corners[4].sdf)
                + (corners[7].sdf - corners[5].sdf);
            let gz = (corners[4].sdf - corners[0].sdf)
                + (corners[5].sdf - corners[1].sdf)
                + (corners[6].sdf - corners[2].sdf)
                + (corners[7].sdf - corners[3].sdf);
            let nrm = normalize([gx as f64, gy as f64, gz as f64]);

            let vid = mesh.vertices.len() as u32;
            cell_vertex.insert([x, y, z], vid);
            mesh.vertices.push([avg_p[0] as f32, avg_p[1] as f32, avg_p[2] as f32]);
            mesh.normals.push([nrm[0] as f32, nrm[1] as f32, nrm[2] as f32]);
            mesh.colors.push([
                (sum_c[0] / crossings as f32).clamp(0.0, 255.0) as u8,
                (sum_c[1] / crossings as f32).clamp(0.0, 255.0) as u8,
                (sum_c[2] / crossings as f32).clamp(0.0, 255.0) as u8,
            ]);
        }

        // 2. Emit two triangles for every sign-changing interior grid edge shared by 4 dual cells
        for (&[x, y, z], &v0) in &cell_vertex {
            let Some(s0) = sample([x, y, z]).map(|v| v.sdf) else { continue };
            // X-edge: (x,y,z) -> (x+1,y,z) surrounded by cells (x, y-1..y, z-1..z)
            if let Some(sx) = sample([x + 1, y, z]).map(|v| v.sdf)
                && (s0 < 0.0) != (sx < 0.0)
                && let (Some(&v1), Some(&v2), Some(&v3)) = (
                    cell_vertex.get(&[x, y - 1, z]),
                    cell_vertex.get(&[x, y - 1, z - 1]),
                    cell_vertex.get(&[x, y, z - 1]),
                )
            {
                if s0 < 0.0 {
                    mesh.indices.push([v0, v1, v2]);
                    mesh.indices.push([v0, v2, v3]);
                } else {
                    mesh.indices.push([v0, v2, v1]);
                    mesh.indices.push([v0, v3, v2]);
                }
            }
            // Y-edge
            if let Some(sy) = sample([x, y + 1, z]).map(|v| v.sdf)
                && (s0 < 0.0) != (sy < 0.0)
                && let (Some(&v1), Some(&v2), Some(&v3)) = (
                    cell_vertex.get(&[x, y, z - 1]),
                    cell_vertex.get(&[x - 1, y, z - 1]),
                    cell_vertex.get(&[x - 1, y, z]),
                )
            {
                if s0 < 0.0 {
                    mesh.indices.push([v0, v1, v2]);
                    mesh.indices.push([v0, v2, v3]);
                } else {
                    mesh.indices.push([v0, v2, v1]);
                    mesh.indices.push([v0, v3, v2]);
                }
            }
            // Z-edge
            if let Some(sz) = sample([x, y, z + 1]).map(|v| v.sdf)
                && (s0 < 0.0) != (sz < 0.0)
                && let (Some(&v1), Some(&v2), Some(&v3)) = (
                    cell_vertex.get(&[x - 1, y, z]),
                    cell_vertex.get(&[x - 1, y - 1, z]),
                    cell_vertex.get(&[x, y - 1, z]),
                )
            {
                if s0 < 0.0 {
                    mesh.indices.push([v0, v1, v2]);
                    mesh.indices.push([v0, v2, v3]);
                } else {
                    mesh.indices.push([v0, v2, v1]);
                    mesh.indices.push([v0, v3, v2]);
                }
            }
        }

        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tsdf_fuses_flat_surface_and_extracts_mesh() {
        let mut vol = TsdfVolume::new(2.0);
        let mut pts = Vec::new();
        let mut nrms = Vec::new();
        for x in -5..=5 {
            for y in -5..=5 {
                pts.push([x as f64 * 2.0, y as f64 * 2.0, 0.0]);
                nrms.push([0.0, 0.0, 1.0]);
            }
        }
        vol.integrate_points(&pts, &nrms, None, &Pose3::identity());
        let mesh = vol.extract_mesh(1.0);
        assert!(mesh.vertices.len() > 20, "verts={}", mesh.vertices.len());
        assert!(mesh.indices.len() > 20, "tris={}", mesh.indices.len());
    }
}
