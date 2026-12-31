//! Offline C++20 geometry processing bridge for CrealityRaptorReverse.
//!
//! Operates strictly on flat `&[f32]` / `&[u32]` slices for offline batch actions
//! (Taubin smoothing, normal recomputation, boundary-loop hole filling).

pub mod gauss_fit;
pub mod goal_repair;
pub mod hole_patch;
pub mod safety;
pub mod solid;
pub mod solid_copy;
#[cfg(test)]
mod goal_stress_tests;

pub use goal_repair::{
    boundary_loop_count, deviation_to_cloud, fill_boundary_holes, goal_repair, mean_edge_length,
    recompute_normals_mixed, tris_to_quads_coplanar, RegionClass, RepairMesh, RepairParams,
    RepairReport, VertexQuality,
};

unsafe extern "C" {
    fn raptor_taubin_smooth(
        positions_xyz: *mut f32,
        vertex_count: usize,
        indices_tri: *const u32,
        triangle_count: usize,
        iterations: u32,
        lambda: f32,
        mu: f32,
    );

    fn raptor_recompute_normals(
        positions_xyz: *const f32,
        vertex_count: usize,
        indices_tri: *const u32,
        triangle_count: usize,
        out_normals_xyz: *mut f32,
    );

    fn raptor_fill_holes(
        positions_xyz: *const f32,
        vertex_count: usize,
        indices_tri: *const u32,
        triangle_count: usize,
        max_perimeter_mm: f32,
        out_new_vertices_xyz: *mut f32,
        max_new_vertices: usize,
        out_new_vertex_count: *mut usize,
        out_new_indices_tri: *mut u32,
        max_new_triangles: usize,
    ) -> usize;

    fn raptor_decimate_qem(
        positions_xyz: *const f32,
        vertex_count: usize,
        indices_tri: *const u32,
        triangle_count: usize,
        target_triangle_count: usize,
        out_vertices_xyz: *mut f32,
        out_vertex_count: *mut usize,
        out_indices_tri: *mut u32,
    ) -> usize;
}

/// Dynamic smoothing strength presets (volume-preserving Taubin parameters).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SmoothStrength {
    /// Light de-noising preserving crisp metrology edges (`2` iters, `λ=0.35, μ=-0.37`).
    Low,
    /// Balanced surface fairing (`5` iters, `λ=0.50, μ=-0.53`).
    Medium,
    /// Strong smoothing for organic/noisy scans (`12` iters, `λ=0.60, μ=-0.64`).
    High,
    /// Explicit Taubin parameters.
    Custom {
        iterations: u32,
        lambda: f32,
        mu: f32,
    },
}

impl SmoothStrength {
    pub fn params(self) -> (u32, f32, f32) {
        match self {
            Self::Low => (2, 0.35, -0.37),
            Self::Medium => (5, 0.50, -0.53),
            Self::High => (12, 0.60, -0.64),
            Self::Custom {
                iterations,
                lambda,
                mu,
            } => (iterations, lambda, mu),
        }
    }
}

/// Apply volume-preserving Taubin smoothing using a [`SmoothStrength`] preset.
pub fn taubin_smooth_preset(
    vertices: &mut [[f32; 3]],
    indices: &[[u32; 3]],
    strength: SmoothStrength,
) {
    let (iterations, lambda, mu) = strength.params();
    taubin_smooth(vertices, indices, iterations, lambda, mu);
}

/// Apply volume-preserving Taubin smoothing (`lambda ≈ 0.5`, `mu ≈ -0.53`) in-place.
pub fn taubin_smooth(
    vertices: &mut [[f32; 3]],
    indices: &[[u32; 3]],
    iterations: u32,
    lambda: f32,
    mu: f32,
) {
    if vertices.is_empty() || indices.is_empty() || iterations == 0 {
        return;
    }
    unsafe {
        raptor_taubin_smooth(
            vertices.as_mut_ptr() as *mut f32,
            vertices.len(),
            indices.as_ptr() as *const u32,
            indices.len(),
            iterations,
            lambda,
            mu,
        );
    }
}

/// Recompute area-weighted smooth vertex normals.
pub fn recompute_normals(vertices: &[[f32; 3]], indices: &[[u32; 3]]) -> Vec<[f32; 3]> {
    let mut normals = vec![[0.0f32; 3]; vertices.len()];
    if vertices.is_empty() || indices.is_empty() {
        return normals;
    }
    unsafe {
        raptor_recompute_normals(
            vertices.as_ptr() as *const f32,
            vertices.len(),
            indices.as_ptr() as *const u32,
            indices.len(),
            normals.as_mut_ptr() as *mut f32,
        );
    }
    normals
}

/// Fill open boundary holes with perimeter `<= max_perimeter_mm`, appending new centroid
/// vertices and fan triangles directly to `vertices` and `indices`. Returns the number
/// of triangles added.
pub fn fill_holes(
    vertices: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    max_perimeter_mm: f32,
) -> usize {
    if vertices.is_empty() || indices.is_empty() {
        return 0;
    }
    let max_new_v = 1024usize;
    let max_new_t = 32768usize;
    let mut new_verts = vec![[0.0f32; 3]; max_new_v];
    let mut new_tris = vec![[0u32; 3]; max_new_t];
    let mut added_v = 0usize;

    let added_t = unsafe {
        raptor_fill_holes(
            vertices.as_ptr() as *const f32,
            vertices.len(),
            indices.as_ptr() as *const u32,
            indices.len(),
            max_perimeter_mm,
            new_verts.as_mut_ptr() as *mut f32,
            max_new_v,
            &mut added_v,
            new_tris.as_mut_ptr() as *mut u32,
            max_new_t,
        )
    };
    vertices.extend_from_slice(&new_verts[..added_v]);
    indices.extend_from_slice(&new_tris[..added_t]);
    added_t
}

/// Decimate a triangle mesh to an exact `target_triangles` budget using C++20 QEM edge collapse.
pub fn decimate_qem_to_target(
    vertices: &[[f32; 3]],
    indices: &[[u32; 3]],
    target_triangles: usize,
) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    if vertices.is_empty() || indices.is_empty() || target_triangles >= indices.len() {
        return (vertices.to_vec(), indices.to_vec());
    }
    let target = target_triangles.max(4);
    let mut out_v = vec![[0.0f32; 3]; vertices.len()];
    let mut out_i = vec![[0u32; 3]; indices.len()];
    let mut out_v_count = 0usize;

    let out_t_count = unsafe {
        raptor_decimate_qem(
            vertices.as_ptr() as *const f32,
            vertices.len(),
            indices.as_ptr() as *const u32,
            indices.len(),
            target,
            out_v.as_mut_ptr() as *mut f32,
            &mut out_v_count,
            out_i.as_mut_ptr() as *mut u32,
        )
    };
    out_v.truncate(out_v_count);
    out_i.truncate(out_t_count);
    (out_v, out_i)
}

/// Decimate a triangle mesh to approximately `keep_ratio` (`0.05..=1.0`) of its original
/// triangle count using Garland-Heckbert Quadric Error Metrics (QEM) in C++20.
pub fn decimate_qem(
    vertices: &[[f32; 3]],
    indices: &[[u32; 3]],
    keep_ratio: f32,
) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    if vertices.is_empty() || indices.is_empty() || keep_ratio >= 0.999 {
        return (vertices.to_vec(), indices.to_vec());
    }
    let target = ((indices.len() as f32) * keep_ratio.clamp(0.05, 1.0)).max(4.0) as usize;
    decimate_qem_to_target(vertices, indices, target)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selected_hole_patch_keeps_other_rim_and_uses_opposite_boundary_winding() {
        use crate::hole_patch::{boundary_rims, preview};
        let positions = [
            [0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.],
            [0., 0., 3.], [2., 0., 3.], [2., 2., 3.], [0., 2., 3.],
        ];
        let quads = [[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let rims = boundary_rims(&positions, &[], &quads);
        assert_eq!(rims.len(), 2);
        assert_eq!(rims[0].vertices, [0, 3, 2, 1]);
        assert_eq!(rims[0].perimeter_mm, 8.0);
        let patch = preview(&positions, &[], &rims[0], 0.0).unwrap();
        assert!(patch.center.is_none());
        assert_eq!(patch.triangles.len(), 2);
        let left = boundary_rims(&positions, &patch.triangles, &quads);
        assert_eq!(left, rims[1..]);
        let normals = [[0.3, 0.3, 1.], [-0.3, 0.3, 1.], [-0.3, -0.3, 1.], [0.3, -0.3, 1.]];
        assert!(preview(&positions, &normals, &rims[0], 1.0).unwrap().center.unwrap()[2] < -0.1);
    }

    #[test]
    fn cpp20_fill_holes_closes_open_box_top() {
        // Cube with top face missing (10 triangles instead of 12)
        let mut verts = vec![
            [-5.0, -5.0, -5.0],
            [5.0, -5.0, -5.0],
            [5.0, 5.0, -5.0],
            [-5.0, 5.0, -5.0],
            [-5.0, -5.0, 5.0],
            [5.0, -5.0, 5.0],
            [5.0, 5.0, 5.0],
            [-5.0, 5.0, 5.0],
        ];
        let mut tris = vec![
            [0, 2, 1],
            [0, 3, 2], // bottom
            [0, 1, 5],
            [0, 5, 4], // front
            [1, 2, 6],
            [1, 6, 5], // right
            [2, 3, 7],
            [2, 7, 6], // back
            [3, 0, 4],
            [3, 4, 7], // left
        ];
        let added = fill_holes(&mut verts, &mut tris, 100.0);
        assert_eq!(added, 4);
        assert_eq!(verts.len(), 9);
        let nrms = recompute_normals(&verts, &tris);
        assert_eq!(nrms.len(), 9);
        taubin_smooth(&mut verts, &tris, 2, 0.5, -0.53);
    }

    #[test]
    fn cpp20_qem_decimate_reduces_grid_mesh_cleanly() {
        let n = 10u32;
        let mut verts = Vec::new();
        for y in 0..n {
            for x in 0..n {
                verts.push([x as f32 * 2.0, y as f32 * 2.0, 0.0]);
            }
        }
        let mut tris = Vec::new();
        for y in 0..(n - 1) {
            for x in 0..(n - 1) {
                let i = y * n + x;
                tris.push([i, i + 1, i + n]);
                tris.push([i + 1, i + n + 1, i + n]);
            }
        }
        let orig = tris.len(); // 162 tris
        let (dv, dt) = decimate_qem_to_target(&verts, &tris, 60);
        assert!(
            dt.len() < orig && dt.len() >= 10,
            "orig={orig}, dec={}",
            dt.len()
        );
        assert!(!dv.is_empty());
        let mut sm = dv.clone();
        taubin_smooth_preset(&mut sm, &dt, SmoothStrength::Medium);
    }
}
