//! Offline C++20 geometry processing bridge for CrealityRaptorReverse.
//!
//! Operates strictly on flat `&[f32]` / `&[u32]` slices for offline batch actions
//! (Taubin smoothing, normal recomputation, boundary-loop hole filling).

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

#[cfg(test)]
mod tests {
    use super::*;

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
            [0, 2, 1], [0, 3, 2], // bottom
            [0, 1, 5], [0, 5, 4], // front
            [1, 2, 6], [1, 6, 5], // right
            [2, 3, 7], [2, 7, 6], // back
            [3, 0, 4], [3, 4, 7], // left
        ];
        let added = fill_holes(&mut verts, &mut tris, 100.0);
        assert_eq!(added, 4);
        assert_eq!(verts.len(), 9);
        let nrms = recompute_normals(&verts, &tris);
        assert_eq!(nrms.len(), 9);
        taubin_smooth(&mut verts, &tris, 2, 0.5, -0.53);
    }
}
