#pragma once
#include <cstdint>
#include <cstddef>

extern "C" {

/// Volume-preserving Taubin smoothing (lambda > 0, mu < 0) in-place on flat xyz vertices.
void raptor_taubin_smooth(
    float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    uint32_t iterations,
    float lambda,
    float mu
);

/// Area-weighted smooth vertex normals from flat xyz vertices and triangle indices.
void raptor_recompute_normals(
    const float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    float* out_normals_xyz
);

/// Detect open boundary loops with perimeter <= max_perimeter_mm and fill them with fan triangles.
/// Returns the number of new triangles appended into `out_new_indices` (up to `max_new_triangles`),
/// and appends centroid vertices into `out_new_vertices` (up to `max_new_vertices`).
size_t raptor_fill_holes(
    const float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    float max_perimeter_mm,
    float* out_new_vertices_xyz,
    size_t max_new_vertices,
    size_t* out_new_vertex_count,
    uint32_t* out_new_indices_tri,
    size_t max_new_triangles
);

/// Quadric Error Metric (QEM) edge-collapse mesh decimation.
/// Compacts decimated vertices/triangles into `out_vertices_xyz` and `out_indices_tri`,
/// returning the resulting triangle count.
size_t raptor_decimate_qem(
    const float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    size_t target_triangle_count,
    float* out_vertices_xyz,
    size_t* out_vertex_count,
    uint32_t* out_indices_tri
);

} // extern "C"
