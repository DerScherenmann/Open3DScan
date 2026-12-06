#include "mesh_ops.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace {

struct EdgeKey {
    uint32_t a;
    uint32_t b;
    bool operator==(const EdgeKey& o) const { return a == o.a && b == o.b; }
};

struct EdgeHash {
    size_t operator()(const EdgeKey& k) const {
        return (static_cast<size_t>(k.a) << 32) ^ static_cast<size_t>(k.b);
    }
};

void laplacian_step(
    std::vector<float>& pos,
    const std::vector<std::vector<uint32_t>>& adj,
    float factor
) {
    const size_t n = adj.size();
    std::vector<float> next = pos;
    for (size_t i = 0; i < n; ++i) {
        const auto& nbs = adj[i];
        if (nbs.empty()) continue;
        double sx = 0.0, sy = 0.0, sz = 0.0;
        for (uint32_t j : nbs) {
            sx += pos[j * 3 + 0];
            sy += pos[j * 3 + 1];
            sz += pos[j * 3 + 2];
        }
        const double inv = 1.0 / static_cast<double>(nbs.size());
        const double dx = sx * inv - pos[i * 3 + 0];
        const double dy = sy * inv - pos[i * 3 + 1];
        const double dz = sz * inv - pos[i * 3 + 2];
        next[i * 3 + 0] = static_cast<float>(pos[i * 3 + 0] + factor * dx);
        next[i * 3 + 1] = static_cast<float>(pos[i * 3 + 1] + factor * dy);
        next[i * 3 + 2] = static_cast<float>(pos[i * 3 + 2] + factor * dz);
    }
    pos.swap(next);
}

} // namespace

extern "C" void raptor_taubin_smooth(
    float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    uint32_t iterations,
    float lambda,
    float mu
) {
    if (!positions_xyz || !indices_tri || vertex_count == 0 || triangle_count == 0) return;

    std::vector<std::vector<uint32_t>> adj(vertex_count);
    for (size_t t = 0; t < triangle_count; ++t) {
        uint32_t i0 = indices_tri[t * 3 + 0];
        uint32_t i1 = indices_tri[t * 3 + 1];
        uint32_t i2 = indices_tri[t * 3 + 2];
        if (i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count) continue;
        adj[i0].push_back(i1); adj[i0].push_back(i2);
        adj[i1].push_back(i0); adj[i1].push_back(i2);
        adj[i2].push_back(i0); adj[i2].push_back(i1);
    }
    for (auto& nbs : adj) {
        std::sort(nbs.begin(), nbs.end());
        nbs.erase(std::unique(nbs.begin(), nbs.end()), nbs.end());
    }

    std::vector<float> buf(positions_xyz, positions_xyz + vertex_count * 3);
    for (uint32_t it = 0; it < iterations; ++it) {
        laplacian_step(buf, adj, lambda);
        laplacian_step(buf, adj, mu);
    }
    std::copy(buf.begin(), buf.end(), positions_xyz);
}

extern "C" void raptor_recompute_normals(
    const float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    float* out_normals_xyz
) {
    if (!positions_xyz || !indices_tri || !out_normals_xyz || vertex_count == 0) return;
    std::fill(out_normals_xyz, out_normals_xyz + vertex_count * 3, 0.0f);

    for (size_t t = 0; t < triangle_count; ++t) {
        uint32_t i0 = indices_tri[t * 3 + 0];
        uint32_t i1 = indices_tri[t * 3 + 1];
        uint32_t i2 = indices_tri[t * 3 + 2];
        if (i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count) continue;

        const float ax = positions_xyz[i1 * 3 + 0] - positions_xyz[i0 * 3 + 0];
        const float ay = positions_xyz[i1 * 3 + 1] - positions_xyz[i0 * 3 + 1];
        const float az = positions_xyz[i1 * 3 + 2] - positions_xyz[i0 * 3 + 2];
        const float bx = positions_xyz[i2 * 3 + 0] - positions_xyz[i0 * 3 + 0];
        const float by = positions_xyz[i2 * 3 + 1] - positions_xyz[i0 * 3 + 1];
        const float bz = positions_xyz[i2 * 3 + 2] - positions_xyz[i0 * 3 + 2];

        const float nx = ay * bz - az * by;
        const float ny = az * bx - ax * bz;
        const float nz = ax * by - ay * bx;

        for (uint32_t idx : {i0, i1, i2}) {
            out_normals_xyz[idx * 3 + 0] += nx;
            out_normals_xyz[idx * 3 + 1] += ny;
            out_normals_xyz[idx * 3 + 2] += nz;
        }
    }

    for (size_t i = 0; i < vertex_count; ++i) {
        float& nx = out_normals_xyz[i * 3 + 0];
        float& ny = out_normals_xyz[i * 3 + 1];
        float& nz = out_normals_xyz[i * 3 + 2];
        float len = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (len > 1e-8f) {
            nx /= len;
            ny /= len;
            nz /= len;
        }
    }
}

extern "C" size_t raptor_fill_holes(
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
) {
    if (out_new_vertex_count) *out_new_vertex_count = 0;
    if (!positions_xyz || !indices_tri || !out_new_vertices_xyz || !out_new_indices_tri) return 0;

    // Count directed half-edges: boundary half-edges have no opposite half-edge.
    std::unordered_map<EdgeKey, int, EdgeHash> half_edges;
    half_edges.reserve(triangle_count * 3);
    for (size_t t = 0; t < triangle_count; ++t) {
        uint32_t tri[3] = {
            indices_tri[t * 3 + 0],
            indices_tri[t * 3 + 1],
            indices_tri[t * 3 + 2],
        };
        for (int e = 0; e < 3; ++e) {
            half_edges[EdgeKey{tri[e], tri[(e + 1) % 3]}] += 1;
        }
    }

    // Build boundary next-vertex map (reversed direction so hole fan matches outward winding)
    std::unordered_map<uint32_t, uint32_t> next_b;
    for (const auto& [edge, count] : half_edges) {
        if (count == 1 && half_edges.find(EdgeKey{edge.b, edge.a}) == half_edges.end()) {
            next_b[edge.b] = edge.a;
        }
    }

    size_t added_verts = 0;
    size_t added_tris = 0;
    std::unordered_map<uint32_t, bool> visited;

    for (const auto& [start_v, _] : next_b) {
        if (visited[start_v]) continue;
        std::vector<uint32_t> loop;
        uint32_t cur = start_v;
        bool closed = false;
        while (loop.size() < 4096) {
            if (visited[cur]) {
                closed = (cur == start_v && loop.size() >= 3);
                break;
            }
            visited[cur] = true;
            loop.push_back(cur);
            auto it = next_b.find(cur);
            if (it == next_b.end()) break;
            cur = it->second;
        }
        if (!closed) continue;

        double perim = 0.0;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (size_t k = 0; k < loop.size(); ++k) {
            uint32_t a = loop[k];
            uint32_t b = loop[(k + 1) % loop.size()];
            float dx = positions_xyz[b * 3 + 0] - positions_xyz[a * 3 + 0];
            float dy = positions_xyz[b * 3 + 1] - positions_xyz[a * 3 + 1];
            float dz = positions_xyz[b * 3 + 2] - positions_xyz[a * 3 + 2];
            perim += std::sqrt(dx * dx + dy * dy + dz * dz);
            cx += positions_xyz[a * 3 + 0];
            cy += positions_xyz[a * 3 + 1];
            cz += positions_xyz[a * 3 + 2];
        }
        if (perim > max_perimeter_mm) continue;
        if (added_verts + 1 > max_new_vertices || added_tris + loop.size() > max_new_triangles) {
            break;
        }

        const uint32_t center_idx = static_cast<uint32_t>(vertex_count + added_verts);
        const double inv = 1.0 / static_cast<double>(loop.size());
        out_new_vertices_xyz[added_verts * 3 + 0] = static_cast<float>(cx * inv);
        out_new_vertices_xyz[added_verts * 3 + 1] = static_cast<float>(cy * inv);
        out_new_vertices_xyz[added_verts * 3 + 2] = static_cast<float>(cz * inv);
        added_verts += 1;

        for (size_t k = 0; k < loop.size(); ++k) {
            uint32_t a = loop[k];
            uint32_t b = loop[(k + 1) % loop.size()];
            out_new_indices_tri[added_tris * 3 + 0] = a;
            out_new_indices_tri[added_tris * 3 + 1] = b;
            out_new_indices_tri[added_tris * 3 + 2] = center_idx;
            added_tris += 1;
        }
    }

    if (out_new_vertex_count) *out_new_vertex_count = added_verts;
    return added_tris;
}
