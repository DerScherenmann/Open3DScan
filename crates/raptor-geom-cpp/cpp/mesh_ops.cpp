#include "mesh_ops.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <queue>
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

namespace {

struct SymMat4 {
    double m[10] = {0}; // upper triangle: 00,01,02,03, 11,12,13, 22,23, 33
    void add_plane(double a, double b, double c, double d) {
        m[0] += a * a; m[1] += a * b; m[2] += a * c; m[3] += a * d;
        m[4] += b * b; m[5] += b * c; m[6] += b * d;
        m[7] += c * c; m[8] += c * d;
        m[9] += d * d;
    }
    SymMat4 operator+(const SymMat4& o) const {
        SymMat4 r;
        for (int i = 0; i < 10; ++i) r.m[i] = m[i] + o.m[i];
        return r;
    }
    double eval(double x, double y, double z) const {
        return m[0]*x*x + 2*m[1]*x*y + 2*m[2]*x*z + 2*m[3]*x
             + m[4]*y*y + 2*m[5]*y*z + 2*m[6]*y
             + m[7]*z*z + 2*m[8]*z + m[9];
    }
};

struct CollapseCand {
    double cost;
    uint32_t u;
    uint32_t v;
    float px, py, pz;
    bool operator>(const CollapseCand& o) const { return cost > o.cost; }
};

uint32_t uf_find(std::vector<uint32_t>& parent, uint32_t x) {
    while (parent[x] != x) {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    return x;
}

} // namespace

extern "C" size_t raptor_decimate_qem(
    const float* positions_xyz,
    size_t vertex_count,
    const uint32_t* indices_tri,
    size_t triangle_count,
    size_t target_triangle_count,
    float* out_vertices_xyz,
    size_t* out_vertex_count,
    uint32_t* out_indices_tri
) {
    if (out_vertex_count) *out_vertex_count = 0;
    if (!positions_xyz || !indices_tri || !out_vertices_xyz || !out_indices_tri || vertex_count == 0) {
        return 0;
    }

    std::vector<float> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::array<uint32_t, 3>> tris(triangle_count);
    std::vector<SymMat4> quadrics(vertex_count);
    std::unordered_map<EdgeKey, int, EdgeHash> edge_counts;
    edge_counts.reserve(triangle_count * 3);

    for (size_t t = 0; t < triangle_count; ++t) {
        uint32_t i0 = indices_tri[t * 3 + 0];
        uint32_t i1 = indices_tri[t * 3 + 1];
        uint32_t i2 = indices_tri[t * 3 + 2];
        tris[t] = {i0, i1, i2};
        if (i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count) continue;

        double x0 = pos[i0*3+0], y0 = pos[i0*3+1], z0 = pos[i0*3+2];
        double x1 = pos[i1*3+0], y1 = pos[i1*3+1], z1 = pos[i1*3+2];
        double x2 = pos[i2*3+0], y2 = pos[i2*3+1], z2 = pos[i2*3+2];
        double nx = (y1-y0)*(z2-z0) - (z1-z0)*(y2-y0);
        double ny = (z1-z0)*(x2-x0) - (x1-x0)*(z2-z0);
        double nz = (x1-x0)*(y2-y0) - (y1-y0)*(x2-x0);
        double len = std::sqrt(nx*nx + ny*ny + nz*nz);
        if (len > 1e-12) {
            nx /= len; ny /= len; nz /= len;
            double d = -(nx*x0 + ny*y0 + nz*z0);
            quadrics[i0].add_plane(nx, ny, nz, d);
            quadrics[i1].add_plane(nx, ny, nz, d);
            quadrics[i2].add_plane(nx, ny, nz, d);
        }
        uint32_t e[3][2] = {{i0, i1}, {i1, i2}, {i2, i0}};
        for (auto& pair : e) {
            uint32_t a = std::min(pair[0], pair[1]);
            uint32_t b = std::max(pair[0], pair[1]);
            edge_counts[EdgeKey{a, b}] += 1;
        }
    }

    // Mark boundary vertices so open borders don't shrink away
    std::vector<bool> is_boundary(vertex_count, false);
    std::priority_queue<CollapseCand, std::vector<CollapseCand>, std::greater<CollapseCand>> pq;
    for (const auto& [ek, cnt] : edge_counts) {
        if (cnt == 1) {
            is_boundary[ek.a] = true;
            is_boundary[ek.b] = true;
        }
    }

    auto score_edge = [&](uint32_t a, uint32_t b) -> CollapseCand {
        SymMat4 q = quadrics[a] + quadrics[b];
        float ax = pos[a*3+0], ay = pos[a*3+1], az = pos[a*3+2];
        float bx = pos[b*3+0], by = pos[b*3+1], bz = pos[b*3+2];
        float mx = 0.5f * (ax + bx), my = 0.5f * (ay + by), mz = 0.5f * (az + bz);
        double ca = q.eval(ax, ay, az);
        double cb = q.eval(bx, by, bz);
        double cm = q.eval(mx, my, mz);
        double best_c = cm;
        float px = mx, py = my, pz = mz;
        if (ca < best_c) { best_c = ca; px = ax; py = ay; pz = az; }
        if (cb < best_c) { best_c = cb; px = bx; py = by; pz = bz; }
        if (is_boundary[a] || is_boundary[b]) best_c += 1e4;
        return CollapseCand{best_c, a, b, px, py, pz};
    };

    for (const auto& [ek, _] : edge_counts) {
        pq.push(score_edge(ek.a, ek.b));
    }

    std::vector<uint32_t> parent(vertex_count);
    for (size_t i = 0; i < vertex_count; ++i) parent[i] = static_cast<uint32_t>(i);
    std::vector<std::vector<uint32_t>> v_tris(vertex_count);
    for (size_t t = 0; t < triangle_count; ++t) {
        v_tris[tris[t][0]].push_back(static_cast<uint32_t>(t));
        v_tris[tris[t][1]].push_back(static_cast<uint32_t>(t));
        v_tris[tris[t][2]].push_back(static_cast<uint32_t>(t));
    }
    std::vector<bool> tri_dead(triangle_count, false);
    size_t live_tris = triangle_count;

    while (live_tris > target_triangle_count && !pq.empty()) {
        CollapseCand c = pq.top();
        pq.pop();
        uint32_t u = uf_find(parent, c.u);
        uint32_t v = uf_find(parent, c.v);
        if (u == v) continue;

        // Collapse v -> u
        parent[v] = u;
        pos[u*3+0] = c.px; pos[u*3+1] = c.py; pos[u*3+2] = c.pz;
        quadrics[u] = quadrics[u] + quadrics[v];
        is_boundary[u] = is_boundary[u] || is_boundary[v];

        for (uint32_t tid : v_tris[v]) {
            if (tri_dead[tid]) continue;
            auto& tri = tris[tid];
            for (int k = 0; k < 3; ++k) tri[k] = uf_find(parent, tri[k]);
            if (tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0]) {
                tri_dead[tid] = true;
                if (live_tris > 0) live_tris -= 1;
            } else {
                v_tris[u].push_back(tid);
            }
        }
        v_tris[v].clear();
    }

    // Compact live vertices and triangles
    std::vector<int32_t> remap(vertex_count, -1);
    size_t out_v = 0;
    size_t out_t = 0;
    for (size_t t = 0; t < triangle_count; ++t) {
        if (tri_dead[t]) continue;
        uint32_t a = uf_find(parent, tris[t][0]);
        uint32_t b = uf_find(parent, tris[t][1]);
        uint32_t c = uf_find(parent, tris[t][2]);
        if (a == b || b == c || c == a) continue;
        uint32_t idx[3] = {a, b, c};
        for (int k = 0; k < 3; ++k) {
            if (remap[idx[k]] < 0) {
                remap[idx[k]] = static_cast<int32_t>(out_v);
                out_vertices_xyz[out_v*3+0] = pos[idx[k]*3+0];
                out_vertices_xyz[out_v*3+1] = pos[idx[k]*3+1];
                out_vertices_xyz[out_v*3+2] = pos[idx[k]*3+2];
                out_v += 1;
            }
            out_indices_tri[out_t*3+k] = static_cast<uint32_t>(remap[idx[k]]);
        }
        out_t += 1;
    }

    if (out_vertex_count) *out_vertex_count = out_v;
    return out_t;
}
