import igl
import numpy as np
from igl.copyleft.cgal import remesh_self_intersections


def directions(t):
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    return n / np.maximum(np.linalg.norm(n, axis=1)[:, None], 1.0e-14)


def anchor(w, g, v, f, limit, floor):
    """Single bounded projection towards aligned source faces, never move the generated floor."""
    sq, idx, p = igl.point_mesh_squared_distance(w, v, f)
    n = directions(w[g])
    m = directions(v[f])
    avg = igl.per_vertex_normals(w, g)
    keep = (sq < limit**2) & (w[:, 2] > floor + limit) & ((avg * m[idx]).sum(1) > 0.88)
    delta = (p - w) * (0.82 * keep[:, None])
    out = w.copy()
    for _ in range(16):
        out = w + delta
        t = out[g]
        trial = directions(t)
        bad = (trial * n).sum(1) < 0.94
        if not bad.any():
            return out
        delta[g[bad].ravel()] *= 0.4
    return w


def certified(v, f):
    if not np.isfinite(v).all() or not len(f) or int(igl.facet_components(f)[0]) != 1:
        return False
    if not igl.is_vertex_manifold(f).all() or not igl.is_edge_manifold(f)[0]:
        return False
    e = f[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2).astype(np.int64)
    n = len(v)
    a = np.sort(e[:, 0] * n + e[:, 1])
    b = np.sort(e[:, 1] * n + e[:, 0])
    t = v[f] - v.mean(0)
    normal = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    return (
        np.array_equal(a, b)
        and (np.diff(a) > 0).all()
        and (np.linalg.norm(normal, axis=1) > 1.0e-10).all()
        and (normal * t[:, 0]).sum() > 0
        and not len(remesh_self_intersections(v, f, True, True)[2])
    )


def simplify(w, g, ratio, tol):
    if ratio >= 1:
        return w, g
    import fast_simplification as fs

    for r in [ratio, (1 + ratio) * 0.5]:
        v, f = fs.simplify(w.copy(), g.astype(np.int32), target_reduction=1 - r)
        v[abs(v[:, 2] - w[:, 2].min()) < 0.001, 2] = w[:, 2].min()
        v = v.astype(np.float32).astype(float)
        if len(v) * 2 - len(f) != len(w) * 2 - len(g) or not certified(v, f):
            continue

        def fits(a, b, c, d):
            q = np.vstack([a, a[b].mean(1)])
            return np.max(igl.point_mesh_squared_distance(q, c, d)[0]) <= tol**2

        if fits(w, g, v, f) and fits(v, f, w, g):
            return v, f
    return w, g
