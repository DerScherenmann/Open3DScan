"""Local-only first: retain every input face and refuse ambiguous non-disc holes."""

import igl
import numpy as np

from fidelity import certified


def patch_small(v, f, gap):
    if (
        not gap
        or not igl.is_edge_manifold(f)[0]
        or not igl.is_vertex_manifold(f).all()
        or igl.facet_components(f)[0] != 1
    ):
        return None
    loops = igl.boundary_loop_all(f)
    if not loops or len(loops) > 256:
        return None
    extra = []
    caps = []
    for loop in loops:
        if not 3 <= len(loop) <= 512:
            return None
        ring = np.asarray(loop)
        rim = v[ring]
        center = rim.mean(0)
        local = rim - center
        if np.max(np.linalg.norm(local, axis=1)) > gap / 2:
            return None
        _, s, V = np.linalg.svd(local, full_matrices=False)
        if s[1] < 1.0e-6 or s[2] > 0.18 * s[1]:
            return None
        xy = local @ V[:2].T
        x, y = xy.T
        area = x * np.roll(y, -1) - y * np.roll(x, -1)
        if not (np.all(area > 1.0e-9) or np.all(area < -1.0e-9)):
            return None
        # Fit the missing center from the exterior one-ring, never unused vertices.
        outer = np.unique(f[np.isin(f, ring).any(1)])
        u, b, z = ((v[outer] - center) @ V.T).T
        if len(outer) >= 8:
            mat = np.c_[np.ones(len(u)), u, b, u * u, b * b, u * b]
            fit, _, rank, _ = np.linalg.lstsq(mat, z, rcond=None)
            if (
                rank == 6
                and np.max(np.abs(mat @ fit - z)) < 0.08
                and abs(fit[0]) < 0.25 * gap
            ):
                center = center + fit[0] * V[2]
        idx = len(v) + len(extra)
        extra.append(center)
        caps.extend([[j, i, idx] for i, j in zip(loop, loop[1:] + loop[:1])])
    w = np.vstack([v, extra])
    g = np.vstack([f, caps])
    if certified(w, g):
        return w, g, {"local": len(loops), "before": len(f), "after": len(g)}
    return None
