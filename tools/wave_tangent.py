"""Local height fields only: test orientation, footprint and boundary losses separately."""

import numpy as np
from scipy.spatial import cKDTree
from wave_features import shape


def oriented(p, q, radius):
    out = np.full((len(q), 3), np.nan)
    if not len(p) or not len(q):
        return out
    _, inv, n = np.unique(np.floor(p / 0.25), axis=0, return_inverse=True, return_counts=True)
    centers = np.zeros((len(n), 3))
    np.add.at(centers, inv.ravel(), p)
    centers /= n[:, None]
    x = centers[:, [0, 2]]
    h = centers[:, 1]
    tree = cKDTree(x)
    # Fit a slope to each centroid, using only observations, never the query height.
    dist, j = tree.query(x, k=16, distance_upper_bound=0.85)
    j = np.minimum(j, len(x) - 1)
    d = x[j] - x[:, None]
    f = np.concatenate((d, np.ones((*dist.shape, 1))), axis=2)
    a = f.transpose(0, 2, 1) * np.exp(-0.5 * (dist[:, None] / 0.4) ** 2)
    mat = a @ f
    ok = (np.isfinite(dist).sum(1) >= 6) & (np.linalg.cond(mat) < 150)
    slope = np.zeros_like(x)
    b = np.linalg.solve(mat[ok], (a[ok] @ h[j[ok], None]))[:, :2, 0]
    slope[ok] = np.where(np.linalg.norm(b, axis=1, keepdims=True) <= 1, b, 0)
    hits = tree.query_ball_point(q, radius)
    i = np.repeat(np.arange(len(q)), [len(v) for v in hits])
    j = np.concatenate(hits).astype(int)
    if not len(j):
        return out
    d = x[j] - q[i]
    w = np.exp(-0.5 * np.sum(d*d, axis=1) / 0.22**2)
    total = np.bincount(i, w, minlength=len(q))
    for k, height in enumerate([h[j], h[j] - np.sum(d * slope[j], axis=1)]):
        num = np.bincount(i, w * height, minlength=len(q))
        np.divide(num, total, out=out[:, k], where=total > 0)
    # A query strictly inside the convex hull has no empty semicircle.
    direction = np.sum(d*d, axis=1) > 1e-20
    i, d = i[direction], d[direction]
    if not len(i):
        return out
    angle = np.arctan2(d[:, 1], d[:, 0])
    angle = angle[np.lexsort((angle, i))]
    start = np.flatnonzero(np.r_[True, np.diff(i) != 0])
    end = np.r_[start[1:], len(i)] - 1
    gaps = np.roll(angle, -1) - angle
    gaps[end] = angle[start] + 2 * np.pi - angle[end]
    supported = i[start[np.maximum.reduceat(gaps, start) < np.pi - 1e-10]]
    out[supported, 2] = out[supported, 1]
    return out


def score(root, sel):
    a = np.arange(-25, 25) * 0.1 + 0.05
    q = np.stack(np.meshgrid(a, a), axis=-1).reshape(-1, 2)
    print("horizontal / tangent / tangent with hull")
    for noise in (0, 100):
        for name in ("slope", "curve", "H", "gap"):
            def surface(x, name=name):
                if name == "slope":
                    return x @ [0.4, -0.2]
                if name == "curve":
                    return 6 - np.sqrt(36 - x[:, 0]**2)
                return shape(x, name, 0.6 if name == "H" else 1)

            truth = surface(q)
            solid = np.isfinite(truth)
            region = truth < 0 if name == "H" else solid
            for radius in (0.30, 0.45, 0.60):
                rows = []
                for i in np.flatnonzero(sel):
                    data = np.fromfile(root / f"t{i}_c0_n{noise}.xyzf", "<f4").reshape(-1, 4)
                    x = data[:, [0, 2]].astype(float)
                    height = surface(x) + data[:, 1] - shape(x, "step", 0)
                    p = np.c_[x[:, 0], height, x[:, 1]][np.isfinite(height)]
                    rows.append(oriented(p, q, radius))
                y = np.array(rows)
                valid = np.isfinite(y)
                err = abs(y - truth[None, :, None]) * 1000
                print(noise, name, radius, "coverage", np.round(100*valid[:, region].mean((0, 1)), 2),
                      "MAE same unguarded", np.round(np.nanmean(err[:, region, :2], (0, 1)), 2),
                      "MAE guarded support", np.round(err[valid[:, :, 2] & region].mean(0)[:2], 2))
                if name == "gap":
                    print("gap%", np.round(100*valid[:, ~solid].mean((0, 1)), 2))
