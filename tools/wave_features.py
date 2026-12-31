"""Semi-synthetic stress test using measured XZ positions, not measured heights."""

import numpy as np
from scipy.spatial import cKDTree


def shape(p, name, width):
    x, z = p.T
    if name == "step":
        return np.where(x >= 0, 0.3, 0.0)
    if name == "gap":
        return np.where(abs(x) < width / 2, np.nan, 0.0)
    if name != "H":
        raise ValueError(name)
    bars = (abs(abs(x) - 1) < width / 2) & (abs(z) < 2)
    cross = (abs(x) <= 1) & (abs(z) < width / 2)
    return np.where(bars | cross, -0.3, 0.0)


def predict(p, ids, y, queries):
    keep = np.isfinite(y)
    p, ids, y = p[keep], ids[keep], y[keep]
    tree = cKDTree(p)
    density = tree.query_ball_point(p, 0.45, return_length=True)
    out = np.full((len(queries), 3), np.nan)
    for i, j in enumerate(tree.query_ball_point(queries, 1.2)):
        if len(j) < 6 or len(np.unique(ids[j])) < 3:
            continue
        d = p[j] - queries[i]
        f = np.c_[np.ones(len(j)), d]
        if np.linalg.cond(f) > 10:
            continue
        r2 = np.sum(d * d, axis=1)
        w = np.exp(-r2 / (2 * 0.55**2))
        h = y[j]

        def fit(weights, f=f, h=h):
            return np.linalg.solve((f.T * weights) @ f, (f.T * weights) @ h)

        out[i, 0] = fit(w)[0]
        area = w / density[j]
        b = fit(area)
        for _ in range(3):
            b = fit(area * np.minimum(1, 0.10 / np.maximum(abs(h - f @ b), 1e-8)))
        out[i, 1] = b[0]
        if r2.min() <= 0.3**2:
            out[i, 2] = fit(np.exp(-r2 / (2 * 0.30**2)))[0]
    return out


def score(patches, sel, raw, ids):
    # Sub-voxel queries deliberately offset from all feature boundaries.
    a = np.arange(-25, 25) * 0.1 + 0.05
    q = np.stack(np.meshgrid(a, a), axis=-1).reshape(-1, 2)
    print("Gaussian, robust, narrow with distance limit")
    for name, width in [("step", 0), ("H", 0.6), ("H", 1.0), ("gap", 1.0)]:
        target = shape(q, name, width)
        if name == "step":
            focus = abs(q[:, 0]) < 0.2
        elif name == "H":
            focus = target < 0
        else:
            focus = np.isnan(target)
        rows = []
        for i in np.flatnonzero(sel):
            x, z, c = patches[i]
            d = raw[:, [0, 2]] - [x, z]
            e = raw[:, 1] - d @ c[:2] - c[2]
            use = (abs(d).max(axis=1) < 4) & (abs(e) < 0.6)
            p = d[use]
            rows.append(predict(p, ids[use], shape(p, name, width), q))
        y = np.array(rows)
        valid = np.isfinite(y)
        print(name, width, "coverage solid %", 100 * valid[:, np.isfinite(target)].mean((0, 1)))
        print("focus support %", 100 * valid[:, focus].mean((0, 1)))
        if name == "gap":
            continue
        joint = valid.all(axis=2) & focus
        print("common", joint.sum(), "MAE um", 1000 * abs(y - target[None, :, None])[joint].mean(0))
        if name == "H":
            print("mean depth um", -1000 * y[joint].mean(0))
