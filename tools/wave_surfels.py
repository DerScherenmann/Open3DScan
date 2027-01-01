"""Horizontal disk model only. No normals inferred from reference labels."""

import numpy as np
from scipy.spatial import cKDTree
from wave_features import shape

CASES = [("step", 0), ("H", 0.6), ("H", 1.0), ("gap", 1.0)]


def disks(p, q, pitch=0.15):
    # Collapse nearby observations to a centroid; one vote per occupied cell.
    _, inv, n = np.unique(np.floor(p / pitch), axis=0, return_inverse=True, return_counts=True)
    centers = np.zeros((len(n), 3))
    np.add.at(centers, inv.ravel(), p)
    centers /= n[:, None]
    tree = cKDTree(centers[:, [0, 2]])
    hits = tree.query_ball_point(q, 0.45)
    i = np.repeat(np.arange(len(q)), [len(h) for h in hits])
    j = np.concatenate(hits).astype(int)
    d = centers[j][:, [0, 2]] - q[i]
    weights = np.exp(-np.sum(d * d, axis=1) / (2 * 0.22**2))
    nearest = centers[tree.query(q)[1], 1]
    same = abs(centers[j, 1] - nearest[i]) <= 0.15
    out = np.full((len(q), 2), np.nan)
    for k, w in enumerate((weights, weights * same)):
        total = np.bincount(i, w, minlength=len(q))
        num = np.bincount(i, w * centers[j, 1], minlength=len(q))
        np.divide(num, total, out=out[:, k], where=total > 0)
    return out


def grid_score(root, sel, sample):
    """Use exactly the same private fixtures at four grid placements."""
    a = np.arange(-25, 25) * 0.1 + 0.05
    q = np.stack(np.meshgrid(a, a), axis=-1).reshape(-1, 2)
    query = np.c_[q[:, 0], np.zeros(len(q)), q[:, 1]]
    print("grid: rows 500,250; columns TSDF, disks, separate")
    for noise in (0, 100):
        for case, (name, width) in enumerate(CASES):
            target = shape(q, name, width)
            solid = np.isfinite(target)
            focus = abs(q[:, 0]) < 0.2 if name == "step" else target < 0
            if name == "gap":
                focus = ~solid
            tiles = []
            for i in np.flatnonzero(sel):
                stem = f"t{i}_c{case}_n{noise}"
                data = np.fromfile(root / (stem + ".xyzf"), "<f4").reshape(-1, 4)[:, :3].astype(float)
                rows = []
                for pitch, key in [(0.5, "mesh"), (0.25, "mesh250")]:
                    for shift in (0, pitch / 2):
                        directory = ("mesh500half" if pitch == 0.5 else "mesh250half") if shift else key
                        path = str(root / directory / stem)
                        mesh = sample(path, query + shift, 1, synthetic=True)[0]
                        rows.append(np.c_[mesh, disks(data + shift, q + shift, pitch) - shift])
                tiles.append(np.array(rows).reshape(2, 2, len(q), 3))
            y = np.array(tiles)  # tile, pitch, phase, query, method
            valid = np.isfinite(y)
            print(name, width, noise)
            for label, region in [("solid", solid), ("focus", focus)]:
                print(label, np.round(100 * valid[:, :, :, region].mean((0, 2, 3)), 2))
            if name == "gap":
                continue
            common = valid.all(axis=(1, 2, 4)) & focus
            if not common.any():
                raise ValueError("no common support")
            values = y.transpose(0, 3, 1, 2, 4)[common]
            truth = np.broadcast_to(target, common.shape)[common, None, None, None]
            print("common", len(values), "MAE", np.round(1000 * abs(values - truth).mean((0, 2)), 2))
            print("phase MAE", np.round(1000 * abs(values[:, :, 0] - values[:, :, 1]).mean(0), 2))
            if name == "H":
                print("depth", np.round(-1000 * values.mean((0, 2)), 2))


def run(root, prepare, patches, sel, raw, ids, sample):
    if prepare:
        root.mkdir(mode=0o700)
    a = np.arange(-25, 25) * 0.1 + 0.05
    q = np.stack(np.meshgrid(a, a), axis=-1).reshape(-1, 2)
    query = np.c_[q[:, 0], np.zeros(len(q)), q[:, 1]]
    print("TSDF, disks, height-separated disks")
    for sigma in [0, 0.1]:
        for case, (name, width) in enumerate(CASES):
            target = shape(q, name, width)
            rows = []
            for i in np.flatnonzero(sel):
                x, z, c = patches[i]
                d = raw[:, [0, 2]] - [x, z]
                e = raw[:, 1] - d @ c[:2] - c[2]
                use = (abs(d).max(axis=1) < 4) & (abs(e) < 0.6)
                p = d[use]
                h = shape(p, name, width) + np.random.default_rng(i).normal(0, sigma, len(p))
                data = np.c_[p[:, 0], h, p[:, 1], ids[use]][np.isfinite(h)].astype("<f4")
                stem = f"t{i}_c{case}_n{int(sigma * 1000)}"
                path = root / (stem + ".xyzf")
                if prepare:
                    data.tofile(path)
                    continue
                if data.tobytes() != path.read_bytes():
                    raise ValueError(f"different source: {stem}")
                mesh = sample(str(root / "mesh" / stem), query, 1, synthetic=True)[0]
                rows.append(np.c_[mesh, disks(data[:, :3], q)])
            if prepare:
                continue
            y = np.array(rows)
            valid = np.isfinite(y)
            focus = abs(q[:, 0]) < 0.2 if name == "step" else target < 0
            if name == "gap":
                focus = np.isnan(target)
            print(name, width, sigma, "solid%", 100 * valid[:, np.isfinite(target)].mean((0, 1)),
                  "focus%", 100 * valid[:, focus].mean((0, 1)))
            if name != "gap":
                joint = valid.all(axis=2) & focus
                print("n", joint.sum(), "MAE um", 1000 * abs(y - target[None, :, None])[joint].mean(0))
                if name == "H":
                    print("depth um", -1000 * y[joint].mean(0))
