"""Offline predictive checks; journal ordinal is not elapsed time."""

from pathlib import Path

import numpy as np


def gains(p, y, frames, rays, block):
    x, z = p.T
    base = np.c_[np.ones(len(x)), x, z, x*x, z*z, x*z]
    phase = (2*x + z) * np.pi / 6
    wave = np.c_[np.sin(phase), np.cos(phase)]
    features = [wave, frames[:, None], rays, np.c_[frames, rays]]
    losses = np.zeros(1 + len(features))
    for k in range(5):
        test = frames // block % 5 == k
        if not test.any():
            continue
        train = ~test
        if np.linalg.matrix_rank(base[train]) != 6:
            raise ValueError("underconstrained training patch")
        # Project out position using coefficients learned on training frames only.
        a = np.column_stack([y, *features])
        a -= base @ np.linalg.lstsq(base[train], a[train], rcond=None)[0]
        e = a[:, 0]
        losses[0] += e[test] @ e[test]
        start = 1
        for j, feature in enumerate(features, 1):
            end = start + feature.shape[1]
            f = a[:, start:end]
            start = end
            scale = np.sqrt(np.mean(f[train]**2, axis=0))
            f = f / np.maximum(scale, 1e-8)
            b = f[train]
            coef = np.linalg.solve(b.T @ b + 0.01 * len(b) * np.eye(b.shape[1]), b.T @ e[train])
            losses[j] += np.sum((e[test] - f[test] @ coef)**2)
    if losses[0] < 1e-18:
        raise ValueError("no residual signal")
    return 100 * (1 - losses[1:] / losses[0])


def cross_region(tiles, side, rays, block, purge=0):
    """Transfer coefficients only; target baseline is fitted to non-test frames."""
    def fit(a):
        x = a[:, 1:]
        reg = np.diag(np.maximum(np.sum(x*x, axis=0), 1e-12))
        return np.linalg.solve(x.T @ x + 0.01 * reg, x.T @ a[:, 0])

    losses = np.zeros((len(tiles), 3))
    for k in range(5):
        held = np.arange(len(rays)) // block % 5 == k
        keep = ~held
        for offset in range(1, purge + 1):
            keep[offset:] &= ~held[:-offset]
            keep[:-offset] &= ~held[offset:]
        train, test = [], []
        for p, y, frames in tiles:
            x, z = p.T
            base = np.c_[np.ones(len(x)), x, z, x*x, z*z, x*z]
            m = keep[frames]
            if np.linalg.matrix_rank(base[m]) != 6:
                raise ValueError("underconstrained training patch")
            a = np.c_[y, rays[frames]]
            a -= base @ np.linalg.lstsq(base[m], a[m], rcond=None)[0]
            train.append(a[m])
            test.append(a[held[frames]])
        models = [fit(np.vstack([v for i, v in enumerate(train) if side[i] != s])) for s in (0, 1)]
        for i, a in enumerate(test):
            b = np.column_stack([models[side[i]], fit(train[i])])
            losses[i, 0] += a[:, 0] @ a[:, 0]
            losses[i, 1:] += np.sum((a[:, :1] - a[:, 1:] @ b)**2, axis=0)
    if np.any(losses[:, 0] < 1e-18):
        raise ValueError("no residual signal")
    return 100 * (1 - losses[:, 1:] / losses[:, :1])


def rigid_check(tiles, centers, side, rays, block, purge):
    """Linearized height response to a direction-dependent rigid displacement."""
    # Each basis element interacts with all three frame-direction components.
    groups = ([0], [0, 1, 2], [0, 3, 4], [0, 1, 2, 5, 6, 7])
    losses = np.zeros((len(tiles), 1 + len(groups)))
    origin = centers.mean(axis=0)
    for k in range(5):
        held = np.arange(len(rays)) // block % 5 == k
        keep = ~held
        for offset in range(1, purge + 1):
            keep[offset:] &= ~held[:-offset]
            keep[:-offset] &= ~held[offset:]
        ref = rays - rays[keep].mean(axis=0)
        design = []
        for p, h, frames in tiles:
            x, z = p.T
            trend = np.c_[np.ones(len(x)), x, z, x*x, z*z, x*z]
            m = keep[frames]
            coef, _, rank, _ = np.linalg.lstsq(trend[m], h[m], rcond=None)
            if rank != 6:
                raise ValueError("underconstrained training patch")
            design.append((trend, coef, m))
        y0 = np.mean([coef[0] for _, coef, _ in design])
        train, test = [], []
        for i, (p, h, frames) in enumerate(tiles):
            trend, c, m = design[i]
            x, z = p.T
            # Height at fixed XZ: dy - slope_x*dx - slope_z*dz.
            n = np.c_[-c[1]-2*c[3]*x-c[5]*z, np.ones(len(x)), -c[2]-2*c[4]*z-c[5]*x]
            xx, zz = (p + centers[i] - origin).T
            arm = np.c_[xx, trend @ c - y0, zz]
            basis = np.c_[n[:, [1, 0, 2]], xx, -zz, np.cross(arm, n)]
            features = (basis[:, :, None] * ref[frames, None, :]).reshape(len(h), -1)
            a = np.c_[h, features]
            a -= trend @ np.linalg.lstsq(trend[m], a[m], rcond=None)[0]
            train.append(a[m])
            test.append(a[held[frames]])
        for s in (False, True):
            a = np.vstack([v for i, v in enumerate(train) if side[i] != s])
            t = np.vstack([v for i, v in enumerate(test) if side[i] == s])
            labels = np.concatenate([np.full(len(v), i) for i, v in enumerate(test) if side[i] == s])
            np.add.at(losses[:, 0], labels, t[:, 0]**2)
            for col, group in enumerate(groups, 1):
                idx = (1 + 3*np.array(group)[:, None] + np.arange(3)).ravel()
                b = a[:, idx]
                reg = np.diag(np.maximum(np.sum(b*b, axis=0), 1e-12))
                beta = np.linalg.solve(b.T @ b + 0.01 * reg, b.T @ a[:, 0])
                np.add.at(losses[:, col], labels, (t[:, 0] - t[:, idx] @ beta)**2)
    if np.any(losses[:, 0] < 1e-18):
        raise ValueError("no residual signal")
    return 100 * (1 - losses[:, 1:] / losses[:, :1])


def spatial_check(patches, sel, raw, ids, points, all_ids, unit, sizes, rigid=False):
    tiles, side = [], []
    outside = np.ones(len(points), dtype=bool)
    for i in np.flatnonzero(sel):
        x, z, c = patches[i]
        d = raw[:, [0, 2]] - [x, z]
        e = raw[:, 1] - d @ c[:2] - c[2]
        m = (abs(d).max(axis=1) < 6) & (abs(e) < 0.6)
        tiles.append((d[m], e[m], ids[m]))
        side.append(int(x > -102))
        outside &= abs(points[:, [0, 2]] - [x, z]).max(axis=1) >= 6
    side = np.array(side)
    ref = np.zeros((len(sizes), 3))
    np.add.at(ref, all_ids[outside], unit[outside])
    norm = np.linalg.norm(ref, axis=1)
    used = np.unique(np.concatenate([t[2] for t in tiles]))
    if np.any(norm[used] < 1e-6):
        raise ValueError("missing frame direction")
    ref[used] /= norm[used, None]
    print("tiles per side", np.bincount(side), "used frames", len(used))
    if rigid:
        centers = np.array([patches[i][:2] for i in np.flatnonzero(sel)])
        heights = [(d, e + d @ patches[i][2][:2] + patches[i][2][2], f)
                   for (d, e, f), i in zip(tiles, np.flatnonzero(sel), strict=True)]
        print("Y, XYZ, Y+tilt, XYZ+rotation")
        for axis in (0, 1):
            split = side.astype(bool) if axis == 0 else centers[:, axis] > np.median(centers[:, axis])
            print("axis", axis, np.bincount(split))
            for block, purge in [(10, 0), (10, 5), (20, 5)]:
                r = rigid_check(heights, centers, split, ref, block, purge)
                print(block, purge, "median", np.round(np.median(r, 0), 2),
                      "positive", (r > 0).sum(0), "worst", np.round(r.min(0), 1),
                      "beats Y", (r > r[:, :1]).sum(0))
        return
    results = []
    for block, purge in [(1, 0), (5, 0), (10, 0), (20, 0), (10, 5), (20, 5)]:
        g = cross_region(tiles, side, ref, block, purge)
        results.append(g[:, 0])
        rng = np.random.default_rng(2026)
        controls = []
        for _ in range(20):
            shuffled = ref.copy()
            shuffled[used] = ref[rng.permutation(used)]
            controls.append(np.median(cross_region(tiles, side, shuffled, block, purge)[:, 0]))
        print(block, purge, "other/local", np.median(g, 0), "positive", (g > 0).sum(0),
              "left/right", [round(np.median(g[side == s, 0]), 3) for s in (0, 1)],
              "shuffle median/max", np.median(controls), max(controls))
    values = np.array(results)
    print("always improved/worse", (values.min(0) > 0).sum(), (values.max(0) < 0).sum(),
          "median change by tile: min/median/max", np.percentile(np.median(values, 0), [0, 50, 100]))


def score(directory, patches, sel, raw, ids, tree, load, spatial=False, rigid=False):
    for key in ("frames", "live", "raw"):
        if Path(key).read_bytes() != (directory / key).read_bytes():
            raise ValueError(f"different source: {key}")
    rays = load(directory / "rays")
    points = load("raw")
    if rays.shape != points.shape:
        raise ValueError("ray count mismatch")
    sizes = np.fromfile("frames", "<u4")
    all_ids = np.repeat(np.arange(len(sizes)), sizes)
    lengths = np.linalg.norm(rays, axis=1)
    if not np.all(np.isfinite(lengths) & (lengths > 0)):
        raise ValueError("invalid direction")
    rays /= lengths[:, None]
    if spatial or rigid:
        return spatial_check(patches, sel, raw, ids, points, all_ids, rays, sizes, rigid)
    # Whole-frame control: remove all hits from the patch before averaging.
    sums = np.zeros((len(sizes), 3))
    np.add.at(sums, all_ids, rays)
    keep = tree.query(points)[0] < 0.65
    unit = rays
    rays = rays[keep]
    print("wave, frame, ray, frame+ray, external frame direction")
    for block in (1, 5, 10, 20):
        rows = []
        for i in np.flatnonzero(sel):
            x, z, c = patches[i]
            d = raw[:, [0, 2]] - [x, z]
            e = raw[:, 1] - d @ c[:2] - c[2]
            m = (abs(d).max(axis=1) < 6) & (abs(e) < 0.6)
            external = sums.copy()
            inside = abs(points[:, [0, 2]] - [x, z]).max(axis=1) < 6
            # Include even rejected samples when excluding the patch footprint.
            np.add.at(external, all_ids[inside], -unit[inside])
            ref = external[ids[m]]
            norm = np.linalg.norm(ref, axis=1, keepdims=True)
            if np.any(norm < 1e-6):
                raise ValueError("no independent direction outside patch")
            base = gains(d[m], e[m], ids[m], rays[m], block)
            control = gains(d[m], e[m], ids[m], ref / norm, block)
            rows.append(np.r_[base, control[2]])
        a = np.array(rows)
        print(block, len(a), "median", np.median(a, 0), "positive", (a > 0).sum(0),
              "beats wave", (a > a[:, :1]).sum(0))
