"""Check a known axis-aligned pitch against mesh vertices and triangle incidence.
Only grid phases and nested offsets are fitted. No pose, scale or pitch search.
"""
import argparse
import json
from pathlib import Path

import igl
import numpy as np
from obscan_mesh import load_cache


def measure(v, f, h, scores=None):
    if (not np.isfinite(h) or h <= 0 or v.ndim != 2 or v.shape[1] != 3
            or f.ndim != 2 or f.shape[1] != 3 or not len(f) or not len(v)
            or not np.isfinite(v).all() or f.dtype.kind not in 'iu'
            or f.min() < 0 or f.max() >= len(v)):
        raise ValueError('invalid pitch or mesh')
    tol = .005
    coords = np.asarray(v, dtype=float) / h
    phases = []
    for axis in coords.T:
        # Circular histogram, including the wrap across phase zero.
        hist = np.bincount(np.floor((axis % 1) * 256).astype(int) % 256, minlength=256)
        peak = int(np.argmax(hist + np.roll(hist, 1) + np.roll(hist, -1)))
        center = (peak + .5) / 256
        delta = axis - center
        delta -= np.rint(delta)
        phase = float((center + np.median(delta[np.abs(delta) < .012])) % 1)
        phases.append(phase)
        axis -= phase
    locked = (abs(coords - np.rint(coords)) <= tol).sum(axis=1)
    shared = edges = 0
    quality = {}
    if scores is not None and (scores.shape != (len(v),) or not np.isfinite(scores).all()):
        raise ValueError('invalid scalar')
    # Infer one nested origin per level, never an offset per triangle.
    coarse = {}
    offsets = {}
    offset = np.zeros(3, dtype=int)
    level = np.zeros(len(f), dtype=np.uint8)
    for step in (1, 2, 4, 8):
        if step > 1:
            for j, axis in enumerate(coords.T):
                rounded = np.rint(axis)
                bins = rounded[abs(axis - rounded) <= tol].astype(np.int64) % step
                counts = np.bincount(bins, minlength=step)
                if counts[offset[j] + step // 2] > counts[offset[j]]:
                    offset[j] += step // 2
            offsets[str(step)] = offset.tolist()
        grid = (coords - offset) / step
        eps = tol / step
        on_edge = (abs(grid - np.rint(grid)) <= eps).sum(axis=1) >= 2
        count = 0
        for start in range(0, len(f), 100000):
            ids = f[start:start + 100000]
            seen = level[start:start + len(ids)]
            eligible = np.flatnonzero(seen == 0)
            xyz = grid[ids[eligible]]
            ok = (np.ceil(xyz.max(axis=1) - 1 - eps) <= np.floor(xyz.min(axis=1) + eps)).all(axis=1)
            if step == 1:
                shared += int(ok.sum())
            ok &= on_edge[ids[eligible]].all(axis=1)
            seen[eligible[ok]] = step
            count += int(ok.sum())
        if scores is not None and count:
            quality[str(step)] = np.quantile(scores[f[level == step]].mean(axis=1), [.1, .5, .9]).tolist()
        if step == 1:
            edges = count
        else:
            coarse[str(step)] = count
    return dict(pitch_mm=h, tolerance_mm=h * tol, phase_cells=phases,
                coarse_only_edges=coarse, nested_offsets=offsets, scalar_p10_p50_p90=quality,
                vertices=len(v), edge_interior=int((locked == 2).sum()),
                corner=int((locked == 3).sum()), faces=len(f), shared_cube=shared,
                shared_cube_edges=edges)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pitch_mm', type=float)
    parser.add_argument('paths', nargs='+', type=Path)
    args = parser.parse_args()
    for path in args.paths:
        if path.suffix in ('.db', '.obscan'):
            vertices, faces, scores = load_cache(path)
        else:
            scores = None
            vertices, faces = igl.read_triangle_mesh(str(path))
        print(json.dumps(dict(name=path.name, **measure(vertices, faces, args.pitch_mm, scores))), flush=True)
        del vertices, faces
