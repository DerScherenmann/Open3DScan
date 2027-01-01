"""Read-only test of normal/grid alignment, not an inverse reconstruction.
Use phase_cells from obscan_grid.py at the same pitch and on the same cache.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from obscan_mesh import load_cache_records


def edge_distance(x, normals):
    """Minimum Euclidean distance in cells from ±half-cell segment to a grid edge."""
    length = np.linalg.norm(normals, axis=1, keepdims=True)
    unit = normals / np.where(length == 0, 1., length)
    frac = x - np.floor(x)
    best = np.full(len(x), np.inf)
    for i, j in ((0, 1), (0, 2), (1, 2)):
        a, b = unit[:, i], unit[:, j]
        den = a*a + b*b
        # With displacement <= 0.5 the nearest integer is either floor or ceil.
        for u in (frac[:, i], frac[:, i] - 1):
            for w in (frac[:, j], frac[:, j] - 1):
                t = np.clip((u*a + w*b) / np.where(den == 0, 1., den), -.5, .5)
                best = np.minimum(best, (u - t*a)**2 + (w - t*b)**2)
    return np.sqrt(best)


def span_quantiles(v, f, q, pitch):
    """Classify by largest axis extent, independent of phase or vertex normals."""
    span = np.empty(len(f))
    scalar = np.empty(len(f))
    for i in range(0, len(f), 100000):
        ids = f[i:i + 100000]
        span[i:i + len(ids)] = np.ptp(v[ids], axis=1).max(axis=1) / pitch
        scalar[i:i + len(ids)] = q[ids].mean(axis=1, dtype=float)
    result = {}
    used = np.zeros(len(f), dtype=bool)
    for scale in (1, 2, 4, 8, 'other'):
        mask = ~used if scale == 'other' else abs(span - scale) <= .1 * scale
        used |= mask
        result[str(scale)] = dict(n=int(mask.sum()), median=float(np.median(scalar[mask])) if mask.any() else None)
    return result


def audit(path, pitch, phase):
    x, f = load_cache_records(path)
    if not np.isfinite(x).all() or f.max() >= len(x) or not np.isfinite(phase).all() or not 0 < pitch < np.inf:
        raise ValueError('invalid cache or grid')
    v = x[:, :3].astype(np.float32) * np.float32(1000)
    n = x[:, 4:].astype(float)
    counts = {}
    for name, shift in [('static', None), ('normal', 0), ('neighbor', 1), ('shifted', 1333)]:
        hits = 0
        for i in range(0, len(v), 100000):
            points = v[i:i + 100000].astype(float) / pitch - phase
            direction = np.zeros_like(points) if shift is None else n[(np.arange(i, i + len(points)) - shift) % len(n)]
            hits += int((edge_distance(points, direction) <= .005).sum())
        counts[name] = hits
    return dict(name=path.name, vertices=len(v), faces=len(f), pitch_mm=pitch, phase=phase,
                hits=counts, spans=span_quantiles(v, f, x[:, 3], pitch))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path)
    parser.add_argument('pitch', type=float)
    parser.add_argument('phase', nargs=3, type=float)
    args = parser.parse_args()
    print(json.dumps(audit(args.cache, args.pitch, args.phase), allow_nan=False))
