"""Reconstruct Windows model.ply patches using the native ultra_reference.rs probe.
Compare to a separate mesh cache without registering or fitting the points.
The intensity column is retained for inventory only, never used as a pose.
"""
import argparse
import io
import json
from pathlib import Path
import subprocess

import numpy as np
import fusion_curve as fc
from obscan_mesh import load_cache
from ultra_reference import percentile


def read_model(stream):
    lines = []
    budget = 8192
    while budget:
        raw = stream.readline(budget)
        if not raw.endswith(b'\n'):
            raise ValueError('incomplete header')
        budget -= len(raw)
        text = raw.decode('ascii').rstrip('\r\n')
        if text == 'end_header':
            break
        if not text.startswith('comment '):
            lines.append(text)
    else:
        raise ValueError('oversize header')
    fields = ['property float '+s for s in 'x y z intensity nx ny nz'.split()]
    if (lines[:2] != ['ply', 'format binary_little_endian 1.0'] or lines[3:] != fields
            or not lines[2].startswith('element vertex ')):
        raise ValueError('expected XYZ, intensity and normals')
    n = int(lines[2][15:])
    if not 0 < n <= 8_000_000:
        raise ValueError('invalid model size')
    data = stream.read(n*28 + 1)
    if len(data) != n*28:
        raise ValueError('unexpected model length')
    rows = np.frombuffer(data, '<f4').reshape(n, 7)
    if not np.isfinite(rows).all() or not np.allclose(np.linalg.norm(rows[:, 4:], axis=1), 1, atol=.001):
        raise ValueError('nonfinite value or invalid normal')
    return rows[:, [0,1,2,4,5,6]], rows[:, 3]


def centers(xyz, count):
    chosen = []
    for i in np.random.default_rng(42).permutation(len(xyz)):
        if all(np.linalg.norm(xyz[i]-c) > 12 for c in chosen):
            chosen.append(xyz[i])
            if len(chosen) == count:
                return chosen
    raise ValueError('insufficient separated patches')


def run(model, cache, probe, pitch, band=None):
    if band is None:
        band = min(.3, 3*pitch)
    with model.open('rb') as stream:
        points, labels = read_model(stream)
    v, f, _ = load_cache(cache)
    tree = fc.cKDTree(points[:, :3])
    sites = centers(points[:, :3], 12)
    # Keep all reference triangles whose AABB intersects each padded box.
    regions = [[] for _ in sites]
    for start in range(0, len(f), 200000):
        block = v[f[start:start+200000]]
        lo, hi = block.min(1), block.max(1)
        for c, region in zip(sites, regions):
            region.append(block[((lo <= c+6) & (hi >= c-6)).all(1)])
    rows = []
    for c, region in zip(sites, regions):
        reference = np.concatenate(region).astype(float)
        local = points[sorted(tree.query_ball_point(c, 6))]
        if not len(reference) or len(local) > 100000:
            raise ValueError('empty cache region or oversized patch')
        text = io.BytesIO()
        np.savetxt(text, local, fmt='%.9g')
        for radius in (.2, .3, .4):
            raw = subprocess.check_output([probe, '--positive-support', str(pitch),
                                           str(radius), str(band)], input=text.getvalue())
            mesh = np.frombuffer(raw, '<f4').reshape(-1,3,3).astype(float)
            forward = fc.distances(reference, mesh, c, 4)
            reverse = fc.distances(mesh, reference, c, 4)
            if not forward[1].sum():
                raise ValueError('no reference area')
            rows.append((radius, c.tolist(), len(local), forward, reverse,
                         fc.edges(mesh, c, 4), fc.edges(reference, c, 4)))
    results = []
    for radius in sorted(set(r[0] for r in rows)):
        subset = [r for r in rows if r[0] == radius]
        for patch, group in [('all', subset)] + [(i, [r]) for i,r in enumerate(subset)]:
            a,b = [fc.pool([r[j] for r in group]) for j in (3,4)]
            p95 = [percentile(pair,.95) for pair in (a,b)]
            results.append(dict(patch=patch, radius_mm=radius, points=sum(r[2] for r in group),
                                boundary_mm=sum(r[5]['boundary_mm'] for r in group),
                                cache_boundary_mm=sum(r[6]['boundary_mm'] for r in group),
                                overfull=sum(r[5]['overfull'] for r in group),
                                p95_mm=[x if x is not None and np.isfinite(x) else None for x in p95],
                                **{k:v.tolist() for k,v in fc.curve(a,b,[.02,.05,.1]).items()}))
    return dict(model_sha256=fc.digest(model), pitch_mm=pitch, band_mm=band, model_points=len(labels),
                intensity_range=[float(labels.min()),float(labels.max())],
                centers_mm=[c.tolist() for c in sites], tolerances_mm=[.02,.05,.1], results=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('model','cache','probe'):
        parser.add_argument(name, type=Path)
    parser.add_argument('pitch', type=float, choices=(.05,.1123198))
    parser.add_argument('--band', type=float, choices=(.15,.2,.25,.3))
    print(json.dumps(run(**vars(parser.parse_args())), allow_nan=False))
