"""Compare opening and wall radius within one registered frame, before fusion.
Usage: scanspray_pairs.py Scanvergleich.json CAPTURE_DIR [archive numbers ...]
The shared fitted center and surface remain registration-dependent. This is
not a fit of a physical edge radius or a test of the raw sensor pixels.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from ultra_holdout import observations
from scanspray_features import fit, ring
from fusion_curve import digest


def paired(xy, depth, frames, degrees=10):
    radius = np.linalg.norm(xy, axis=1)
    outer = (depth >= .1) & (depth < .2)
    inner = (depth >= .5) & (depth < .8)
    rows = {}
    for key in np.intersect1d(frames[outer], frames[inner]):
        a = np.flatnonzero(outer & (frames == key))
        b = np.flatnonzero(inner & (frames == key))
        dot = xy[a] @ xy[b].T
        norm = radius[a, None]*radius[b]
        i, j = np.where((norm > 0) & (dot >= np.cos(np.radians(degrees))*norm))
        if len(i):
            rows[int(key)] = float(np.median(radius[a[i]]-radius[b[j]]))
    return rows


def local_depth(depth, top, frames):
    adjusted = np.full(len(depth), np.nan)
    for idx in np.split(np.arange(len(frames)), np.flatnonzero(np.diff(frames)) + 1):
        support = idx[top[idx]]
        if len(support) >= 5:
            adjusted[idx] = depth[idx] - np.median(depth[support])
    return adjusted


def analyze(points, frames):
    xy = points[:, :2]
    r = np.linalg.norm(xy, axis=1)
    top = (r > 3) & (points[:, 2] > 50) & (points[:, 2] < 51.2)
    if top.sum() < 50:
        return {'status': 'missing top'}
    a, b, c = fit(xy[top], points[top, 2])
    depth = a + b*xy[:, 0] + c*xy[:, 1] - points[:, 2]
    wall = ring(xy[(depth >= .5) & (depth < .8) & (r < 2.8)])
    if 'center' not in wall:
        return {'status': 'insufficient sectors', 'wall': wall}
    near = r < 2.8
    out = {'wall': wall, 'trials': []}
    adjusted = local_depth(depth, top, frames)
    for angle, local in ((5, False), (10, False), (20, False), (10, True)):
        z = adjusted if local else depth
        pairs = paired(xy[near]-wall['center'], z[near], frames[near], angle)
        values = list(pairs.values())
        out['trials'].append(dict(degrees=angle, local_top=local, frames=len(values),
                                  positive=sum(v > 0 for v in values),
                                  radial_mm=np.quantile(values, [.1, .5, .9]).tolist() if values else None,
                                  by_frame=pairs))
    return out


def evaluate(path, row):
    chunks = [[], []]
    for seq, world in observations(path, 0):
        coords = world @ row['R'] + row['T']
        for group, center in zip(chunks, [(-50.3, 2.4, 0), (91.6, -2.4, 0)]):
            p = coords-center
            p = p[np.hypot(p[:, 0], p[:, 1]) < 6]
            if len(p):
                group.append(np.c_[p, np.full(len(p), seq)])
    sides = []
    for group in chunks:
        v = np.vstack(group) if group else np.empty((0, 4))
        sides.append(analyze(v[:, :3], v[:, 3].astype(int)))
    return dict(name=path.name, sha256=digest(path), sides=sides)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('registration', type=Path)
    parser.add_argument('captures', type=Path)
    parser.add_argument('ids', type=int, nargs='*')
    args = parser.parse_args()
    for row in json.loads(args.registration.read_text()):
        if args.ids and row['i'] not in args.ids:
            continue
        name = row['name']
        if Path(name).name != name or not name.endswith('.raptor-derv'):
            raise ValueError('invalid filename')
        print(json.dumps(evaluate(args.captures/name, row), allow_nan=False), flush=True)
