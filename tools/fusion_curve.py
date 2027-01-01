"""Offline comparison of matching local surfaces, in millimetres. See docs/architecture/fusion-contract-0.12.md."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import igl
import numpy as np
from scipy.spatial import cKDTree

GRIDS = (.25, .15, .10, .075, .05, .02)
METHODS = ('SurfaceNets', 'DualContouring')
TOL = (.001, .002, .005, .01, .02, .03, .05, .075, .1, .15, .2, .3, .5)


def load_stl(path):
    with path.open('rb') as f:
        f.seek(80)
        count = int.from_bytes(f.read(4), 'little')
        if not count or path.stat().st_size != 84 + 50*count:
            raise ValueError('Expected a complete binary STL')
        dtype = [('normal', '<3f4'), ('vertices', '<f4', (3, 3)), ('attr', '<u2')]
        mesh = np.fromfile(f, dtype=dtype, count=count)['vertices'].astype(float)
    if not np.isfinite(mesh).all():
        raise ValueError('Non-finite STL')
    return mesh


def validate_pair(points, mesh):
    if (points.ndim != 2 or points.shape[1] != 6 or not len(points)
            or not np.isfinite(points).all()
            or not np.allclose(np.linalg.norm(points[:, 3:], axis=1), 1, atol=.001)):
        raise ValueError('Expected finite XYZ and unit normals')
    tree = cKDTree(np.unique(mesh.reshape(-1, 3), axis=0))
    d, _ = tree.query(points[:, :3], distance_upper_bound=.002)
    if not np.isfinite(d).all():
        raise ValueError('ASC is not in the same frame as the STL export')


def read_probe(folder):
    for h in GRIDS:
        for name in METHODS:
            path = folder / f'{h:.3f}-{name}.dat'
            with path.open('rb') as f:
                n = int.from_bytes(f.read(8), 'little')
                remaining = path.stat().st_size - 8 - 12*n
                if remaining < 0 or remaining % 12:
                    raise ValueError('Truncated probe output')
                x = np.fromfile(f, '<f4', 3*n).reshape(-1, 3).astype(float)
                t = np.fromfile(f, '<u4').reshape(-1, 3)
                if not np.isfinite(x).all() or (t >= n).any():
                    raise ValueError('Invalid geometry')
                yield h, name, x[t]


def distances(src, dst, center, radius):
    q = src.mean(axis=1)
    inside = np.linalg.norm(q - center, axis=1) < radius
    m = src[inside]
    area = np.linalg.norm(np.cross(m[:, 1] - m[:, 0], m[:, 2] - m[:, 0]), axis=1) / 2
    if not len(dst) or not len(m):
        return np.full(len(m), np.inf), area
    faces = np.arange(dst.size // 3, dtype=np.int64).reshape(-1, 3)
    sq, _, _ = igl.point_mesh_squared_distance(q[inside], dst.reshape(-1, 3), faces)
    return np.sqrt(sq), area


def curve(forward, reverse, tolerances):
    def hit(pair):
        d, w = pair
        return np.array([w[d <= t].sum() / w.sum() if w.sum() else 0. for t in tolerances])
    r, p = hit(forward), hit(reverse)
    f = np.divide(2*r*p, r+p, out=np.zeros_like(r), where=r+p > 0)
    return dict(reference_hit=r, candidate_hit=p, agreement=f)


def compare(ref, candidate, center, radius, tolerances):
    return curve(distances(ref, candidate, center, radius),
                 distances(candidate, ref, center, radius), tolerances)


def edges(m, center, radius):
    # Select edges, not triangles: every incident face still contributes.
    x, t = np.unique(m.reshape(-1, 3), axis=0, return_inverse=True)
    t = t.reshape(-1, 3)
    pairs = np.vstack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]])
    keep = np.linalg.norm(x - center, axis=1) < radius
    e, count = np.unique(np.sort(pairs[keep[pairs].all(axis=1)], axis=1),
                         axis=0, return_counts=True)
    free = x[e[count == 1]]
    return dict(open=len(free), overfull=int((count > 2).sum()),
                boundary_mm=float(np.linalg.norm(free[:, 1] - free[:, 0], axis=1).sum()))


def pool(pairs):
    return tuple(np.concatenate(arrays) for arrays in zip(*pairs))


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('asc', 'stl', 'probe', 'out'):
        parser.add_argument(arg, type=Path)
    parser.add_argument('--rows', nargs='+', type=int, default=[0, 397199, 794398])
    args = parser.parse_args()
    probe = args.probe.resolve(strict=True)
    inputs = [args.asc, args.stl, probe, Path(__file__)]
    hashes = [digest(p) for p in inputs]
    points = np.loadtxt(args.asc, ndmin=2)
    mesh = load_stl(args.stl)
    validate_pair(points, mesh)
    if min(args.rows) < 0 or max(args.rows) >= len(points):
        parser.error('Invalid ASC row')
    centers = points[args.rows, :3]
    if len(centers) > 1 and cKDTree(centers).query_pairs(8):
        parser.error('Overlapping measurement regions')
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    records, groups = [], {}
    for index, c in zip(args.rows, centers):
        # All triangles which could score within max(TOL) of an interior sample.
        ref = mesh[((lo <= c+6) & (hi >= c-6)).all(axis=1)]
        points_here = points[np.linalg.norm(points[:, :3]-c, axis=1) <= 6]
        if not (np.linalg.norm(ref.mean(axis=1)-c, axis=1) < 4).any():
            raise ValueError('No interior reference faces')
        original = edges(ref, c, 4)
        with tempfile.TemporaryDirectory() as tmp:
            with tempfile.TemporaryFile(mode='w+') as data:
                np.savetxt(data, points_here)
                data.seek(0)
                subprocess.run([probe], cwd=tmp, stdin=data, check=True, timeout=180)
            for h, method, m in read_probe(Path(tmp)):
                fwd = distances(ref, m, c, 4)
                rev = distances(m, ref, c, 4)
                groups.setdefault((h, method), []).append((fwd, rev))
                records.append(dict(row=index, voxel_mm=h, method=method, points=len(points_here),
                                    reference=original, candidate=edges(m, c, 4),
                                    triangles=len(rev[0]), reference_triangles=len(fwd[0]),
                                    scores={k: v.tolist() for k, v in curve(fwd, rev, TOL).items()}))
    if hashes != [digest(p) for p in inputs]:
        raise RuntimeError('Input changed during measurement')
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out / 'curve.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['voxel_mm', 'method', 'tolerance_mm', 'reference_hit', 'candidate_hit', 'agreement'])
        for (h, method), pairs in groups.items():
            forward, reverse = zip(*pairs)
            scores = curve(pool(forward), pool(reverse), TOL)
            for row in zip(TOL, *scores.values()):
                writer.writerow([h, method, *row])
    result = dict(protocol='oriented-export-v1', tolerance_mm=TOL, patches=records,
                  sha256=dict(zip(['asc', 'stl', 'probe', 'script'], hashes)))
    (args.out / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
