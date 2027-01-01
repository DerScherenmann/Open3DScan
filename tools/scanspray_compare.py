"""Compare test_scanspray against the independent turntable capture (mm).
Fixture-specific initialization and ROIs, not a generic registration method.
Inputs: Fused.ply Fused_test_scanspray.asc capture.raptor-derv report.json mesh.obj ...
Requires numpy, scipy and libigl. No scaling, distance trimming or hole filling.
"""
import argparse
import hashlib
import json
from pathlib import Path

import igl
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from ultra_holdout import observations


def frame(x, guess):
    n = guess / np.linalg.norm(guess)
    for width in (7, 3, 1, .4, .2, .12):
        z = x @ n
        hist, edges = np.histogram(z, bins=np.arange(-800, 800, width))
        plane = x[abs(z - (edges[hist.argmax()] + width / 2)) < width * 1.35]
        if len(plane) < 100:
            raise ValueError('table not found')
        center = plane.mean(0)
        axis = np.linalg.eigh(np.cov(plane.T))[1][:, 0]
        n = axis if axis @ n > 0 else -axis
    z = (x - center) @ n
    if (z < -15).sum() > (z > 15).sum():
        n, z = -n, -z
    top = x[(z > 30) & (z < 65)]
    top = top[np.linalg.norm(top - np.median(top, axis=0), axis=1) < 130]
    origin = top.mean(0)
    t = top - origin
    t -= np.outer(t @ n, n)
    u = np.linalg.eigh(np.cov(t.T))[1][:, -1]
    u *= np.sign(u[np.argmax(abs(u))])
    basis = np.column_stack([u, np.cross(n, u), n])
    origin -= n * ((origin - center) @ n)
    return basis, origin


def align(source, target, normals):
    tree = cKDTree(target)
    rot, offset = np.eye(3), np.zeros(3)
    for gate in (4., 2., 1., .6, .35):
        for _ in range(12):
            moved = source @ rot + offset
            dist, idx = tree.query(moved, distance_upper_bound=gate)
            valid = np.isfinite(dist)
            idx, p = idx[valid], moved[valid]
            n = normals[idx]
            residual = np.sum((target[idx] - p) * n, axis=1)
            w = 1 / np.hypot(1, residual / (gate * .3))
            design = np.column_stack([np.cross(p, n), n])
            delta, _, rank, _ = np.linalg.lstsq(design * w[:, None], residual * w, rcond=None)
            if rank < 6:
                raise ValueError('underconstrained registration')
            step = Rotation.from_rotvec(delta[:3]).as_matrix().T
            rot, offset = rot @ step, offset @ step + delta[3:]
            if np.linalg.norm(delta) < 1e-7:
                break
    return rot, offset


def regions(points):
    x, y, z = points.T
    return {'bar': (abs(x) < 116) & (abs(y) < 17) & (z >= 38) & (z < 53),
            'ribs': (abs(x) < 74) & (abs(y) < 17) & (z >= 4) & (z < 38)}


def stats(d):
    if not len(d) or not np.isfinite(d).all():
        raise ValueError('missing or invalid distances')
    return dict(n=len(d), median_mm=float(np.median(d)), p95_mm=float(np.quantile(d, .95)),
                rms_mm=float(np.sqrt(np.mean(d ** 2))),
                **{f'within_{t}mm_pct': float(100 * np.mean(d <= t)) for t in (.05, .1, .2, .5)})


def sample(v, f):
    # Only reduce the sampling domain. The distance queries use the full target.
    box = np.all(abs(v - [0, 0, 28]) <= [118, 19, 27], axis=1)
    tri = v[f[box[f].any(axis=1)]]
    a, b, c = tri.transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    rng = np.random.default_rng(42)
    ids = rng.choice(len(area), 180000, p=area / area.sum())
    uv = rng.random((len(ids), 2))
    flip = uv.sum(axis=1) > 1
    uv[flip] = 1 - uv[flip]
    return a[ids] + uv[:, :1] * (b[ids] - a[ids]) + uv[:, 1:] * (c[ids] - a[ids])


def measure(points, v, f):
    masks = regions(points)
    keep = masks['bar'] | masks['ribs']
    d2, _, _ = igl.point_mesh_squared_distance(points[keep], v, f)
    d = np.sqrt(d2.ravel())
    return {name: stats(d[mask[keep]]) for name, mask in masks.items()}


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('ply', 'asc', 'derived', 'output'):
        parser.add_argument(key, type=Path)
    parser.add_argument('meshes', type=Path, nargs='+')
    args = parser.parse_args()
    v, f = igl.read_triangle_mesh(str(args.ply))
    v = v * [1, -1, -1]
    asc = np.loadtxt(args.asc)
    if asc.shape != (len(v), 6) or not np.isfinite(asc).all() or not np.allclose(
            asc[:, :3], v, atol=.001, rtol=0):
        raise ValueError('ASC is not the matching oriented export')
    world = np.vstack([p for _, p in observations(args.derived, 0)])
    ma, oa = frame(v, np.linalg.eigh(np.cov(v.T))[1][:, 0])
    ref = (v - oa) @ ma
    mb, ob = frame(world, np.array([.107, .993, .051]))
    # Opposite placement, seeded from the asymmetric bore pattern.
    mb = mb @ np.diag([-1, -1, 1])
    shift = np.array([8., -1.5, 0.]) - ob @ mb
    initial = world @ mb + shift
    src = initial[regions(initial)['bar']]
    ids = np.unique(np.floor(src / .32), axis=0, return_index=True)[1]
    mask = regions(ref)['bar']
    r, t = align(src[ids], ref[mask], asc[mask, 3:] @ ma)
    rotation, translation = mb @ r, shift @ r + t
    registered = world @ rotation + translation
    data = dict(scope='independent captures, bar ICP, not absolute accuracy',
                derived_sha256=digest(args.derived), ply_sha256=digest(args.ply),
                asc_sha256=digest(args.asc), world_rotation=rotation.tolist(),
                world_translation=translation.tolist(), asc_origin=oa.tolist(),
                asc_basis=ma.tolist(), fit_points=len(ids),
                derived_to_windows=measure(registered, ref, f), meshes=[])
    print(data['derived_to_windows'], flush=True)
    reference_samples = sample(ref, f)
    # Distinguish missing nearby input observations from mesh coverage.
    # Point spacing contributes to these distances; they are not surface errors.
    nearest = cKDTree(registered).query(reference_samples)[0]
    data['windows_to_nearest_derived_point'] = {
        name: stats(nearest[keep]) for name, keep in regions(reference_samples).items()
    }
    for path in args.meshes:
        with path.open('rb') as stream:
            if not stream.readline(512).strip().endswith(data['derived_sha256'].encode()):
                raise ValueError(f'wrong Derived provenance: {path.name}')
        vertices, faces = igl.read_triangle_mesh(str(path))
        vertices = vertices @ rotation + translation
        result = dict(name=path.name, sha256=digest(path), faces=len(faces),
                      windows_to_ods=measure(reference_samples, vertices, faces),
                      ods_to_windows=measure(sample(vertices, faces), ref, f))
        data['meshes'].append(result)
        print(result, flush=True)
        del vertices, faces
    with args.output.open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
