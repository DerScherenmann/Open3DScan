"""Explicit geometry-only marker repair copy, not a measurement or scanner filter."""
import argparse
import json
from pathlib import Path

import igl
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from obscan_stitch import candidates, check_seam, outer_plane


def project(x, f, seeds, plane, radius, width):
    if not 0 < width <= 3:
        raise ValueError('transition must be in (0,3] mm')
    delta = x[:, :2] @ plane[:2] + plane[2] - x[:, 2]
    t = np.clip((radius+width-np.linalg.norm(x[:, :2], axis=1))/width, 0, 1)
    eligible = (t > 0) & (abs(delta) <= .6)
    a, b = f.ravel(), f[:, [1, 2, 0]].ravel()
    ok = eligible[a] & eligible[b]
    graph = coo_matrix((np.ones(ok.sum()), (a[ok], b[ok])), shape=(len(x),)*2)
    _, labels = connected_components(graph, directed=False)
    if not eligible[seeds].all() or len(np.unique(labels[seeds])) != 1:
        raise ValueError('unsupported or disconnected seed')
    t[labels != labels[seeds[0]]] = 0
    return x[:, 2] + delta*t*t*(3-2*t)


def cross(v, f):
    a, b, c = v[f].transpose(1, 0, 2)
    return np.cross(b-a, c-a)


def run(source, stitched, out, width):
    meta = json.loads((stitched/'patches.json').read_text())
    v, f = igl.read_triangle_mesh(str(stitched/'inferred.ply'))
    p, g = igl.read_triangle_mesh(str(source))
    n, m = len(p), len(g)
    if not np.array_equal(v[:n], p) or not np.array_equal(f[:m], g):
        raise ValueError('source mismatch')
    check_seam(v, f, m)
    loops = {l['id']: l for l in candidates(p, g)}
    result = v.copy()
    owner = np.full(len(v), -1)
    tree = cKDTree(v)
    for row in meta['candidates']:
        if 'faces' not in row:
            continue
        l = loops[row['id']]
        c, b, r = l['center'], l['basis'], l['radius']
        ids = np.array(tree.query_ball_point(c, r+4))
        x = (v[ids]-c) @ b
        plane = outer_plane(x[ids < n], r, 1.5)
        index = np.full(len(v), -1)
        index[ids] = np.arange(len(ids))
        local = index[f]
        seeds = index[l['ids']]
        if seeds.min() < 0 or not l['simple']:
            raise ValueError('invalid rim')
        z = project(x, local[(local >= 0).all(axis=1)], seeds, plane, r, width)
        change = z != x[:, 2]
        active = ids[change]
        if (owner[active] >= 0).any():
            raise ValueError('overlapping repairs')
        owner[active] = l['id']
        result[active] += (z[change]-x[change, 2])[:, None]*b[:, 2]
    touched = f[(owner[f] >= 0).any(axis=1)]
    normal = cross(v, touched)
    # Back off locally rather than folding steep triangles onto the plane.
    for step in range(24):
        trial = result
        bad = (normal*cross(trial, touched)).sum(axis=1) <= 0
        if not bad.any():
            break
        fix = np.unique(touched[bad])
        result[fix] = (result[fix]+v[fix])*.5
    else:
        raise ValueError('unresolved face reversal')
    check_seam(trial, f, m)
    moved = np.flatnonzero((trial != v).any(axis=1))
    if not len(moved) or (owner[moved] < 0).any():
        raise ValueError('unexpected changes')
    out.mkdir(exist_ok=False)
    path = str(out/'inferred.ply')
    igl.write_triangle_mesh(path, trial, f, igl.FileEncoding.Binary)
    q, triangles = igl.read_triangle_mesh(path)
    if not np.array_equal(q, trial) or not np.array_equal(f, triangles):
        raise ValueError('readback mismatch')
    np.savez_compressed(out/'changes.npz', ids=moved, before=v[moved], loop=owner[moved], original_count=n)
    print('original moved in copy:', (moved < n).sum(), 'inferred moved:', (moved >= n).sum(),
          'backoff passes:', step, 'affected faces:', len(touched))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('source', 'stitched', 'out'):
        parser.add_argument(key, type=Path)
    parser.add_argument('--width', required=True, type=float, help='transition in mm outside fitted radius')
    run(**vars(parser.parse_args()))
