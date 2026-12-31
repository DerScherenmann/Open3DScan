"""Offline geometry-only repair copy. List candidates first; circular holes can be real.
Requires numpy, scipy, libigl with triangle bindings, tools/patch_height.rs probe.
"""
import argparse
import json
from collections import Counter
from pathlib import Path

import igl
import igl.triangle
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from obscan_disc import solve_heights


def simple(x):
    if len(np.unique(x, axis=0)) != len(x):
        return False
    # Reject touching or crossing non-adjacent segments, including collinear overlaps.
    y = np.roll(x, -1, axis=0)
    lo, hi = np.minimum(x, y), np.maximum(x, y)
    for i, (a, b) in enumerate(zip(x, y)):
        idx = np.arange(i+2, len(x) - int(i == 0))
        idx = idx[((lo[idx] <= hi[i]) & (hi[idx] >= lo[i])).all(axis=1)]
        if len(idx):
            c, d = x[idx], y[idx]
            def det(u, v):
                return u[..., 0]*v[..., 1] - u[..., 1]*v[..., 0]
            if np.any((det(b-a, c-a)*det(b-a, d-a) <= 0) & (det(d-c, a-c)*det(d-c, b-c) <= 0)):
                return False
    return True


def candidates(v, f):
    edges, owners, _ = igl.boundary_facets(f)
    ids, inv = np.unique(edges, return_inverse=True)
    ix = inv.reshape(-1, 2)
    graph = coo_matrix((np.ones(len(ix)), ix.T), shape=(len(ids),)*2)
    _, labels = connected_components(graph, directed=False)
    for k, size in enumerate(np.bincount(labels)):
        if not 12 <= size <= 1024:
            continue
        which = labels[ix[:, 0]] == k
        e = edges[which]
        if len(e) != size or any(len(np.unique(col)) != size for col in e.T):
            continue
        # Reverse source boundary winding for a patch with shared edges.
        links = dict(e[:, ::-1])
        loop = [min(links)]
        for _ in range(size-1):
            loop.append(links[loop[-1]])
        loop = np.array(loop)
        x = v[loop]
        origin = x.mean(axis=0)
        basis = np.linalg.svd(x-origin, full_matrices=False)[2].T.copy()
        incident = v[f[owners[which]]]
        normal = np.cross(incident[:, 1]-incident[:, 0], incident[:, 2]-incident[:, 0]).sum(0)
        if normal @ basis[:, 2] < 0:
            basis[:, 2] *= -1
        basis[:, 0] = np.cross(basis[:, 1], basis[:, 2])
        local = (x-origin) @ basis
        xy = local[:, :2]
        a, b = xy.T
        area = (a @ np.roll(b, -1) - b @ np.roll(a, -1)) / 2
        if area <= 0 or np.quantile(abs(local[:, 2]), .95) > .25:
            continue
        fit = np.linalg.lstsq(np.c_[2*xy, np.ones(size)], a*a+b*b, rcond=None)[0]
        radius = np.sqrt(max(0., fit[2] + fit[:2] @ fit[:2]))
        if not 2.4 <= radius <= 4.8 or not .75 <= area/(np.pi*radius**2) <= 1.25:
            continue
        residual = np.quantile(abs(np.linalg.norm(xy-fit[:2], axis=1)-radius), .95)
        if residual > .25*radius:
            continue
        yield dict(id=int(loop[0]), ids=loop, xy=xy, origin=origin, basis=basis,
                   center=origin + basis[:, :2] @ fit[:2], radius=float(radius), simple=simple(xy))


def triangulate(xy, step):
    if not .05 <= step <= 1 or not simple(xy):
        raise ValueError('invalid step or self-intersecting rim')
    ids = np.arange(len(xy))
    e = np.column_stack((ids, np.roll(ids, -1)))
    uv, f, *_ = igl.triangle.triangulate(np.ascontiguousarray(xy), e, flags=f'pYQa{step*step/2:.9f}')
    if not np.array_equal(uv[:len(xy)], xy) or len(f) != 2*len(uv)-len(xy)-2:
        raise ValueError('unexpected triangulation')
    if set(map(tuple, igl.boundary_facets(f)[0])) != set(map(tuple, e)):
        raise ValueError('inconsistent seam')
    return uv, f


def outer_plane(local, radius, gap):
    """Estimate the surrounding substrate from a separate 1.5 mm annulus."""
    r = np.linalg.norm(local[:, :2], axis=1)
    ring = local[(r >= radius+gap) & (r <= radius+gap+1.5) & (abs(local[:, 2]) <= .6)]
    bins = ((np.arctan2(ring[:, 1], ring[:, 0]) / (2*np.pi) % 1)*12).astype(int) % 12
    counts = np.bincount(bins, minlength=12)
    if (counts >= 3).sum() < 10:
        raise ValueError('incomplete outer support')
    samples = np.array([np.median(ring[bins == i], axis=0) for i in np.flatnonzero(counts >= 3)])
    design = np.column_stack((samples[:, :2], np.ones(len(samples))))
    model = np.linalg.lstsq(design, samples[:, 2], rcond=None)[0]
    if np.max(abs(design @ model - samples[:, 2])) > .15:
        raise ValueError('inconsistent outer support')
    return model


def check_seam(points, triangles, original_faces):
    """Check only edges touched by the patch, including their original neighbours."""
    before, patch = triangles[:original_faces], triangles[original_faces:]
    areas = igl.doublearea(points, patch)
    if not len(patch) or not np.isfinite(areas).all() or not (areas > 0).all():
        raise ValueError('degenerate patch')
    touched = np.zeros(len(points), dtype=bool)
    touched[patch] = True
    adjacent = before[touched[before].sum(axis=1) >= 2]
    counts = Counter(zip(patch.ravel(), patch[:, [1, 2, 0]].ravel()))
    added = tuple(counts)
    counts.update(zip(adjacent.ravel(), adjacent[:, [1, 2, 0]].ravel()))
    if any(counts[a, b] != 1 or counts[b, a] != 1 for a, b in added):
        raise ValueError('invalid edge incidence or winding on patch')


def run(args):
    v, f = igl.read_triangle_mesh(str(args.source))
    loops = list(candidates(v, f))
    report = [dict(id=r['id'], center=r['center'].tolist(), radius=r['radius'],
                   edges=len(r['ids']), simple=r['simple']) for r in loops]
    if not args.ids:
        print(json.dumps(report))
        return
    if not args.out or not args.solver or set(args.ids) - {r['id'] for r in loops if r['simple']}:
        raise ValueError('provide solver, new directory and only listed simple loops')
    verts, faces = [v], [f]
    if args.outer_gap is not None:
        if not 0 <= args.outer_gap <= 5:
            raise ValueError('outer gap must be in [0,5] mm')
        tree = cKDTree(v)
    for row, loop in zip(report, loops):
        if row['id'] not in args.ids:
            continue
        uv, tri = triangulate(loop['xy'], args.step)
        rim = loop['ids']
        fixed = np.arange(len(uv)) < len(rim)
        local = np.column_stack((uv, np.full(len(uv), np.nan)))
        local[fixed, 2] = (v[rim]-loop['origin']) @ loop['basis'][:, 2]
        local[:, 2] = solve_heights(local, tri, fixed, args.solver)
        row['height'] = 'harmonic'
        if args.outer_gap is not None:
            center = loop['center']
            ids = tree.query_ball_point(center, loop['radius']+args.outer_gap+2.)
            try:
                model = outer_plane((v[ids]-center) @ loop['basis'], loop['radius'], args.outer_gap)
            except ValueError as exc:
                row['outer_rejected'] = str(exc)
            else:
                offset = (center-loop['origin']) @ loop['basis'][:, :2]
                plane = (uv-offset) @ model[:2] + model[2]
                weight = np.minimum(cKDTree(uv[fixed]).query(uv)[0] / .75, 1.)
                local[:, 2] += weight * (plane-local[:, 2])
                row['height'] = 'outer-plane'
        added = local[~fixed] @ loop['basis'].T + loop['origin']
        start = sum(map(len, verts))
        mapped = np.r_[rim, start+np.arange(len(added))][tri]
        row.update(first_face=sum(map(len, faces)), faces=len(tri), new_vertices=len(added))
        verts.append(added)
        faces.append(mapped)
    points, triangles = np.vstack(verts), np.vstack(faces)
    old = set(map(tuple, igl.boundary_facets(f)[0]))
    removed = set(map(tuple, igl.boundary_facets(triangles[len(f):])[0][:, ::-1]))
    if not removed <= old or set(map(tuple, igl.boundary_facets(triangles)[0])) != old - removed:
        raise ValueError('unexpected boundary change')
    check_seam(points, triangles, len(f))
    args.out.mkdir(exist_ok=False)
    path = args.out / 'inferred.ply'
    igl.write_triangle_mesh(str(path), points, triangles, igl.FileEncoding.Binary)
    check, indices = igl.read_triangle_mesh(str(path))
    if not np.array_equal(indices, triangles) or not np.array_equal(check[:len(v)], v):
        raise ValueError('readback mismatch')
    check_seam(check, indices, len(f))
    with (args.out / 'patches.json').open('x') as out:
        json.dump(dict(source=str(args.source), step=args.step, outer_gap=args.outer_gap, original_faces=len(f),
                       original_vertices=len(v), joined_edges=len(removed), candidates=report), out, indent=2)
    print(len(removed), 'joined edges;', len(triangles)-len(f), 'inferred triangles')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--ids', type=int, nargs='+')
    parser.add_argument('--solver', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--step', type=float, default=.15)
    parser.add_argument('--outer-gap', type=float, help='try outer plane at gap in mm, retain harmonic on rejection')
    run(parser.parse_args())
