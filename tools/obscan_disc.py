"""Independent marker patch diagnostic. New inferred OBJ parts, never merged into source.
Centers are explicit hypotheses, not marker detections. No target vertices in solver.
"""
import argparse
import json
from pathlib import Path
import subprocess

import igl
import numpy as np
from scipy.spatial import Delaunay, cKDTree


def make_disc(points, radius, width, step, sectors, max_gap=0):
    if not (0 < step < radius <= 100*step and width > 0 and 6 <= sectors <= 360):
        raise ValueError('invalid disc settings')
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('invalid observations')
    r = np.linalg.norm(points[:, :2], axis=1)
    ring = points[(r >= radius) & (r <= radius + width)]
    angle = np.arctan2(ring[:, 1], ring[:, 0]) / (2*np.pi) % 1
    bins = (angle * sectors).astype(int) % sectors
    known = np.unique(bins)
    if not 0 <= max_gap <= sectors // 6 or len(known) < .75 * sectors:
        raise ValueError('incomplete rim')
    if np.diff(np.r_[known, known[0]+sectors]).max() - 1 > max_gap:
        raise ValueError('incomplete rim')
    values = np.array([np.median(ring[bins == i, 2]) for i in known])
    heights = np.interp(np.arange(sectors), known, values, period=sectors)
    # Triangular lattice with a separate circular Dirichlet boundary.
    size = int(np.ceil(2*radius/step))
    j, i = np.mgrid[-size:size+1, -size:size+1]
    xy = np.column_stack(((i + (j % 2)*.5).ravel(), j.ravel()*np.sqrt(.75))) * step
    xy = xy[np.linalg.norm(xy, axis=1) < radius*np.cos(np.pi/sectors) - .5*step]
    t = (np.arange(sectors) + .5) * 2*np.pi/sectors
    rim = np.column_stack((radius*np.cos(t), radius*np.sin(t), heights))
    vertices = np.vstack((rim, np.column_stack((xy, np.full(len(xy), np.nan)))))
    f = Delaunay(vertices[:, :2]).simplices
    if len(f) != 2*len(vertices) - sectors - 2 or len(np.unique(f)) != len(vertices):
        raise ValueError('incomplete triangulation')
    return vertices, f, np.arange(len(vertices)) < sectors


def construct(points, center, args):
    offsets = points - center
    r = np.linalg.norm(offsets, axis=1)
    shell = offsets[(r >= args.radius) & (r <= args.radius + args.width)]
    if len(shell) < args.sectors:
        raise ValueError('insufficient samples')
    _, singular, vt = np.linalg.svd(shell - shell.mean(0), full_matrices=False)
    if singular[1] <= 0 or singular[2] >= .1 * singular[1]:
        raise ValueError('nonplanar support')
    basis = vt.T.copy()
    basis[:, 0] = np.cross(basis[:, 1], basis[:, 2])
    local = shell @ basis
    if np.ptp(local[:, 2]) > args.max_span:
        raise ValueError('rim height span exceeds limit')
    v, f, fixed = make_disc(local, args.radius, args.width, args.step, args.sectors, args.max_gap)
    v[:, 2] = solve_heights(v, f, fixed, args.solver)
    return v @ basis.T + center, f, basis[:, 2], local[:, 2].mean()


def solve_heights(v, f, fixed, solver):
    data = [str(len(v)), str(len(f)), *(str(z) if ok else '?' for z, ok in zip(v[:, 2], fixed)),
            *map(str, f.ravel())]
    ans = subprocess.check_output([solver], input=' '.join(data).encode())
    z = np.fromstring(ans.decode(), sep=' ')
    if len(z) != len(v) or not np.isfinite(z).all() or not np.array_equal(v[fixed, 2], z[fixed]):
        raise RuntimeError('invalid patch solution')
    return z


def run(args):
    centers = np.loadtxt(args.centers, delimiter=',', skiprows=1, usecols=(1, 2, 3), ndmin=2)
    src, _ = igl.read_triangle_mesh(str(args.source))
    tree = cKDTree(src)
    args.out.mkdir(exist_ok=False)
    rows, meshes = [], {}
    for i, center in enumerate(centers):
        ids = tree.query_ball_point(center, args.radius + args.width)
        row = dict(region=i, center=center.tolist())
        rows.append(row)
        try:
            v, f, normal, height = construct(src[ids], center, args)
        except ValueError as exc:
            row['skipped'] = str(exc)
            continue
        meshes[i] = v, f, normal, height
        row.update(vertices=len(v), faces=len(f))
        with (args.out / f'inferred-{i}.obj').open('x') as out:
            out.write('# Inferred disc only; world mm; not a measured surface or closed solid\n')
            np.savetxt(out, v, fmt='v %.10f %.10f %.10f')
            np.savetxt(out, f + 1, fmt='f %d %d %d')
    # Freeze all outputs before opening the optional reference.
    if args.reference:
        target, _ = igl.read_triangle_mesh(str(args.reference))
        ref = cKDTree(target)
        for i, center in enumerate(centers):
            pts = target[ref.query_ball_point(center, args.core)]
            rows[i]['reference'] = len(pts)
            if i not in meshes or not len(pts):
                continue
            v, f, normal, height = meshes[i]
            flat = v - np.outer((v-center) @ normal - height, normal)
            for key, surface in [('plane', flat), ('disc', v)]:
                dist = np.sqrt(igl.point_mesh_squared_distance(pts, surface, f)[0])
                rows[i][key] = dict(within_003=int((dist <= .03).sum()),
                                    within_005=int((dist <= .05).sum()), p95=float(np.quantile(dist, .95)))
    with (args.out / 'report.json').open('x') as out:
        json.dump(dict(settings=vars(args), regions=rows), out, default=str, allow_nan=False, indent=2)
    print(len(meshes), 'inferred discs from', len(rows), 'regions')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('centers', 'source', 'solver', 'out'):
        parser.add_argument(key, type=Path)
    parser.add_argument('--reference', type=Path)
    parser.add_argument('--radius', type=float, required=True)
    parser.add_argument('--width', type=float, default=1.5)
    parser.add_argument('--sectors', type=int, default=24)
    parser.add_argument('--max-gap', type=int, default=0, help='maximum consecutive missing rim sectors to interpolate')
    parser.add_argument('--step', type=float, default=.15)
    parser.add_argument('--max-span', type=float, default=.5)
    parser.add_argument('--core', type=float, default=3.)
    args = parser.parse_args()
    if not 0 < args.core < args.radius:
        parser.error('test core must be inside disc')
    run(args)
