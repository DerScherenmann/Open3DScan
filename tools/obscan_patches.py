"""Spatial response of CrealityScan marker removal on a shared coordinate frame.

Usage: python tools/obscan_patches.py Zero.ply Keep.ply Remove30.ply Keep30.ply UltraSame.ply report.csv
Requires libigl, numpy and scipy. No registration. Vertices, not area samples.
Reported locations are candidates, not independently identified physical markers.
"""
import argparse
import csv
from pathlib import Path

import igl
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree


def changed(q, v, f, threshold):
    if not len(f) or f.min() < 0 or f.max() >= len(v) or threshold <= 0:
        raise ValueError('invalid target mesh or threshold')
    # The nearest vertex bounds the surface distance from above.
    candidates = cKDTree(v).query(q)[0] > threshold
    if candidates.any():
        d2 = igl.point_mesh_squared_distance(q[candidates], v, f)[0].ravel()
        if not np.isfinite(d2).all():
            raise ValueError('invalid distance')
        candidates[candidates] = d2 > threshold ** 2
    return candidates


def patches(points, repeat, control, radius, minimum):
    if not len(points):
        return []
    tree = cKDTree(points)
    if tree.count_neighbors(tree, radius) > 20_000_000:
        raise ValueError('too many neighbors: check units and input alignment')
    edges = tree.query_pairs(radius, output_type='ndarray')
    graph = coo_matrix((np.ones(len(edges), bool), edges.T), shape=(len(points),) * 2)
    _, labels = connected_components(graph, directed=False)
    counts = np.bincount(labels)
    match = cKDTree(repeat).query(points)[0] <= radius
    background = cKDTree(control).query(points)[0] <= radius
    rows = []
    for i in np.argsort(-counts, kind='stable'):
        if counts[i] < minimum:
            break
        mask = labels == i
        p = points[mask]
        center = p.mean(0)
        offsets = p - center
        normal = np.linalg.eigh(offsets.T @ offsets)[1][:, 0]
        rows.append(dict(n=len(p), x_mm=center[0], y_mm=center[1], z_mm=center[2],
                         radius_p95_mm=np.quantile(np.linalg.norm(offsets, axis=1), .95),
                         plane_p95_mm=np.quantile(abs(offsets @ normal), .95),
                         repeat_hits=int(match[mask].sum()), control_hits=int(background[mask].sum())))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('on0', 'off0', 'on30', 'off30', 'on30_again', 'output'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    groups = []
    for source, target in [(args.on0, args.off0), (args.on30, args.off30),
                           (args.on30, args.on30_again)]:
        q, _ = igl.read_triangle_mesh(str(source))
        v, f = igl.read_triangle_mesh(str(target))
        group = q[changed(q, v, f, .03)]
        print(source.name, target.name, len(group), '/', len(q))
        groups.append(group)
    rows = patches(*groups, radius=.6, minimum=50)
    if not rows:
        raise ValueError('no qualifying clusters')
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
