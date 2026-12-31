"""Conditional test only: use export topology and rim, withhold interior heights."""
import argparse
import json
from pathlib import Path
import subprocess

import igl
import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from obscan_credibility import predict


def evaluate(db, export, solver):
    xyz, _, _ = predict(db, 'target/release/examples/credibility', .3, 5, .001)
    p, g = igl.read_triangle_mesh(str(export))
    bad = cKDTree(xyz).query(p)[0] > .001
    sub = g[bad[g].any(axis=1)]
    ids, inv = np.unique(sub.ravel(), return_inverse=True)
    faces = inv.reshape(-1, 3)
    mask = bad[ids]
    graph = igl.adjacency_matrix(faces).tocsr()
    count, labels = connected_components(graph[mask][:, mask], directed=False)
    group = np.full(len(ids), -1)
    group[mask] = labels
    rows = []
    errors = []
    for i, size in enumerate(np.bincount(labels)):
        if size <= 100:
            continue
        selected = faces[(group[faces] == i).any(axis=1)]
        local, indices = np.unique(selected.ravel(), return_inverse=True)
        active = mask[local]
        points = p[ids[local]]
        rim = points[~active]
        if len(rim) < 3 or np.linalg.matrix_rank(rim - rim.mean(0)) < 2:
            continue
        normal = np.linalg.eigh(np.cov(rim.T))[1][:, 0]
        z = (points - rim.mean(0)) @ normal
        stream = ' '.join('?' if a else str(h) for a, h in zip(active, z))
        data = f'{len(z)} {len(selected)} {stream} ' + ' '.join(map(str, indices.ravel()))
        result = subprocess.check_output([solver], input=data.encode())
        fit = np.fromstring(result.decode(), sep=' ')
        if not np.array_equal(fit[~active], z[~active]):
            raise ValueError('rim changed')
        pair = np.abs(np.column_stack((z[active], z[active] - fit[active])))
        errors.append(pair)
        rows.append(dict(group=i, n=int(size), rim=len(rim), p95=np.quantile(pair, .95, axis=0).tolist()))
    out = dict(changed=int(bad.sum()), components=int(count), groups=rows, columns=['plane', 'harmonic'])
    if errors:
        all_errors = np.vstack(errors)
        out.update(scored=len(all_errors), median=np.median(all_errors, axis=0).tolist(),
                   p95=np.quantile(all_errors, .95, axis=0).tolist(),
                   within_003=(all_errors <= .03).sum(axis=0).tolist())
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('db', 'export', 'solver'):
        parser.add_argument(key, type=Path)
    print(json.dumps(evaluate(**vars(parser.parse_args())), allow_nan=False))
