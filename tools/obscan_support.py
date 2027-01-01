"""Read-only transfer test of cache scalar hypotheses. No RAW or pose assumptions.

python tools/obscan_support.py model.ply reference.db [other/result/model.ply ...]
Each additional model is paired with its own session's resources.obscan.
The fourth cache scalar is the target, not an input. No rejection of individual
samples based on their distance, normals, or quality. Check d1_p95_mm before
interpreting results: unregistered models cannot establish correspondence.
"""
import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial import cKDTree
from obscan_model import read_model
from obscan_mesh import load_cache


def features(points, vertices):
    if len(points) < 32 or not np.isfinite(points).all() or not np.isfinite(vertices).all():
        raise ValueError('need 32 finite model points and finite queries')
    tree = cKDTree(points[:, :3])
    rows = []
    for start in range(0, len(vertices), 4096):
        v = vertices[start:start+4096].astype(float)
        distances, idx = tree.query(v, k=32, workers=4)
        p = points[idx]
        # Signed distance from the query to each neighbor's own tangent plane.
        residual = ((p[:, :, :3]-v[:, None, :])*p[:, :, 3:]).sum(axis=2)
        stats = np.c_[distances[:, -1], residual.std(axis=1)]
        rows.append(np.c_[-np.log2(stats.clip(1e-6)), distances[:, 0]])
    return np.vstack(rows)


def design(x):
    one = np.ones(len(x))
    return {'constant': one[:, None], 'density': np.c_[one, x[:, 0]],
            'spread': np.c_[one, x[:, 1]], 'both': np.c_[one, x[:, :2]]}


def train(x, y):
    result = {}
    for name, a in design(x).items():
        beta, _, rank, _ = np.linalg.lstsq(a, y, rcond=None)
        if rank != a.shape[1]:
            raise ValueError('rank deficient training set')
        result[name] = beta.tolist()
    return result


def score(models, x, y):
    rows = {}
    for name, a in design(x).items():
        pred = a @ models[name]
        error = np.abs(pred-y)
        # Diagnostic only: this is before face averaging, diffusion and cuts.
        rows[name] = dict(mae=error.mean(), p95=np.quantile(error, .95),
                          bias=(pred-y).mean(), low_missed=int(((y < .3) & (pred >= .3)).sum()),
                          false_low=int(((y >= .3) & (pred < .3)).sum()))
    return rows


def sample(model, cache):
    with model.open('rb') as stream:
        pts, _ = read_model(stream)
    v, _, q = load_cache(cache)
    ids = np.random.default_rng(73).choice(len(v), min(len(v), 50000), replace=False)
    if not np.isfinite(q[ids]).all():
        raise ValueError('invalid target')
    return features(pts, v[ids]), q[ids].astype(float), v[ids, 0]


def report(label, models, x, y):
    return dict(session=label, n=len(y), d1_p95_mm=np.quantile(x[:, 2], .95),
                low=int((y < .3).sum()), metrics=score(models, x, y))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('cache', type=Path)
    parser.add_argument('others', type=Path, nargs='*')
    args = parser.parse_args()
    x, y, axis = sample(args.model, args.cache)
    test = axis > np.median(axis)
    models = train(x[~test], y[~test])
    rows = [report('right_half', models, x[test], y[test])]
    for path in args.others:
        session = path.parents[1]
        label = f'{session.parent.name}/{session.name}'
        try:
            if path.samefile(args.model):
                raise ValueError('training model')
            x, y, _ = sample(path, session/'resources.obscan')
            rows.append(report(label, models, x, y))
        except (ValueError, OSError, sqlite3.Error) as err:
            rows.append(dict(session=label, error=str(err)))
    print(json.dumps(dict(cache=args.cache.name, coefficients=models, rows=rows), allow_nan=False))
