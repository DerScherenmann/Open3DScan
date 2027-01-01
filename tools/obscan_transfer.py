"""Spatial holdout for the fourth cache scalar, not a reconstruction from RAW."""
import argparse
import json
from pathlib import Path

import igl
import numpy as np
from obscan_mesh import load_cache


def sample_field(points, vertices, faces, field):
    vertices = vertices.astype(float, copy=False)
    d2, ids, foot = igl.point_mesh_squared_distance(
        points.astype(float, copy=False), vertices, faces.astype(np.int64, copy=False))
    a, b, c = vertices[faces[ids]].transpose(1, 0, 2)
    weights = igl.barycentric_coordinates(foot, a, b, c)
    valid = np.isfinite(weights).all(1) & (weights.min(1) >= -1e-6) & (weights.max(1) <= 1+1e-6)
    values = (field[faces[ids]] * weights).sum(1)
    values[~valid] = np.nan
    return np.sqrt(d2), values


def compare(x, y, d, test, limit):
    valid = np.isfinite(x) & np.isfinite(y) & (d >= 0) & (d <= limit)
    middle = (x >= .2) & (x < .7)
    train = valid & ~test & middle
    if not train.any() or np.ptp(x[train]) == 0:
        raise ValueError('insufficient training range')
    slope, offset = np.polyfit(x[train], y[train], 1)
    rows = []
    for label, band in [('middle', middle), ('high', x >= .7), ('low', x < .2)]:
        mask = valid & test & band
        row = dict(band=label, n=int(mask.sum()), total=int((test & band).sum()))
        if mask.any():
            delta = y[mask] - x[mask]
            error = y[mask] - (slope*x[mask] + offset)
            row.update(delta_p10_p50_p90=np.quantile(delta, [.1,.5,.9]).tolist(),
                       identity_mae=float(np.abs(delta).mean()), fit_mae=float(np.abs(error).mean()))
        rows.append(row)
    return dict(sample=len(x), eligible=int(valid.sum()), training=int(train.sum()),
                slope=float(slope), offset=float(offset), limit_mm=limit, test=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('target', type=Path)
    args = parser.parse_args()
    v, _, s = load_cache(args.source)
    sample = np.random.default_rng(42).choice(len(v), min(len(v), 100000), replace=False)
    points = v[sample]
    dist, values = sample_field(points, *load_cache(args.target))
    split = points[:, 0] >= np.median(points[:, 0])
    print(json.dumps([dict(test_half=side, **compare(s[sample].astype(float), values, dist, mask, h))
                      for side, mask in [('right', split), ('left', ~split)]
                      for h in (.005, .02, .05)], allow_nan=False))
