"""Relative six-axis marker refit on fixed revisit pairs. Not ground truth."""

import argparse
from pathlib import Path

import numpy as np
import p3_pattern as p3
from scipy.spatial.distance import cdist
from wave_duplicates import matched_lags
from wave_transfer import capture


def fit(a, b):
    x, y = a.mean(0), b.mean(0)
    u, s, vt = np.linalg.svd((a-x).T @ (b-y))
    if s[1] < 1e-6:
        return None
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    r = u @ vt
    return r, y-x @ r


def refit(a, b):
    if min(len(a), len(b)) < 8:
        return None
    d = cdist(a, b)
    # Reject ambiguous candidates in either direction under the original pose.
    i, j = np.nonzero((d < 1.) & ((d < 1.).sum(1)[:, None] == 1)
                      & ((d < 1.).sum(0) == 1))
    if len(i) < 8:
        return None
    train = np.arange(len(i)) % 3 != 0
    model = fit(a[i[train]], b[j[train]])
    if model is None:
        return None
    r, t = model
    x, y = a[i[~train]], b[j[~train]]
    errors = [np.linalg.norm(z-y, axis=1) for z in (x, x @ r+t)]
    return r, t, np.column_stack(errors)


def compare(markers, frame, xyz, normal, anchor, other):
    keys = frame[anchor]*len(markers)+frame[other]
    order = np.argsort(keys)
    checks, heights, shifts = [], [], []
    for batch in np.split(order, np.flatnonzero(np.diff(keys[order]))+1):
        if not len(batch):
            continue
        i, j = anchor[batch], other[batch]
        result = refit(markers[frame[j[0]]], markers[frame[i[0]]])
        if result is None:
            continue
        r, t, errors = result
        checks.append(errors)
        before, after = xyz[j], xyz[j] @ r+t
        heights.append(np.column_stack([(z-xyz[i]) @ normal for z in (before, after)]))
        delta = after-before
        shifts.append(np.linalg.norm(delta-np.outer(delta @ normal, normal), axis=1))
    if not checks:
        print('no supported pairs')
        return
    print('directed frame pairs', len(checks), 'tangential shift P95 um',
          np.percentile(np.concatenate(shifts)*1000, 95))
    for name, rows in [('marker', checks), ('height', heights)]:
        x = np.concatenate(rows)*1000
        print(name, len(x), 'RMS before/after', np.sqrt(np.mean(x*x, axis=0)),
              'absolute P95', np.percentile(abs(x), 95, axis=0))


def measure(root, meta):
    markers = []
    tag, frame, h, uv, groups, view = capture(root, meta, world_markers=markers)
    plane = meta['plane']
    normal = np.asarray(plane['oriented_normal'])
    xyz = uv @ np.array([plane['u'], plane['v']]) + np.outer(h, normal) + plane['center_mm']
    a, b, c = matched_lags(frame, uv, groups['line'], view).T
    tight = abs(np.linalg.norm(uv[a]-uv[b], axis=1)-np.linalg.norm(uv[a]-uv[c], axis=1)) < .002
    for label, other in [('short', b), ('long', c)]:
        print(tag, label)
        compare(markers, frame, xyz, normal, a[tight], other[tight])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    for case in p3.cases(root):
        measure(root, case)
