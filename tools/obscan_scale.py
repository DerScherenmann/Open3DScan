"""Read-only diagnostic of relative triangle scale, not octree labels or RAW.

Use a known pitch when available. Otherwise the span's 20th percentile
provides only a within-mesh reference length, not an estimated scanner setting.
The cache score is a separate control, never used to build point features.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.stats import rankdata
from obscan_mesh import load_cache
from obscan_model import read_model
from obscan_support import features


def auc(fine, values):
    n = int(fine.sum())
    m = len(fine) - n
    if not n or not m:
        return None
    ranks = rankdata(values, method='average')
    return float((ranks[fine].sum() - n*(n+1)/2) / (n*m))


def scale_report(span, x, quality, pitch=None, factor=1.5):
    if (not len(span) or len(span) != len(x) or len(span) != len(quality)
            or not all(np.isfinite(a).all() for a in (span, x, quality))
            or np.any(span < 0)):
        raise ValueError('invalid sample')
    h = np.quantile(span, .2) if pitch is None else pitch
    if not np.isfinite(h) or h <= 0 or not np.isfinite(factor) or factor <= 0:
        raise ValueError('invalid reference length')
    fine = span < factor*h
    # Reverse distances so higher values always predict finer sampling.
    fields = dict(density=x[:, 0], spread=x[:, 1], nearest=-x[:, 2],
                  cache_control=quality)
    return dict(reference_mm=float(h), supplied=pitch is not None, factor=factor,
                n=len(span), fine=int(fine.sum()), zero_span=int((span == 0).sum()),
                auc={name: auc(fine, a) for name, a in fields.items()})


def cutoff(y, values):
    """Maximize balanced accuracy at complete tie groups, larger score = fine."""
    n = int(y.sum())
    m = len(y) - n
    if not n or not m or y.shape != values.shape or not np.isfinite(values).all():
        raise ValueError('need finite scores for both classes')
    order = np.argsort(values)[::-1]
    scores = values[order]
    last = np.flatnonzero(np.r_[scores[:-1] != scores[1:], True])
    gain = np.cumsum(y[order])*m - np.cumsum(~y[order])*n
    return float(scores[last[np.argmax(gain[last])]])


def classify(y, values, threshold):
    if y.shape != values.shape or not np.isfinite(values).all() or not np.isfinite(threshold):
        raise ValueError('invalid evaluation scores')
    pred = values >= threshold
    tp, tn = int((pred & y).sum()), int((~pred & ~y).sum())
    fp, fn = int((pred & ~y).sum()), int((~pred & y).sum())
    balanced = (tp/(tp+fn) + tn/(tn+fp))/2 if (tp+fn) and (tn+fp) else None
    return dict(tp=tp, tn=tn, fp=fp, fn=fn, balanced=balanced)


def sample(model, cache):
    with model.open('rb') as stream:
        pts, _ = read_model(stream)
    v, f, q = load_cache(cache)
    ids = np.random.default_rng(83).choice(len(f), min(len(f), 50000), replace=False)
    t = f[ids]
    if not len(t) or t.max() >= len(v) or t.min() < 0:
        raise ValueError('invalid triangle indices')
    triangles = v[t].astype(float)
    quality = q[t].mean(axis=1, dtype=float)
    span = np.ptp(triangles, axis=1).max(axis=1)
    centers = triangles.mean(axis=1)
    return span, features(pts, centers), quality, centers[:, 0]


def relative_support(x):
    """Center the log product of density and plane agreement per sample."""
    combined = x[:, 0] + x[:, 1]
    return combined - np.median(combined)


def transfer(model, cache, pitch, thresholds=None):
    span, x, quality, position = sample(model, cache)
    report = scale_report(span, x, quality, pitch)
    y = span < report['factor']*report['reference_mm']
    fields = dict(density=x[:, 0], spread=x[:, 1], nearest=-x[:, 2], cache_control=quality,
                  relative=relative_support(x))
    train = np.zeros(len(y), bool)
    if thresholds is None:
        train = position < np.median(position)
        thresholds = {k: cutoff(y[train], v[train]) for k, v in fields.items()}
    return dict(project=model.parents[2].name, session=model.parents[1].name,
                cache=cache.name, training=int(train.sum()), thresholds=thresholds,
                reference_mm=report['reference_mm'], supplied=report['supplied'],
                scores={k: classify(y[~train], v[~train], thresholds[k])
                        for k, v in fields.items()})


def measure(model, cache, pitch=None):
    span, x, quality, _ = sample(model, cache)
    return dict(project=model.parents[2].name, session=model.parents[1].name,
                cache=cache.name, d1_p95_mm=float(np.quantile(x[:, 2], .95)),
                trials=[scale_report(span, x, quality, pitch, factor)
                        for factor in (1.25, 1.5, 1.75)])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('cache', type=Path)
    parser.add_argument('--pitch', type=float)
    parser.add_argument('--train', action='store_true', help='fit on left half, score right')
    parser.add_argument('--apply', type=Path, help='reuse JSON thresholds from --train')
    args = parser.parse_args()
    if args.train and args.apply:
        parser.error('choose --train or --apply')
    if args.train or args.apply:
        fixed = json.loads(args.apply.read_text())['thresholds'] if args.apply else None
        result = transfer(args.model, args.cache, args.pitch, fixed)
    else:
        result = measure(args.model, args.cache, args.pitch)
    print(json.dumps(result, allow_nan=False))
