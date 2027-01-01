"""Pose/laser matched CBR1 profile ranking, not a sensor noise calibration."""

import argparse
import csv
import math
from bisect import bisect_left, bisect_right
from collections import defaultdict
from itertools import groupby
from statistics import fmean


def stationary_fit(lines):
    """Constant and inverse sqrt contrast fits, in native camera codes."""
    samples = {1: [], 2: []}
    seen = set()
    for row in csv.reader(line for line in lines if line.startswith('TRACK,')):
        key = tuple(map(int, row[1:4]))
        if key in seen or int(row[5]) != int(row[6]) or not int(row[6]):
            raise ValueError(f'duplicate or incomplete track {key}')
        seen.add(key)
        contrast = float(row[8]) - float(row[9])
        sd = float(row[12])
        if not (0 < contrast < math.inf and 0 <= sd < math.inf):
            raise ValueError(f'invalid track {key}')
        samples[key[0]].append((1 / math.sqrt(contrast), sd))
    if not all(samples.values()):
        raise ValueError('missing stationary camera')
    return [(fmean(y for _, y in v), sum(x*y for x, y in v) / sum(x*x for x, _ in v))
            for v in samples.values()]


def transfer(model, profile, gradients):
    """Projected scales in mm, assuming independent cameras; not total sigma."""
    terms = []
    for (base, a), g, cam, limit in zip(model, gradients, ('rle', 'jpeg'), (1023, 255), strict=True):
        peak, bg = (float(profile[cam+'_'+k]) for k in ('peak', 'bg'))
        if not 0 <= bg < peak <= limit:
            return None
        terms.append((g * base, g * a / math.sqrt(peak - bg)))
    return tuple(math.hypot(*v) for v in zip(*terms))


def scaled_losses(comparison, held):
    """One multiplicative fit per predictor; held pose never sets scale."""
    train = [r for k, v in comparison.items() if k != held for r in v]
    losses = []
    for i in (1, 2):
        factor = sum(r[0]*r[i] for r in train) / sum(r[i]**2 for r in train)
        losses.append(fmean((r[0]-factor*r[i])**2 for r in comparison[held]))
    return losses


def quartiles(rows):
    """Mean square per equal-mass quartile. Spread tied scores uniformly."""
    n = len(rows)
    totals = [0.0] * 4
    start = 0
    for _, group in groupby(sorted(rows), key=lambda row: row[0]):
        squares = [error**2 for _, error in group]
        end = start + 4 * len(squares)
        for q in range(4):
            overlap = min(end, (q + 1) * n) - max(start, q * n)
            if overlap > 0:
                totals[q] += overlap * fmean(squares) / n
        start = end
    return totals


def indexed(rows):
    result = {}
    for r in rows:
        key = int(r['pose']), int(r['index'])
        if key in result:
            raise ValueError(f'duplicate {key}')
        result[key] = r
    return result


METRICS = ('combined', 'jpeg_contrast', 'jpeg_width', 'rle_contrast', 'rle_width', 'sensitivity')


def rank_profiles(zones, profiles, shifts, metric='combined', stationary=None):
    if metric not in METRICS:
        raise ValueError(f'unknown metric {metric}')
    z, p = indexed(zones), indexed(profiles)
    s = indexed(r for r in shifts if r['variant'] == 'extended')
    if not z or z.keys() != p.keys() or z.keys() != s.keys():
        raise ValueError('unpaired observations')
    comparison = defaultdict(list)
    groups, extra = defaultdict(list), defaultdict(list)
    for key, row in z.items():
        line = int(row['line'])
        if any(int(r[key]['line']) != line for r in (p, s)):
            raise ValueError(f'line mismatch {key}')
        g = float(row['dn0']), float(row['dn1'])
        norm = math.hypot(*g)
        e = float(row['depth_mm'])
        if not math.isfinite(norm) or not norm or not math.isfinite(e):
            raise ValueError(f'invalid geometry {key}')
        if any(float(s[key][k]) != 0 for k in ('du1', 'du2')):
            extra['reassigned'].append(e / norm)
            continue
        if stationary is not None:
            scales = transfer(stationary, p[key], g)
            if scales is None:
                extra['unknown'].append(e / norm)
            else:
                comparison[key[0]].append((abs(e), *scales))
            continue
        if metric == 'sensitivity':
            groups[key[0], line].append((norm, e / norm))
            continue
        if metric != 'combined':
            camera, feature = metric.split('_')
            scale = 255 if camera == 'jpeg' else 1023
            peak, bg = (float(p[key][camera+'_'+k]) for k in ('peak', 'bg'))
            score = ((peak - bg) / scale if feature == 'contrast'
                     else float(p[key][camera+'_width']))
            if 0 <= bg < peak <= scale and 0 < score < math.inf:
                groups[key[0], line].append((score, e / norm))
            else:
                extra['unknown'].append(e / norm)
            continue
        terms = []
        for camera, scale, gradient in zip(('rle', 'jpeg'), (1023, 255), g):
            peak, bg, width = (float(p[key][camera+'_'+k]) for k in ('peak', 'bg', 'width'))
            if 0 <= bg < peak <= scale and 0 < width < math.inf:
                terms.append(gradient * width * scale / (peak - bg))
        if len(terms) == 2:
            groups[key[0], line].append((math.hypot(*terms) / norm, e / norm))
        else:
            extra['unknown'].append(e / norm)
    if stationary is not None:
        if len(comparison) > 1:
            losses = {k: scaled_losses(comparison, k) for k in sorted(comparison)}
            count = sum(map(len, comparison.values()))
            print('scaled wins, pooled RMSE mm', sum(b < a for a, b in losses.values()),
                  *(math.sqrt(sum(len(comparison[k])*v[i] for k, v in losses.items())/count)
                    for i in (0, 1)))
        for pose in [*sorted(comparison), None]:
            rows = comparison[pose] if pose else [r for v in comparison.values() for r in v]
            print('transfer_mm', pose, len(rows),
                  *(math.sqrt(fmean(x*x for x in col)) for col in zip(*rows)),
                  *(math.sqrt(fmean((r[0]-r[i])**2 for r in rows)) for i in (1, 2)))
    return groups, extra


def predict_holdout(rows, holdout):
    """Predict absolute equivalent pixel error: line alone vs line + score.

    Rows: pose, laser, score, signed equivalent px. Balance training poses
    inside each line/bin. Equal scores always use the same midrank.
    """
    train = defaultdict(list)
    for pose, line, score, error in rows:
        if pose != holdout:
            train[line].append((pose, score, abs(error)))
    scores = {line: sorted(x for _, x, _ in group) for line, group in train.items()}

    def bucket(line, score):
        xs = scores[line]
        rank2 = bisect_left(xs, score) + bisect_right(xs, score)
        return min(3, 2 * rank2 // len(xs))

    model = {}
    for line, group in train.items():
        bins = defaultdict(lambda: defaultdict(list))
        for pose, score, error in group:
            bins[-1][pose].append(error)
            bins[bucket(line, score)][pose].append(error)
        model[line] = {q: fmean(map(fmean, poses.values())) for q, poses in bins.items()}
    result = []
    for pose, line, score, _ in rows:
        if pose != holdout:
            continue
        if line not in model:
            raise ValueError(f'no training data for laser {line}')
        baseline = model[line][-1]
        result.append((baseline, model[line].get(bucket(line, score), baseline)))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('zones', 'profiles', 'satellite'):
        parser.add_argument(name)
    parser.add_argument('--metric', choices=METRICS, default='combined')
    parser.add_argument('--holdout', action='store_true')
    parser.add_argument('--stationary', type=argparse.FileType('r'))
    args = parser.parse_args()
    with open(args.zones) as a, open(args.profiles) as b, open(args.satellite) as c:
        groups, extra = rank_profiles(csv.DictReader(a), csv.DictReader(b), csv.DictReader(c), args.metric,
                                      stationary_fit(args.stationary) if args.stationary else None)
    if args.stationary:
        print('outside comparison', {k: len(v) for k, v in extra.items()})
        raise SystemExit
    errors = [e for rows in groups.values() for _, e in rows]
    for label, values in extra.items():
        print(label, len(values), math.sqrt(fmean(e*e for e in values)))
        errors.extend(values)
    print('all n, rms_px', len(errors), math.sqrt(fmean(e*e for e in errors)))
    for pose in [None, *sorted({k[0] for k in groups})]:
        bins = [quartiles(v) for (i, _), v in groups.items() if pose is None or i == pose]
        print(pose or 'matched', len(bins), sum(q[3] > q[0] for q in bins),
              *(round(math.sqrt(fmean(col)), 6) for col in zip(*bins)))
    if args.holdout:
        rows = [(i, line, score, e) for (i, line), values in groups.items() for score, e in values]
        for pose in sorted({i for i, _ in groups}):
            predictions = predict_holdout(rows, pose)
            truth = [abs(e) for i, _, _, e in rows if i == pose]
            losses = [fmean((y - p)**2 for y, p in zip(truth, pred, strict=True))
                      for pred in zip(*predictions)]
            print('holdout_mse_px2', pose, len(truth), *losses)
