"""Offline post-fit check of T163 proposals against frozen original measurements."""
import argparse
import csv
import itertools
import json
import math
from collections import Counter, defaultdict

from cbr1_assignment import propose


def witnesses(own, point, centers, originals, radius, baseline):
    """One nearest hit per other camera; require all three pairwise checks."""
    hits = {}
    for slot, cloud in originals.items():
        if slot == own or math.dist(centers[own], centers[slot]) < baseline:
            continue
        hit = min(cloud, key=lambda p: math.dist(point, p), default=None)
        if hit is not None and math.dist(point, hit) <= radius:
            hits[slot] = hit
    for a, b in itertools.combinations(sorted(hits), 2):
        if (math.dist(centers[a], centers[b]) >= baseline
                and math.dist(hits[a], hits[b]) <= radius):
            return a, b
    return None


def key(row):
    return tuple(int(row[k]) for k in ('pose', 'row', 'u_bits', 'chosen'))


def evaluate(views, positions, radius, baseline):
    if not all(math.isfinite(x) and x > 0 for x in (radius, baseline)):
        raise ValueError('positive finite distances required')
    groups = defaultdict(list)
    expected = set()
    for row in views:
        k, line = key(row), int(row['line'])
        groups[k].append(row)
        if line == k[-1] or math.isfinite(float(row['rms10_px'])):
            expected.add((k, line))
    centers, xyz = {}, {}
    originals = defaultdict(list)
    for row in positions:
        k, line = key(row), int(row['line'])
        slot = k[0]
        center = tuple(float(row[c]) for c in ('cx', 'cy', 'cz'))
        point = tuple(float(row[c]) for c in 'xyz')
        if (not all(map(math.isfinite, center + point)) or
                centers.setdefault(slot, center) != center or (k, line) not in expected):
            raise ValueError(f'invalid or mismatched XYZ: {k}, {line}')
        expected.remove((k, line))
        xyz[k, line] = point
        if line == k[-1]:
            originals[slot].append(point)
    if expected or not groups:
        raise ValueError('incomplete XYZ or empty replay')

    decisions = []
    for k, group in groups.items():
        candidate = propose(group)
        if candidate is not None:
            support = witnesses(k[0], xyz[k, candidate], centers, originals, radius, baseline)
            decisions.append((k, candidate, support))

    # Only now read nominal plate residuals. Unknown heights are not successes.
    counts = Counter()
    errors = []
    for k, candidate, support in decisions:
        rows = {int(r['line']): r for r in groups[k]}
        old = float(rows[k[-1]]['error'])
        new = float(rows[candidate]['joint10_mm'])
        for line, value in ((k[-1], old), (candidate, new)):
            if math.isfinite(value) and xyz[k, line][2] != value:
                raise ValueError(f'mismatched residual: {k}, {line}')
        category = ('unknown' if not all(map(math.isfinite, (old, new))) else
                    'gross' if abs(old) > 10 else 'control')
        counts[('supported_' if support else 'open_') + category] += 1
        if support and category != 'unknown':
            errors.append((old, new))
    return dict(originals=len(groups), proposals=len(decisions), counts=counts,
                paired=len(errors), sum_squared_mm2=[math.fsum(e[i]**2 for e in errors)
                                                     for i in (0, 1)],
                radius_mm=radius, baseline_mm=baseline,
                decisions=[(*k, line, *(pair or (None, None))) for k, line, pair in decisions])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('views_csv')
    parser.add_argument('xyz_csv')
    parser.add_argument('--radius', type=float, default=10)
    parser.add_argument('--baseline', type=float, default=20)
    parser.add_argument('--decisions', help='new CSV with original IDs and witness poses')
    args = parser.parse_args()
    with open(args.views_csv, newline='') as v, open(args.xyz_csv, newline='') as p:
        report = evaluate(csv.DictReader(v), csv.DictReader(p), args.radius, args.baseline)
    decisions = report.pop('decisions')
    if args.decisions:
        with open(args.decisions, 'x', newline='') as out:
            writer = csv.writer(out)
            writer.writerow(('pose', 'row', 'u_bits', 'chosen', 'candidate', 'view_a', 'view_b'))
            writer.writerows(decisions)
    print(json.dumps(report, allow_nan=False))
