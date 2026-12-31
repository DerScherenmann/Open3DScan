"""Descriptive cross-pose agreement of CBR1 errors, not independent validation."""

import argparse
import csv
import math
from collections import defaultdict
from statistics import fmean

from cbr1_profile_risk import indexed


def observations(stereo, windows):
    errors = indexed(stereo)
    jpeg = indexed(r for r in windows if r['camera'] == 'jpeg')
    if not errors or errors.keys() != jpeg.keys():
        raise ValueError('unpaired observations')
    rows = []
    for key, r in errors.items():
        w = jpeg[key]
        line = int(r['line'])
        u, v = float(w['u']), float(w['v'])
        z, e = float(r['raw_z_mm']), float(r['depth_mm'])
        if not (line == int(w['line']) and 0 <= line < 7 and 0 <= u < 1920
                and 0 <= v < 1200 and 0 < z < math.inf and math.isfinite(e)):
            raise ValueError(f'invalid observation {key}')
        rows.append((key[0], line, u, v, z, e))
    return rows


def blocked(rows, size, gap):
    """Predict signed residuals along one laser; never use the test band or its halo."""
    if size <= 0 or gap < 0:
        raise ValueError('invalid band or halo')
    groups = defaultdict(list)
    bands = defaultdict(list)
    result = [None] * len(rows)
    for i, (p, k, _, v, _, e) in enumerate(rows):
        groups[p, k].append((v, e))
        bands[p, k, int(v // size)*size].append((i, v, e))
    for (p, k, start), test in bands.items():
        lo, hi = start-gap, start+size+gap
        train = [(v, e) for v, e in groups[p, k] if v < lo or v >= hi]
        left = [(v, e) for v, e in train if lo-size <= v < lo]
        right = [(v, e) for v, e in train if hi <= v < hi+size]
        if not left or not right:
            for i, _, e in test:
                result[i] = p, k, e, None, None, None
            continue
        x, y = map(fmean, zip(*train))
        slope = sum((v-x)*(e-y) for v, e in train) / sum((v-x)**2 for v, _ in train)
        a, b = map(fmean, zip(*left))
        c, d = map(fmean, zip(*right))
        for i, v, e in test:
            result[i] = p, k, e, y, y+slope*(v-x), b+(d-b)*(v-a)/(c-a)
    return result


def same_row(rows):
    groups = defaultdict(lambda: defaultdict(list))
    for p, k, _, v, _, e in rows:
        groups[p, v][k].append(e)
    for p, k, _, v, _, e in rows:
        others = [fmean(es) for line, es in groups[p, v].items() if line != k]
        yield p, e, fmean(others) if len(others) >= 2 else None


def report_blocks(rows, size, gap):
    peers = defaultdict(list)
    for p, e, prediction in same_row(rows):
        if prediction is not None:
            peers[p].append((e, e-prediction))
    print('same_row pose supported raw_mm other_lasers_mm')
    for p, values in sorted(peers.items()):
        print('same_row', p, len(values),
              *(f'{math.sqrt(fmean(e*e for e in col)):.7f}' for col in zip(*values)))
    poses = defaultdict(list)
    for p, _, e, mean, trend, local in blocked(rows, size, gap):
        poses[p].append(None if mean is None else (e, e-mean, e-trend, e-local))
    print('band halo pose total supported raw_mm mean_mm trend_mm local_mm')
    for p in [*sorted(poses), None]:
        group = poses[p] if p is not None else [x for g in poses.values() for x in g]
        valid = [x for x in group if x is not None]
        print(size, gap, p, len(group), len(valid),
              *(f'{math.sqrt(fmean(e*e for e in col)):.7f}' for col in zip(*valid)))


def compare(rows):
    cells = defaultdict(lambda: defaultdict(list))
    for pose, cell, error in rows:
        cells[cell][pose].append(error)
    result = {}
    for cell, groups in cells.items():
        means = {p: fmean(v) for p, v in groups.items()}
        result[cell] = []
        for p, actual in sorted(means.items()):
            other = [v for k, v in means.items() if k != p]
            result[cell].append((p, actual, fmean(other) if len(other) >= 2 else None))
    return result


def report(rows, name, key):
    cells = compare((p, key(line, u, v, z), e) for p, line, u, v, z, e in rows)
    pairs = [(a, b) for group in cells.values() for _, a, b in group if b is not None]
    total = sum(map(len, cells.values()))
    if not pairs:
        print(name, total, 0, 'unavailable')
        return
    same = sum(a * b > 0 for a, b in pairs)
    rms = math.sqrt(fmean(a*a for a, _ in pairs))
    delta = math.sqrt(fmean((a-b)**2 for a, b in pairs))
    print(name, total, len(pairs), same, f'{rms:.6f}', f'{delta:.6f}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stereo')
    parser.add_argument('windows')
    parser.add_argument('--expected', required=True, type=int)
    parser.add_argument('--blocked', nargs=2, type=int, metavar=('ROWS', 'HALO'))
    args = parser.parse_args()
    with open(args.stereo, newline='') as a, open(args.windows, newline='') as b:
        data = observations(csv.DictReader(a), csv.DictReader(b))
    if len(data) != args.expected:
        parser.error('unexpected observation count')
    if args.blocked:
        report_blocks(data, *args.blocked)
        raise SystemExit
    print('model pose_cells supported same_sign rms_mm difference_rms_mm')
    report(data, 'line', lambda k, u, v, z: k)
    report(data, 'depth', lambda k, u, v, z: int(z/50))
    report(data, 'field', lambda k, u, v, z: (int(u/160), int(v/120)))
    report(data, 'line_row', lambda k, u, v, z: (k, int(v/120)))
    report(data, 'line_field', lambda k, u, v, z: (k, int(u/160), int(v/120)))
    report(data, 'line_field_depth', lambda k, u, v, z: (k, int(u/160), int(v/120), int(z/50)))
