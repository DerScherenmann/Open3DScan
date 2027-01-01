"""CBR1 distance and signed horizontal sensitivity audit, not a sensor calibration."""

import argparse
import csv
import math
from collections import defaultdict
from statistics import fmean, median

from cbr1_profile_risk import indexed


def observations(stereo, zones):
    s, z = indexed(stereo), indexed(zones)
    if not s or s.keys() != z.keys():
        raise ValueError('unpaired observations')
    rows = []
    for key, r in s.items():
        p, i = key
        q = z[key]
        k, depth, error = int(r['line']), float(r['raw_z_mm']), float(r['depth_mm'])
        a, b = float(q['dn0']), float(q['dn1'])
        if not (p > 0 and i >= 0 and 0 <= k < 7 and k == int(q['line'])
                and math.isfinite(error) and error == float(q['depth_mm'])
                and 0 < depth < math.inf and 0 < math.hypot(a, b) < math.inf):
            raise ValueError(f'invalid or mismatched geometry {key}')
        rows.append((p, k, depth, a, b, error))
    return rows


def metrics(row):
    _, _, _, a, b, error = row
    return error, error/math.hypot(a, b), a+b, a-b


class NoOverlap(ValueError):
    pass


def matched(rows, first, second, width):
    """Shared mass is the smaller cell count. Keep all values within each cell."""
    if first == second or width <= 0:
        raise ValueError('distinct poses and positive width required')
    depths = defaultdict(list)
    for p, line, depth, *_ in rows:
        depths[p, line].append(depth)
    if not {first, second} <= {p for p, _ in depths}:
        raise ValueError('missing pose')
    bounds = {key: (min(v), max(v)) for key, v in depths.items()}
    groups = [defaultdict(list), defaultdict(list)]
    for row in rows:
        p, line, depth = row[:3]
        other = second if p == first else first
        lo, hi = bounds.get((other, line), (math.inf, -math.inf))
        if p in (first, second) and lo <= depth <= hi:
            groups[int(p == second)][line, math.floor(depth/width)].append(metrics(row))
    keys = sorted(groups[0].keys() & groups[1].keys())
    weights = {k: min(len(g[k]) for g in groups) for k in keys}
    mass = sum(weights.values())
    if not mass:
        raise NoOverlap('no common laser/depth cells')
    stats = []
    for g in groups:
        stats.append([math.sqrt(math.fsum(weights[k]*fmean(r[i]**2 for r in g[k])
                                          for k in keys)/mass) for i in range(4)])
    return mass, [sum(len(g[k]) for k in keys) for g in groups], stats


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stereo')
    parser.add_argument('zones')
    parser.add_argument('--expected', required=True, type=int)
    parser.add_argument('--poses', type=int, nargs=2, default=(5, 6))
    args = parser.parse_args()
    with open(args.stereo) as s, open(args.zones) as z:
        data = observations(csv.DictReader(s), csv.DictReader(z))
    if len(data) != args.expected:
        parser.error('unexpected count')
    print('pose n median_z_mm median_gain_mm_px rms_mm equiv_px common_mm_px opposed_mm_px')
    for p in sorted({r[0] for r in data}):
        subset = [r for r in data if r[0] == p]
        print(p, len(subset), round(median(r[2] for r in subset), 3),
              round(median(math.hypot(r[3], r[4]) for r in subset), 6),
              *(round(math.sqrt(fmean(x*x for x in col)), 6)
                for col in zip(*map(metrics, subset))))
    print('bin_mm mass pose supported rms_mm equiv_px common_mm_px opposed_mm_px')
    for width in (1, 2, 5, 10):
        try:
            mass, counts, stats = matched(data, *args.poses, width)
        except NoOverlap:
            print(width, *args.poses, 'no common laser/depth cells')
            continue
        for p, count, values in zip(args.poses, counts, stats):
            print(width, mass, p, count, *(round(x, 6) for x in values))
