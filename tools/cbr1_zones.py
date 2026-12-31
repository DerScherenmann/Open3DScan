"""Compare paired CBR1 normal errors by reference position, never by outcome."""

import argparse
import csv
import math
from collections import defaultdict
from statistics import fmean


def zone(x, y):
    # Diagnostic bands of the solver window, not the physical glass edges.
    margin = min(x+8, 188-x, y+8, 158-y)
    return 'outside' if margin < 0 else 'edge' if margin < 10 else 'inner'


def load(stream, expected):
    data = {}
    counts = defaultdict(int)
    for r in csv.DictReader(stream):
        p, i, k = (int(r[key]) for key in ('pose', 'index', 'line'))
        values = tuple(float(r[key]) for key in ('x_mm', 'y_mm', 'depth_mm'))
        if (p < 1 or i < 0 or not 0 <= k < 7 or (p, i) in data
                or not all(map(math.isfinite, values))):
            raise ValueError(f'invalid observation {p}/{i}')
        counts[p] += 1
        data[p, i] = (k, *values)
    if (not data or len(data) != expected or max(counts) != len(counts)
            or any(i >= counts[p] for p, i in data)):
        raise ValueError('incomplete observation set')
    return data


def compare(base, candidate, expected):
    a, b = load(base, expected), load(candidate, expected)
    if a.keys() != b.keys():
        raise ValueError('unpaired observations')
    groups = defaultdict(list)
    for key, (line, x, y, error) in a.items():
        if line != b[key][0]:
            raise ValueError(f'line changed at {key}')
        groups[key[0], zone(x, y)].append((error, b[key][-1]))
    return groups


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base')
    parser.add_argument('candidate')
    parser.add_argument('--expected', required=True, type=int)
    args = parser.parse_args()
    with open(args.base, newline='') as src, open(args.candidate, newline='') as alt:
        data = compare(src, alt, args.expected)
    print('pose zone n mean_A rms_A max_abs_A mean_B rms_B max_abs_B (mm)')
    for p in [0, *sorted({key[0] for key in data})]:
        for band in ('inner', 'edge', 'outside'):
            pairs = [v for (i, z), g in data.items() if z == band and p in (0, i) for v in g]
            if pairs:
                stats = []
                for col in zip(*pairs):
                    stats.extend((fmean(col), math.sqrt(fmean(v*v for v in col)), max(map(abs, col))))
                print(p or 'all', band, len(pairs), *(f'{x:.6f}' for x in stats))
