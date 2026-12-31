"""Partition squared board-normal errors from SCAN_CBR1_STEREO_CSV.

Descriptive only: these are not independent uncertainty components. No points
are removed or adjusted. Supply the expected count to catch truncated tails.
"""

import argparse
import csv
import math
from collections import defaultdict
from statistics import fmean

FIELDS = ('raw_mm', 'offset_mm', 'depth_mm')


def load(stream):
    rows = []
    seen = defaultdict(set)
    reader = csv.DictReader(stream)
    for r in reader:
        p, i, line = (int(r[key]) for key in ('pose', 'index', 'line'))
        values = tuple(float(r[k]) for k in FIELDS)
        if p < 1 or i < 0 or i in seen[p] or not 0 <= line < 7 or not all(map(math.isfinite, values)):
            raise ValueError(f'invalid or duplicate observation on CSV line {reader.line_num}')
        seen[p].add(i)
        rows.append((p, line, values))
    if not rows or max(seen) != len(seen) or any(max(ids) != len(ids)-1 for ids in seen.values()):
        raise ValueError('missing pose or observation')
    return rows


def components(rows):
    poses, lines = defaultdict(list), defaultdict(list)
    for p, line, value in rows:
        poses[p].append(value)
        lines[p, line].append(value)
    pm = {p: fmean(v) for p, v in poses.items()}
    lm = {key: fmean(v) for key, v in lines.items()}
    pose = fmean(pm[p]**2 for p, _, _ in rows)
    line = fmean((lm[p, k]-pm[p])**2 for p, k, _ in rows)
    within = fmean((x-lm[p, k])**2 for p, k, x in rows)
    total = fmean(x*x for _, _, x in rows)
    if not math.isclose(pose + line + within, total, rel_tol=1e-12):
        raise ArithmeticError('inconsistent sum of squares')
    return {
        'pose_ms': pose, 'line_ms': line, 'within_ms': within,
        'rms': math.sqrt(total), 'max_abs': max(abs(x) for _, _, x in rows),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file')
    parser.add_argument('--expected', type=int, required=True)
    args = parser.parse_args()
    with open(args.csv_file, newline='', encoding='utf-8') as src:
        data = load(src)
    if len(data) != args.expected:
        parser.error(f'found {len(data)} observations; expected {args.expected}')
    print('pose n model rms_mm max_abs_mm pose_ms_mm2 line_ms_mm2 within_ms_mm2')
    for pose in [0, *sorted({r[0] for r in data})]:
        for j, field in enumerate(FIELDS):
            group = [(p, k, v[j]) for p, k, v in data if not pose or p == pose]
            result = components(group)
            print(pose or 'all', len(group), field, *(f'{result[key]:.9f}' for key in
                  ('rms', 'max_abs', 'pose_ms', 'line_ms', 'within_ms')))
