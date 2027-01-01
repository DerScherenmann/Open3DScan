"""Cross-check multi-view assignments against independently selected board sheets."""


import argparse
import csv
import json
import math
from collections import Counter, defaultdict


def propose(group):
    """Use frozen cross-view distances, never board errors or alternative heights."""
    chosen = {int(r['chosen']) for r in group}
    by_id = {int(r['line']): r for r in group}
    if len(chosen) != 1 or len(group) != len(by_id) or not chosen <= by_id.keys():
        raise ValueError('inconsistent or duplicate sheet records')
    original = float(by_id.pop(chosen.pop())['d1_mm'])
    if not math.isfinite(original) or original <= 10:
        return None
    eligible = [i for i, row in by_id.items()
                if 0 <= float(row['d1_mm']) <= 10 and abs(float(row['gap10'])) <= 1.5]
    # A missing joint fit must not break a tie in favour of a competing sheet.
    if len(eligible) != 1:
        return None
    rms = float(by_id[eligible[0]]['rms10_px'])
    return eligible[0] if math.isfinite(rms) and rms >= 0 else None


def audit(views, board):
    def key(r):
        # Never convert the 64-bit pixel identity to a floating-point number.
        return tuple(int(r[k]) for k in ('pose', 'row', 'u_bits'))

    groups = defaultdict(list)
    for row in views:
        groups[key(row)].append(row)
    proposals = {k: propose(g) for k, g in groups.items()}
    counts = Counter()
    reasons = Counter()
    paired = []
    for row in board:
        k = key(row)
        group = groups.pop(k, None)
        if not group or group[0]['chosen'] != row['chosen']:
            raise ValueError(f'not the same observations: {k}')
        candidate = proposals[k]
        old = float(row['original_mm'])
        if candidate is not None:
            counts['multi_view'] += 1
            if not math.isfinite(old):
                counts['unscored'] += 1
                continue
        if not math.isfinite(old):
            continue
        gross = abs(old) > 10
        counts['gross' if gross else 'control'] += 1
        if gross:
            reasons[row['status']] += 1
        if row['status'] == 'proposed':
            counts['glass'] += 1
        if candidate is None:
            continue
        if row['status'] != 'proposed' or int(row['proposed']) != candidate:
            counts['not_confirmed'] += 1
            continue
        new = float(row['proposal_mm'])
        view = next(r for r in group if int(r['line']) == candidate)
        if not math.isfinite(new) or not math.isclose(new, float(view['joint10_mm']), abs_tol=1e-8):
            raise ValueError(f'inconsistent joint fit: {k}')
        paired.append((old, new))
        counts['confirmed_gross' if gross else 'confirmed_control'] += 1
    if groups or not proposals:
        raise ValueError('empty or incomplete archive')
    return dict(counts=counts, gross_status=reasons, pairs=len(paired),
                sum_squared_mm2=[math.fsum(r[i]**2 for r in paired) for i in (0, 1)])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('views_csv')
    parser.add_argument('assignment_csv')
    args = parser.parse_args()
    with open(args.views_csv, newline='') as v, open(args.assignment_csv, newline='') as a:
        print(json.dumps(audit(csv.DictReader(v), csv.DictReader(a)), allow_nan=False))
