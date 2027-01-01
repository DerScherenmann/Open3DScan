"""CBR1 swap=true: changes vs original row phase and digital ceiling, not causal."""

import argparse
import csv
import math
from collections import defaultdict
from contextlib import ExitStack

from cbr1_profile_risk import indexed


def counts(windows, guard, step):
    a, b = [indexed(r for r in rows if r['variant'] == 'extended') for rows in (guard, step)]
    if not a or a.keys() != b.keys():
        raise ValueError('unpaired shifts')
    cameras = {'jpeg': ('du1', 255), 'rle': ('du2', 1023)}
    pending = {(key, cam) for key in a for cam in cameras}
    result = defaultdict(lambda: [0, 0])
    for r in windows:
        key = int(r['pose']), int(r['index'])
        cam = r['camera']
        if (key, cam) not in pending or any(
            int(rows[key]['line']) != int(r['line']) for rows in (a, b)
        ):
            raise ValueError(f'unmatched window {key} {cam}')
        pending.remove((key, cam))
        field, ceiling = cameras[cam]
        dn = [float(r[f'dn{x}']) for x in range(-2, 3)]
        u, v = float(a[key][field]), float(b[key][field])
        if not all(0 <= x <= ceiling for x in dn) or not all(map(math.isfinite, (u, v))):
            raise ValueError(f'invalid observation {key}')
        group = result[cam, int(r['v']) % 8, max(dn) == ceiling]
        group[0] += u != v
        group[1] += 1
    if pending:
        raise ValueError('missing windows')
    return dict(result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('windows', 'guard', 'step'):
        parser.add_argument(name)
    args = parser.parse_args()
    with ExitStack() as stack:
        table = counts(*(csv.DictReader(stack.enter_context(open(p, newline='')))
                         for p in (args.windows, args.guard, args.step)))
    print('camera phase ceiling changed total percent')
    for key, (changed, n) in sorted(table.items()):
        print(*key, changed, n, f'{100 * changed / n:.3f}')
