#!/usr/bin/env python3
"""Aggregate actual opt-in Rust sweep output; never edits a scan project."""
import argparse
import csv
import hashlib
import io
import json
from collections import Counter
from pathlib import Path

FILES = {
    'smoothing-before.csv': 'goal-smoothing-before.csv',
    'smoothing-after.csv': 'goal-smoothing-after.csv',
    'synthetic.csv': 'goal-synthetic-final.csv',
    'real-sampled.csv': 'goal-real-final.csv',
    'real-full.csv': 'goal-real-full-final.csv',
}
EXPECTED_HASHES = {
    'messchiebeerf.raptor-proj': '877fec6179721ef2024d8cbcc9c7b9134c3b0fec6612982ad319bf2aa6f1d4a5',
    'pinsel quad.raptor-proj': 'b80d49c2eb997a2e0fd0cf60628ab2357f59336f00a2095db121699373e4dd57',
    'schraubendreher.raptor-proj': '0c7a4a8d9f99c8c36a52f93a7802e9c1e4c747a67696241404fbb5aac82f628d',
}


def aggregate(scratch, output, root):
    output.mkdir(parents=True, exist_ok=True)
    results = {}
    for dest, source in FILES.items():
        data = (scratch / source).read_bytes()
        rows = list(csv.DictReader(io.StringIO(data.decode())))
        assert rows and all(None not in row for row in rows), source
        (output / dest).write_bytes(data)
        if dest.startswith('smoothing'):
            assert len(rows) == 100
            bad = [r for r in rows if float(r['max_displacement_mm']) > 2.0]
            results[dest] = dict(runs=len(rows), displacements_over_2mm=len(bad),
                                worst=max(rows, key=lambda r: float(r['max_displacement_mm'])),
                                first_failure_in_sweep_order=bad[0] if bad else None)
        else:
            keys = {(r['fixture'], r['profile'], r['method'], r['topology']) for r in rows}
            finals = [r for r in rows if r['stage'] == 'final']
            errors = [r for r in rows if r['accepted'] == 'error']
            rejected = [r for r in rows if r['accepted'] == 'false']
            assert len(finals) + len(errors) == len(keys), (dest, 'incomplete run')
            assert all(int(r['invalid']) == 0 and int(r['degenerate']) == 0 for r in finals)
            if dest == 'synthetic.csv':
                assert len(keys) == 252, len(keys)
            if dest == 'real-sampled.csv':
                assert len(keys) == 15, len(keys)
            if dest == 'real-full.csv':
                assert len(keys) == 1 and len(finals) == 1
                assert finals[0]['input_points'] == '40168'
            results[dest] = dict(runs=len(keys), csv_rows=len(rows), published=len(finals),
                                errors=len(errors), rejected_candidates=len(rejected),
                                rejections_by_stage=dict(Counter(r['stage'] for r in rejected)),
                                errors_by_reason=dict(Counter(r['reason'] for r in errors)),
                                fixtures=sorted({r['fixture'] for r in rows}),
                                max_published_edge_mm=max((float(r['max_edge_mm']) for r in finals), default=None),
                                max_published_rms_mm=max((float(r['final_rms_mm']) for r in finals), default=None),
                                rejected_examples=rejected[:6],
                                full_results=finals if dest == 'real-full.csv' else None)
    inputs = {}
    for name, expected in EXPECTED_HASHES.items():
        path = root / name
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        assert digest == expected, f'Project changed: {name}'
        inputs[name] = dict(bytes=path.stat().st_size, sha256_before=expected,
                            sha256_after=digest, unchanged=True)
    results['inputs'] = inputs
    (output / 'summary.json').write_text(json.dumps(results, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scratch', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=Path('docs/experiments/goal-meshing'))
    parser.add_argument('--root', type=Path, default=Path('.'))
    args = parser.parse_args()
    aggregate(args.scratch, args.output, args.root)
