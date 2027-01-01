"""Offline Scanspray pose diagnostic. Table plane from opposite parity frames only.
No change to the recording, no use of nominal part dimensions in the correction.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from fusion_curve import digest
from scanspray_features import inspect, fit
from ultra_holdout import registered_views


def table_mask(p):
    return (abs(p[:, 2]) < .45) & (np.hypot(*p[:, :2].T) < 115)


def table_fit(points):
    p = points[table_mask(points)]
    for i in range(4):
        if len(p) < 40 or np.linalg.eigvalsh(np.cov(p[:, :2].T))[0] <= 225:
            return None
        X = np.c_[p[:, :2], np.ones(len(p))]
        coeff = np.linalg.lstsq(X, p[:, 2], rcond=None)[0]
        if i < 3:
            p = p[abs(X @ coeff - p[:, 2]) < .15]
    return coeff


def estimate(fits, seq):
    # Never use the target or any frame in the same parity fold.
    neighbors = [fits[i] for i in range(seq-9, seq+10, 2) if i in fits]
    return np.median(neighbors, axis=0) if len(neighbors) >= 3 else None


def correct(p, coeff, strength):
    a,b,c = coeff
    length = np.hypot(a,b)
    axis = np.array([-b,a,0.]) * (np.arctan(length)/length if length else 1.)
    return Rotation.from_rotvec(strength*axis).apply(p) - [0.,0.,strength*c/np.hypot(1.,length)]


def write_trial(path, q, corrections, strength):
    basis = np.asarray(q['world_rotation'])
    shift = np.asarray(q['world_translation'])
    with path.open('x') as out:
        print(q['derived_sha256'], file=out)
        for seq, coeff in corrections.items():
            if coeff is None:
                delta = np.vstack([np.eye(3), np.zeros(3)])
            else:
                # Transform the world origin and three basis endpoints into the
                # leveled frame, then back. Rows are transformed unit vectors.
                endpoints = np.vstack([np.eye(3), np.zeros(3)]) @ basis + shift
                delta = (correct(endpoints,coeff,strength)-shift) @ basis.T
                delta[:3] -= delta[3]
            print(seq, *delta.ravel(), file=out)


def run(registration, derived, trial_dir=None):
    q = json.loads(registration.read_text())
    if digest(derived) != q['derived_sha256']:
        raise ValueError('recording does not match registration')
    frames, fits = {}, {}
    for seq, world, _ in registered_views(derived, 0):
        p = world @ q['world_rotation'] + q['world_translation']
        frames[seq] = p
        coeff = table_fit(p)
        if coeff is not None:
            fits[seq] = coeff
    corrections = {seq: estimate(fits,seq) for seq in frames}
    if trial_dir is not None:
        trial_dir.mkdir(exist_ok=False)
        for strength in (.5, 1.):
            write_trial(trial_dir/f'level-{strength}.txt', q, corrections, strength)
    result = dict(derived_sha256=q['derived_sha256'], registered=len(frames), fitted=len(fits),
                  unchanged_sequences=[i for i,c in corrections.items() if c is None], trials=[])
    for strength in (0., .5, 1., -1.):
        table, top, part = [], [], []
        for seq, p in frames.items():
            c = corrections[seq]
            moved = p if c is None else correct(p,c,strength)
            # Fixed membership even for the deliberately reversed control.
            table.append(moved[table_mask(p), 2])
            x,y,z = p.T
            top.append(moved[(abs(x)<60) & (abs(y+.034*x)<10) & (abs(z-50.7)<.4)])
            part.append(moved[z>34])
        t = np.concatenate(table)
        u = np.vstack(top)
        a,b,c = fit(u[:, :2],u[:, 2])
        residual = u[:, 2]-a-b*u[:, 0]-c*u[:, 1]
        result['trials'].append(dict(strength=strength, table_n=len(t), top_n=len(u),
            table_abs_p95_mm=np.quantile(abs(t),.95), top_abs_p95_mm=np.quantile(abs(residual),.95),
            **inspect(np.vstack(part))))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('registration',type=Path)
    parser.add_argument('derived',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--trial-dir', type=Path)
    args = parser.parse_args()
    result = run(args.registration,args.derived,args.trial_dir)
    with args.output.open('x') as out:
        json.dump(result,out,indent=2,allow_nan=False)
    print(result['registered'],result['fitted'],len(result['unchanged_sequences']))
    for row in result['trials']:
        print({k:v for k,v in row.items() if not isinstance(v,list)})
