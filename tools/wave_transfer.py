"""Cross-capture line, camera inclination and range diagnostics; not a TSDF."""

import argparse
from pathlib import Path

import numpy as np
import p3_pattern as p3


def transfer(group, frame, h, target):
    """Equal frame votes within bins. Never extrapolate to unsupported bins."""
    stride = int(frame.max()) + 1
    pairs, inverse, counts = np.unique(group*stride + frame, return_inverse=True,
                                       return_counts=True)
    bins = pairs//stride
    size = int(max(group.max(), target.max()))+1
    support = np.bincount(bins, minlength=size)
    valid = support >= 20

    def means(values):
        per_frame = np.bincount(inverse, weights=values)/counts
        return np.bincount(bins, weights=per_frame, minlength=size)/np.maximum(support, 1)

    bias = np.where(valid, means(h), 0.)
    mse = means(h*h)
    weight = np.ones(size)
    if valid.any():
        reference = np.average(mse[valid], weights=support[valid])
        if reference > 0:
            weight[valid] = np.clip(reference/np.maximum(mse[valid], 1e-12), 0.5, 2.)
    return bias[target], weight[target]


def score(cell, frame, h, adjusted, weight):
    # Adjacent 50-frame blocks alternate. Each reference observation stays raw.
    key = 2*cell + (frame//50)%2
    total = np.bincount(key, weights=weight, minlength=2*(cell.max()+1))
    sums = np.bincount(key, weights=weight*adjusted, minlength=len(total))
    keep = (total > 0) & (total[np.arange(len(total)) ^ 1] > 0)
    pred = sums/np.where(keep, total, 1.)
    ok = keep[key]
    error = pred[key[ok] ^ 1]-h[ok]
    if not ok.any():
        raise ValueError('no common time-block cells')
    return (keep.sum(), np.sqrt(np.mean(pred[keep]**2)),
            np.percentile(abs(pred[keep]), 95), np.sqrt(np.mean(error**2)))


def cross_line(cell, frame, line, h, adjusted, weight):
    """For each raw point exclude its time fold and its sheet simultaneously."""
    key = 2*cell + (frame//50)%2
    group = key*7+line
    other = key ^ 1
    same = other*7+line
    size = 2*(cell.max()+1)
    def remaining(values):
        total = np.bincount(key, weights=values, minlength=size)
        sheets = np.bincount(group, weights=values, minlength=size*7)
        return total[other]-sheets[same]
    denominator = remaining(weight)
    ok = denominator > 1e-10
    if not ok.any():
        raise ValueError('no independent sheets')
    predicted = remaining(weight*adjusted)[ok]/denominator[ok]
    return ok.sum(), np.sqrt(np.mean((predicted-h[ok])**2))


def bursts(cell, frame, line, view, degrees):
    """One group per cell/sheet/run; bound angular drift from its first ray."""
    order = np.lexsort((view[:, 2], view[:, 1], view[:, 0], frame, line, cell))
    times = frame[order]
    cuts = ((np.diff(cell[order]) != 0) | (np.diff(line[order]) != 0)
            | (np.diff(times//50) != 0) | (np.diff(times) > 3))
    start = np.r_[True, cuts]
    rays = view[order]
    cosine = np.cos(np.deg2rad(degrees))
    # Split at the first out-of-cone observation of each run, then re-anchor.
    while True:
        anchor = np.maximum.accumulate(np.where(start, np.arange(len(order)), 0))
        outside = np.flatnonzero((rays*rays[anchor]).sum(1) < cosine)
        if not len(outside):
            break
        if start[outside].any():
            raise ValueError('expected normalized rays')
        first = np.r_[True, np.diff(anchor[outside]) != 0]
        start[outside[first]] = True
    groups = np.empty_like(order)
    groups[order] = start.cumsum()-1
    return groups


def vote(group, multiplicity, power):
    total = np.bincount(group, weights=multiplicity)
    return multiplicity/total[group]**power


def burst_check(data):
    name, frame, h, uv, bins, view = data
    line = bins['line']
    once = np.ones(len(h))
    # Same heights and camera poses; repeat only the first five frames per block.
    stress = np.where(frame % 50 < 5, 10., 1.)
    for pitch in (0.5, 1.):
        cell = np.unique(np.floor(uv/pitch).astype(int), axis=0, return_inverse=True)[1]
        key = cell*2+(frame//50)%2
        for degrees in (2., 5., 10.):
            group = bursts(cell, frame, line, view, degrees)
            first = np.full(group.max()+1, frame.max()+1)
            np.minimum.at(first, group, frame)
            entire = np.where(first[group]%50 < 5, 10., 1.)
            for power in (0., 0.5, 1.):
                weight = vote(group, once, power)
                count, *stats = score(cell, frame, h, h, weight)
                _, independent = cross_line(cell, frame, line, h, h, weight)
                shifts = []
                for mult in (once, stress, entire):
                    w = vote(group, mult, power)
                    mass = np.bincount(key, weights=w)
                    pred = np.bincount(key, weights=w*h)/np.where(mass > 0, mass, 1.)
                    if mult is once:
                        reference = pred
                    else:
                        delta = pred[mass > 0] - reference[mass > 0]
                        shifts.append(np.sqrt(np.mean(delta**2)))
                print(name, pitch, degrees, power, count,
                      *np.round(np.array([*stats, independent, *shifts])*1000, 4))


def capture(root, meta, *, world_markers=None):
    w, near, frame, pose, label = p3.load(root, meta, world_markers=world_markers)
    plane = meta['plane']
    normal = plane['oriented_normal']
    h = (w-plane['center_mm']) @ normal
    use = (abs(h) < 3) & ~near & (label >= 0)
    if use.sum() != meta['masks']['retained_before_cell_support']:
        raise ValueError('unexpected v4 selection')
    frame, line, h, w = frame[use], label[use], h[use], w[use]
    view = pose[frame, 9:] - w
    distance = np.linalg.norm(view, axis=1)
    angle = np.degrees(np.arccos(np.clip(view @ normal / distance, -1, 1)))
    tilt = (angle//5).astype(int)
    depth = (distance//10).astype(int)
    groups = {'line': line, 'angle': tilt, 'range': depth,
              'angle_range': depth*40+tilt, 'all': (depth*40+tilt)*7+line}
    uv = (w-plane['center_mm']) @ np.column_stack((plane['u'], plane['v']))
    return meta['capture'], frame, h, uv, groups, view/distance[:, None]


def compare(train, test):
    name, f, y, _, groups, _ = train
    target, frame, h, uv, bins, _ = test
    print(name, '->', target, 'cell-folds, plane RMS/P95, unseen RMS [um], cross-line N/RMS [um]')
    models = {k: transfer(g, f, y, bins[k]) for k, g in groups.items()}
    for pitch in (0.5, 1.):
        cell = np.unique(np.floor(uv/pitch).astype(int), axis=0, return_inverse=True)[1]
        votes = np.unique(cell*(frame.max()+1)+frame, return_inverse=True, return_counts=True)
        balanced = 1./votes[2][votes[1]]
        uniform = np.ones(len(h))

        def report(label, adjusted, weight, cell=cell, pitch=pitch):
            count, *stats = score(cell, frame, h, adjusted, weight)
            n, rms = cross_line(cell, frame, bins['line'], h, adjusted, weight)
            print(pitch, label, count, *np.round(np.array(stats)*1000, 3), n, round(rms*1000, 3))

        report('uniform', h, uniform)
        report('frame', h, balanced)
        for k, (bias, weight) in models.items():
            report(k+'-weight', h, weight)
            report(k+'-offset', h-bias, uniform)
        report('all-frame', h, balanced*models['all'][1])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--bursts', action='store_true')
    args = parser.parse_args()
    a, b = [capture(args.root, meta) for meta in p3.cases(args.root)]
    if args.bursts:
        print('capture pitch degrees power folds plane_rms p95 unseen cross_line partial whole [um]')
        burst_check(a)
        burst_check(b)
    else:
        compare(a, b)
        compare(b, a)
