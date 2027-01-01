"""Read-only common-mode diagnostic on seven stripes, not a calibration."""

import argparse
from pathlib import Path

import numpy as np
import p3_pattern as p3


def holdout(data):
    """Use opposite time half for offsets and >=3 other sheets for motion."""
    first = np.arange(len(data)) < len(data)//2
    base = np.full(data.shape, np.nan)
    residual = base.copy()
    for test in (first, ~first):
        center = np.full(data.shape[1], np.nan)
        seen = np.isfinite(data[~test]).any(0)
        center[seen] = np.nanmedian(data[~test][:, seen], axis=0)
        centered = data[test] - center
        for j in range(data.shape[1]):
            other = np.delete(centered, j, axis=1)
            valid = np.isfinite(other).sum(1) >= 3
            rows = np.flatnonzero(test)[valid]
            base[rows, j] = centered[valid, j]
            residual[rows, j] = centered[valid, j] - np.nanmedian(other[valid], axis=1)
    return base, residual


def summarize(name, data):
    base, residual = holdout(data)
    def rms(x):
        return 1000*np.sqrt(np.nanmean(x*x)) if np.isfinite(x).any() else np.nan
    print(name, 'frames', len(data), 'valid', np.isfinite(base).sum(), 'RMS um',
          round(rms(base), 2), round(rms(residual), 2), 'by stripe before/after',
          [(round(float(rms(a)), 2), round(float(rms(b)), 2))
           for a, b in zip(base.T, residual.T, strict=True)])


def medians(frame, stripe, h, count):
    lines = np.unique(stripe)
    if len(lines) != 7:
        raise ValueError(f'expected seven lines, got {lines}')
    index = frame*7 + np.searchsorted(lines, stripe)
    order = np.argsort(index)
    cuts = np.flatnonzero(np.diff(index[order]))+1
    table = np.full(count*7, np.nan)
    for block in np.split(order, cuts):
        if len(block) >= 20:
            table[index[block[0]]] = np.median(h[block])
    return table.reshape(count, 7)


def moving(root):
    for meta in p3.cases(root):
        w, near, frame, pose, label = p3.load(root, meta)
        plane = meta['plane']
        h = (w-plane['center_mm']) @ plane['oriented_normal']
        keep = (abs(h) < 3) & ~near & (label >= 0)
        if keep.sum() != meta['masks']['retained_before_cell_support']:
            raise ValueError('unexpected v4 selection')
        summarize(meta['capture'], medians(frame[keep], label[keep], h[keep], len(pose)))


def fixed_rows(frame, stripe, row, h, count):
    # Descriptive control only: remove persistent spatial patterns within each row.
    if np.any((row < 0) | (row >= 1200) | (row != np.floor(row))):
        raise ValueError('invalid IR row')
    key = stripe.astype(np.int64)*1200 + row.astype(np.int64)
    order = np.argsort(key*count + frame)
    offsets = np.full(7*1200, np.nan)
    for block in np.split(order, np.flatnonzero(np.diff(key[order]))+1):
        if len(block) >= count*0.8 and np.all(np.diff(frame[block]) > 0):
            offsets[key[block[0]]] = np.median(h[block])
    centered = h-offsets[key]
    valid = np.isfinite(centered)
    return medians(frame[valid], stripe[valid], centered[valid], count)


def still(path):
    # Historical drift_hook: 24 LE doubles then (plane,row,x,y,z) as LE floats.
    positions, indices, world, rows = [], [], [], []
    with path.open('rb') as f:
        while header := f.read(192):
            if len(header) != 192:
                raise ValueError('short header')
            row = np.frombuffer(header, '<f8')
            count = int(row[8])
            if not 0 <= count <= 100000 or count != row[8]:
                raise ValueError('point count')
            pts = np.fromfile(f, '<f4', count*5)
            if len(pts) != count*5:
                raise ValueError('short point block')
            if row[11] and row[9]:
                pts = pts.reshape(-1, 5)
                positions.append(pts[:, 2:])
                indices.append(pts[:, 0])
                rows.append(pts[:, 1])
                world.append(pts[:, 2:] @ row[12:21].reshape(3, 3).T + row[21:])
    frames = np.repeat(np.arange(len(indices)), list(map(len, indices)))
    stripe = np.concatenate(indices)
    for mode, points in [('camera', positions), ('marker', world)]:
        xyz = np.concatenate(points).astype(float, copy=False)
        # Robust descriptive plane per coordinate system; not independent truth.
        subset = xyz[::17]
        ref = subset
        for _ in range(6):
            center = ref.mean(0)
            n = p3.fit_plane(ref)[2]
            h = (subset-center) @ n
            ref = subset[abs(h) < max(0.2, 3*np.median(abs(h)))]
        h = (xyz-center) @ n
        keep = abs(h) < 3
        summarize(path.stem+' '+mode,
                  medians(frames[keep], stripe[keep], h[keep], len(indices)))
        summarize(path.stem+' '+mode+' fixed rows',
                  fixed_rows(frames[keep], stripe[keep], np.concatenate(rows)[keep],
                             h[keep], len(indices)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--still', type=Path, nargs='+')
    parser.add_argument('--moving', type=Path)
    args = parser.parse_args()
    for path in args.still or []:
        still(path)
    if args.moving:
        moving(args.moving)
