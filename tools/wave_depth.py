"""Optical depth lattice check before pose and fusion, using accepted camera XYZ."""

import argparse
from pathlib import Path

import numpy as np
import p3_pattern as p3
from wave_duplicates import camera_frames


def concentration(z, pitch):
    """Largest two adjacent percent bins on the phase circle; uniform limit 0.02."""
    phase = np.remainder(z.astype(float)/pitch, 1.)
    counts = np.bincount((100*phase).astype(int) % 100, minlength=100)
    return (counts+np.roll(counts, 1)).max()/len(z)


def measure(root, meta):
    frames = [p[:, 2].copy() for _, p in camera_frames(root, meta)]
    z = np.concatenate(frames)
    if len(frames) != meta['accepted_frames'] or len(z) != meta['masks']['all_accepted_points']:
        raise ValueError('unexpected cache counts')
    if not np.all(np.isfinite(z) & (z > 0)):
        raise ValueError('invalid optical depth')
    large = [row for row in frames if len(row) >= 500]
    if not large:
        raise ValueError('insufficient frame support')
    print(meta['capture'], 'N / frames >=500 / range mm', len(z), len(large), z.min(), z.max())
    print('pitch mm, strongest phase window %, frame median/P95 %, shifted rounded control %')
    for pitch in (1., .5, .25, .125, .1, .05, .025, .02, .01, .005):
        local = [100*concentration(row, pitch) for row in large]
        rounded = ((np.rint(z.astype(float)/pitch)+.231)*pitch).astype(np.float32)
        print(pitch, round(100*concentration(z, pitch), 3),
              np.round(np.percentile(local, [50, 95]), 3),
              round(100*concentration(rounded, pitch), 3))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    for case in p3.cases(root):
        measure(root, case)
