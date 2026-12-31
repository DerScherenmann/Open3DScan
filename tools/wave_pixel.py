"""Read-only IR1 pixel phase test. Reprojection is not independent ground truth."""

import argparse
from pathlib import Path

import numpy as np
import p3_pattern as p3


def project(points, intrinsics, distortion):
    fx, fy, cx, cy = intrinsics
    k1, k2, p1, p2, k3, k4, k5, k6 = distortion
    if np.any(points[:, 2] <= 0):
        raise ValueError('point behind IR1')
    x, y = (points[:, :2]/points[:, 2:]).T
    r = x*x+y*y
    radial = (1+r*(k1+r*(k2+r*k3)))/(1+r*(k4+r*(k5+r*k6)))
    u = cx+fx*(x*radial+2*p1*x*y+p2*(r+2*x*x))
    v = cy+fy*(y*radial+2*p2*x*y+p1*(r+2*y*y))
    return np.column_stack((u, v))


def harmonic(u, group, h):
    counts = np.maximum(1, np.bincount(group))

    def center(x):
        return x-(np.bincount(group, weights=x)/counts)[group]

    a = 2*np.pi*u
    return np.column_stack((center(np.sin(a)), center(np.cos(a)))), center(h)


def sample(root, meta):
    cameras = set()
    w, near, frame, poses, line = p3.load(root, meta, cameras=cameras)
    if len(cameras) != 1:
        raise ValueError('need one stable IR1 calibration')
    plane = meta['plane']
    h = (w-plane['center_mm']) @ plane['oriented_normal']
    use = (abs(h) < 3) & ~near & (line >= 0)
    if use.sum() != meta['masks']['retained_before_cell_support']:
        raise ValueError('unexpected v4 selection')
    f = frame[use]
    inv = np.linalg.inv(poses[:, :9].reshape(-1, 3, 3))
    points = np.einsum('ij,ijk->ik', w[use]-poses[f, 9:], inv[f])
    u, v = project(points, *cameras.pop()).T
    row_error = np.percentile(abs(v-v.round()), [50, 95, 99])
    print(meta['capture'], 'N', len(u), 'row error px', row_error,
          'column phase histogram', np.histogram(u % 1, bins=10, range=(0, 1))[0])
    if row_error[1] > .01:
        raise ValueError('IR1 integer row control failed')
    group = f*7+line[use]
    models = {'full': harmonic(u, group, h[use]*1000)}
    for size in (32, 64):
        _, local, counts = np.unique(np.column_stack((group, v.round()//size)), axis=0,
                                     return_inverse=True, return_counts=True)
        ok = counts[local] >= 8
        print('row block', size, 'supported', ok.sum())
        models[size] = harmonic(u[ok], local[ok], h[use][ok]*1000)
        if size == 32:
            common = ok
        else:
            models['64 common'] = harmonic(u[common], local[common], h[use][common]*1000)
    models['full common'] = harmonic(u[common], group[common], h[use][common]*1000)
    return models


def compare(train, test):
    coef = np.linalg.lstsq(*train, rcond=None)[0]
    x, y = test
    print('training sin/cos [um]', coef, 'test RMS and absolute P95 [um]')
    for scale in (0, 1, -1):
        d = y-scale*(x @ coef)
        print(scale, np.sqrt(np.mean(d*d)), np.percentile(abs(d), 95))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    root = parser.parse_args().root
    a, b = [sample(root, case) for case in p3.cases(root)]
    for key in a:
        print(key)
        compare(a[key], b[key])
        compare(b[key], a[key])
