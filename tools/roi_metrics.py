"""Summarize private_roi_sweep without publishing any coordinates."""
import csv
import itertools
from pathlib import Path
import sys
import igl
import numpy as np
from scipy.spatial import cKDTree

CENTERS = [(-103, -31, -116), (-110, -29, -38), (-124, -28, 31)]


def measure(path, points):
    with path.open('rb') as f:
        count = int.from_bytes(f.read(8), 'little')
        x = np.fromfile(f, '<f4', count*3).reshape(-1, 3).astype(float)
        t = np.fromfile(f, '<u4').reshape(-1, 3).astype(np.int64)
    assert len(x) == count and np.isfinite(x).all() and len(t) and t.max() < count
    edges = np.sort(np.vstack((t[:, [0,1]], t[:, [0,2]], t[:, [1,2]])), axis=1)
    e, degree = np.unique(edges, axis=0, return_counts=True)
    mids = x[e].mean(axis=1)
    length = np.linalg.norm(x[e[:,0]] - x[e[:,1]], axis=1)
    a, b, c = x[t].transpose(1,0,2)
    area = np.linalg.norm(np.cross(b-a, c-a), axis=1)/2
    centers = (a+b+c)/3
    for i, center in enumerate(CENTERS):
        def inside(p):
            return np.sum((p-center)**2, axis=1) <= 64
        ref = points[inside(points)]
        assert len(ref)
        d = np.sqrt(igl.point_mesh_squared_distance(ref, x, t)[0])
        sel = inside(centers)
        side = inside(mids)
        w = area[sel]
        assert w.sum() > 0
        rev = cKDTree(points).query(centers[sel])[0]
        yield [i, len(ref), 100*np.mean(d<=.1), 100*np.mean(d<=.25), np.quantile(d,.95),
               w.sum(), length[side & (degree==1)].sum(), np.sum(side & (degree>2)),
               100*np.average(rev<=.5, weights=w)]


if __name__ == '__main__':
    folder = Path(sys.argv[1])
    writer = csv.writer(sys.stdout)
    writer.writerow('fold,h,band,support,region,held,R100,R250,p95_mm,area_mm2,open_mm,overfull,P500'.split(','))
    for fold in range(5):
        points = np.loadtxt(folder / f'{fold}.xyz')
        for h, band, support in itertools.product((.25,.5,.15), (2,3,4), (1,2,3)):
            path = folder / f'{fold}_{h}_{band}_{support}.dat'
            for row in measure(path, points):
                writer.writerow([fold, h, band, support, *row])
