"""Compare cache-to-export normals only after an oriented topology match."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from obscan_mesh import load_cache_records
from obscan_credibility import clip_arrays, compact, topology, vertex_mapping
from obscan_normals import compare_arrays


def reference(path):
    with path.open('rb') as s:
        lines = []
        while s.tell() < 4096:
            line = s.readline(4096)
            if not line or line.strip() == b'end_header':
                break
            if not line.startswith(b'comment '):
                lines.append(line.decode('ascii').strip())
        if len(lines) != 11 or line.strip() != b'end_header':
            raise ValueError('unsupported header')
        nv, nf = (int(lines[i].split()[-1]) for i in (2, 9))
        if lines != ['ply', 'format binary_little_endian 1.0', f'element vertex {nv}',
                     *['property float '+k for k in ('x','y','z','nx','ny','nz')],
                     f'element face {nf}', 'property list uchar int vertex_indices']:
            raise ValueError('unsupported layout')
        if not (0 < nv <= 16000000 and 0 < nf <= 32000000):
            raise ValueError('size outside bounds')
        v = np.fromfile(s, '<f4', nv*6).reshape(nv, 6)
        records = np.fromfile(s, [('n','u1'), ('ids','<i4',3)], nf)
        if len(records) != nf or not np.all(records['n'] == 3) or s.read(1):
            raise ValueError('invalid triangle stream')
        f = records['ids']
        if f.min() < 0 or f.max() >= nv or not np.isfinite(v).all():
            raise ValueError('invalid mesh')
        return v, f


def audit(db, binary, probe, level):
    v, f = load_cache_records(db)
    ref, faces = reference(db.with_suffix('.ply'))
    for scale in (1, 1000):
        points, rec = clip_arrays(v[:, :3].astype('f4')*scale, f, v[:, 3], probe, level, 5)
        xyz, tri, _ = compact(points, rec, rec[:, 3].max()*.001)
        if len(ref) != len(xyz) or len(tri) != len(faces):
            raise ValueError('size mismatch')
        if scale == 1:
            metres = xyz
            predicted = tri
        elif not np.array_equal(predicted, tri):
            raise ValueError('scale-dependent topology')
    for reverse in (False, True):
        a, t, b, u = (ref[:, :3], faces, xyz, tri) if reverse else (xyz, tri, ref[:, :3], faces)
        nearest = cKDTree(a).query(b, workers=4)[1]
        if topology(a, t, u, nearest) == (len(t), len(t)):
            ids = vertex_mapping(a, t, u, nearest)
            aligned = ref[ids if reverse else np.argsort(ids)]
            break
    else:
        raise ValueError('no oriented bijection')
    data = np.column_stack((metres, np.zeros(len(ref), 'f4'), aligned[:, 3:]))
    return dict(name=db.stem, level=level, faces=len(tri), vertices=len(ref),
                xyz_exact_mm_first=int((xyz == aligned[:, :3]).all(1).sum()),
                xyz_exact_m_first=int((metres*1000 == aligned[:, :3]).all(1).sum()),
                equal=compare_arrays(binary, data, tri), area=compare_arrays(binary, data, tri, area=True))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('cache', type=Path, nargs='+')
    parser.add_argument('--probe', default='target/release/examples/credibility')
    parser.add_argument('--level', required=True, type=float)
    args = parser.parse_args()
    for path in args.cache:
        print(json.dumps(audit(path, args.binary, args.probe, args.level)), flush=True)
