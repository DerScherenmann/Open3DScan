"""Read-only comparison of single-block .obscan mesh caches and sibling Fused.ply.

Usage: python -B tools/obscan_mesh.py SESSION/resources.obscan [...]
Requires numpy, scipy, libigl. No registration. Neither temporal order nor mode
is inferred. Exact shared faces use unique XYZ in both meshes, ignoring winding.
"""
import argparse
import json
from pathlib import Path
import struct

import igl
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from obscan_frames import database


def records(blob, kind):
    tag, dtype, width = {'vn': (0xffc10100, '>f4', 7), 't': (0xffd10100, '>u4', 3)}[kind]
    if len(blob) < 52:
        raise ValueError('truncated mesh header')
    size, offset, stored, marker, code, reserved, count = struct.unpack_from('>QQQ8sI12sI', blob)
    if (offset != 32 or size != stored or size + offset != len(blob)
            or code != tag or marker != b'\xfa' * 8 or reserved != bytes(12)
            or not count or count * width * 4 + 20 != size):
        raise ValueError('unsupported mesh record layout')
    return np.frombuffer(blob, dtype, offset=52).reshape(count, width)


def components(v, f):
    if (not len(v) or not len(f) or not np.isfinite(v).all()
            or f.min() < 0 or f.max() >= len(v)):
        raise ValueError('invalid mesh')
    adjacency = coo_matrix((np.ones(f.size, bool), (f.ravel(), f[:, [1, 2, 0]].ravel())),
                           shape=(len(v), len(v)))
    _, labels = connected_components(adjacency, directed=False)
    sizes = np.bincount(labels)
    return sizes[labels], sorted(sizes.tolist(), reverse=True)


def keys(faces):
    rows = np.ascontiguousarray(np.sort(faces, axis=1), dtype=np.int64)
    return rows.view('V24').ravel()


def compare(v, f, p, g, scalar=None):
    sizes, db_parts = components(v, f)
    _, ply_parts = components(p, g)
    distances, index = cKDTree(v).query(p, k=2)
    exact = distances[:, 0] == 0
    ids = index[:, 0]
    hits = np.bincount(ids[exact], minlength=len(v))
    unique = exact & (distances[:, 1] > 0) & (hits[ids] == 1)
    matched = ids[g[unique[g].all(axis=1)]]
    common = np.intersect1d(keys(f), keys(matched)).size
    ranges = {}
    if scalar is not None:
        if scalar.shape != (len(v),) or not np.isfinite(scalar).all():
            raise ValueError('invalid cache scalar')
        # A non-match can also be a moved vertex or an ambiguous duplicate.
        keep = np.zeros(len(v), dtype=bool)
        keep[ids[unique]] = True
        for label, values in [('exact', scalar[keep]), ('other', scalar[~keep])]:
            ranges[f'scalar_{label}_range'] = (
                [float(values.min()), float(values.max())] if len(values) else None)
    return dict(db_vertices=len(v), db_faces=len(f), ply_vertices=len(p), ply_faces=len(g),
                db_components=db_parts, ply_components=ply_parts,
                exact_xyz=int(exact.sum()), unique_exact_xyz=int(unique.sum()),
                common_unambiguous_faces=common,
                unique_xyz_from_db_parts_le_250=int((sizes[ids[unique]] <= 250).sum()),
                db_vertices_in_parts_le_250=int((sizes <= 250).sum()),
                ply_to_db_nearest_vertex_mm_p99=float(np.quantile(distances[:, 0], .99)),
                ply_to_db_nearest_vertex_mm_max=float(distances[:, 0].max()), **ranges)


def load_cache_records(path):
    with database(path) as db:
        rows = db.execute("SELECT name, length(data) FROM files WHERE name GLOB 'mesh_vn_*.bat' "
                          "OR name GLOB 'mesh_t_*.bat' ORDER BY name").fetchall()
        if [r[0] for r in rows] != ['mesh_t_0.bat', 'mesh_vn_0.bat'] or any(
                not size or size > 512 << 20 for _, size in rows):
            raise ValueError('expected one bounded cache pair')
        faces, vertices = [records(db.execute('SELECT data FROM files WHERE name=?', (name,))
                                   .fetchone()[0], kind) for (name, _), kind in zip(rows, ['t', 'vn'])]
    return vertices, faces


def load_cache(path):
    vertices, faces = load_cache_records(path)
    # Match the export's single-precision conversion. Column 4 remains unknown.
    v = vertices[:, :3].astype(np.float32) * np.float32(1000)
    return v, faces, vertices[:, 3]


def audit(path, export=None):
    v, faces, scores = load_cache(path)
    p, g = igl.read_triangle_mesh(str(export or path.parent / 'result' / 'Fused.ply'))
    return compare(v, faces.astype(np.int64), p, g, scalar=scores)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', type=Path, nargs='+')
    parser.add_argument('--export', type=Path, help='saved PLY for one database snapshot')
    args = parser.parse_args()
    if args.export and len(args.paths) != 1:
        parser.error('--export requires exactly one database')
    for item in args.paths:
        print(json.dumps(dict(project=item.parent.parent.name, session=item.parent.name,
                              **audit(item, args.export)), allow_nan=False), flush=True)
