"""Run scan-slam's credibility example on one cache, compare to sibling export.
No marker correction or alignment. Optional explicit component cut. Distances in mm.
"""
import argparse
import csv
import json
from pathlib import Path
import struct
import subprocess

import igl
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from obscan_mesh import components, keys, load_cache


def vertex_mapping(xyz, tri, faces, nearest):
    """Check indexed faces, resolving only exactly coincident prediction vertices."""
    if len(nearest) != len(xyz):
        return None
    ids = nearest.copy()
    counts = np.bincount(ids, minlength=len(xyz))
    if np.any(counts != 1):
        # Distinguish split vertices by the incident one-ring, never by moving
        # a point to a different position. Reject ambiguous signatures.
        missing = np.flatnonzero(counts == 0)
        classes = np.arange(len(xyz))
        representatives = np.flatnonzero(counts > 1)
        dist, index = cKDTree(xyz[representatives]).query(xyz[missing])
        if np.any(dist != 0):
            return None
        classes[missing] = representatives[index]

        def signatures(f, labels, selected):
            result = {}
            mask = np.zeros(len(labels), dtype=bool)
            mask[selected] = True
            row, col = np.nonzero(mask[f])
            vertices = f[row, col]
            order = np.argsort(vertices)
            offsets = np.searchsorted(vertices[order], selected)
            for i, start, end in zip(selected, offsets, np.append(offsets[1:], len(order))):
                neighbors = f[row[order[start:end]]]
                key = (labels[i], tuple(sorted(labels[neighbors].ravel())))
                if key in result:
                    return {}
                result[key] = i
            return result

        left = signatures(faces, nearest, np.flatnonzero(counts[nearest] > 1))
        right = signatures(tri, classes, np.flatnonzero(counts != 1))
        if not left or left.keys() != right.keys():
            return None
        for key in left:
            ids[left[key]] = right[key]
    if not np.all(np.bincount(ids, minlength=len(xyz)) == 1):
        return None
    return ids


def topology(xyz, tri, faces, nearest):
    ids = vertex_mapping(xyz, tri, faces, nearest)
    if ids is None:
        return None

    def oriented(f):
        cols = (f.argmin(axis=1)[:, None] + np.arange(3)) % 3
        rows = np.take_along_axis(f, cols, axis=1)
        return np.ascontiguousarray(rows, dtype=np.int64).view('V24').ravel()

    def common(a, b):
        x, nx = np.unique(a, return_counts=True)
        y, ny = np.unique(b, return_counts=True)
        _, i, j = np.intersect1d(x, y, assume_unique=True, return_indices=True)
        return int(np.minimum(nx[i], ny[j]).sum())

    mapped = ids[faces]
    if len(mapped) == len(tri) and np.array_equal(np.sort(oriented(mapped)), np.sort(oriented(tri))):
        return len(tri), len(tri)
    return common(keys(mapped), keys(tri)), common(oriented(mapped), oriented(tri))


def patch_connections(points, faces, distances, centers):
    """Can a remote discrepancy reach a cluster zone along discrepant edges alone?"""
    selected = np.flatnonzero(distances > .03)
    idx = np.full(len(points), -1, dtype=np.int32)
    idx[selected] = np.arange(len(selected))
    local = idx[faces]
    local = local[(local >= 0).sum(axis=1) >= 2]
    u, v = local.ravel(), local[:, [1, 2, 0]].ravel()
    valid = (u >= 0) & (v >= 0)
    graph = coo_matrix((np.ones(valid.sum(), bool), (u[valid], v[valid])),
                       shape=(len(selected), len(selected)))
    count, labels = connected_components(graph, directed=False)
    remote = cKDTree(centers).query(points[selected])[0] >= 10
    touches = np.zeros(count, dtype=bool)
    touches[labels[~remote]] = True
    attached = touches[labels[remote]]
    return dict(components=int(count), remote_attached=int(attached.sum()),
                remote_detached=int((~attached).sum()), detached_components=int((~touches).sum()))


def patch_bands(points, distances, centers):
    """Partition source vertices by distance to independent marker-change clusters."""
    if centers.ndim != 2 or centers.shape[1] != 3 or not len(centers):
        raise ValueError('expected nonempty XYZ cluster centers')
    radius = cKDTree(centers).query(points)[0]
    bands = []
    for label, mask in [('<=5', radius <= 5), ('(5,10)', (radius > 5) & (radius < 10)),
                        ('>=10', radius >= 10)]:
        d = distances[mask]
        bands.append(dict(radius_mm=label, n=len(d), max_mm=float(d.max()) if len(d) else None,
                          **{f'over_{t}_mm': int((d > t).sum()) for t in (.0001, .03, .1, .5)}))
    return bands


def island_interval(counts, target_faces):
    """Largest discarded, smallest retained and maximum face count, or no fit."""
    if target_faces <= 0 or target_faces > len(counts):
        return None
    sizes, multiplicities = np.unique(counts, return_counts=True)
    match = np.flatnonzero(np.cumsum(multiplicities[::-1]) == target_faces)
    if not len(match):
        return None
    i = len(sizes) - 1 - int(match[0])
    return int(sizes[i-1]) if i else 0, int(sizes[i]), int(sizes[-1])


def clipped_records(db, probe, level, passes):
    v, f, s = load_cache(db)
    return clip_arrays(v, f, s, probe, level, passes)


def clip_arrays(v, f, s, probe, level, passes):
    payload = (struct.pack('<II', len(v), len(f)) +
               np.column_stack((v, s)).astype('<f4').tobytes() + f.astype('<u4').tobytes())
    data = subprocess.check_output([probe, str(level), str(passes)], input=payload)
    n, = struct.unpack_from('<I', data)
    xyz = np.frombuffer(data, '<f4', n * 3, 4).reshape(-1, 3)
    records = np.frombuffer(data, '<u4', offset=4 + n * 12).reshape(-1, 4)
    return xyz, records


def predict(db, probe, level, passes, min_fraction):
    xyz, records = clipped_records(db, probe, level, passes)
    if not 0 <= min_fraction <= 1:
        raise ValueError('invalid component fraction')
    counts = records[:, 3]
    return compact(xyz, records, counts.max(initial=0) * min_fraction)


def compact(xyz, records, threshold):
    tri = records[records[:, 3] >= threshold, :3]
    used, remap = np.unique(tri.ravel(), return_inverse=True)
    xyz, tri = xyz[used], remap.reshape(-1, 3)
    return xyz, tri, len(records) - len(tri)


def mesh_queries(xyz, tri, target, faces):
    # Rounding can collapse a nearest-neighbor assignment in one direction.
    # Try the inverse only if no bijection exists, never to hide a face mismatch.
    matched = False
    for key, a, b, fa, fb in [('reference_to_prediction', target, xyz, faces, tri),
                              ('prediction_to_reference', xyz, target, tri, faces)]:
        distances, ids = cKDTree(b).query(a)
        match = None if matched else topology(b, fb, fa, ids)
        matched = matched or match is not None
        yield key, a, distances, match


def match_mesh(xyz, tri, target, faces):
    for key, _, distances, match in mesh_queries(xyz, tri, target, faces):
        if match is not None and len(distances):
            return match, float(distances.max()), key
    return None, None, None


def infer_islands(db, reference, probe, level, passes):
    """Diagnostic using target face count, never applied to normal prediction."""
    xyz, records = clipped_records(db, probe, level, passes)
    target, faces = igl.read_triangle_mesh(str(reference))
    result = dict(reference=reference.name, level=level, passes=passes,
                  raw_faces=len(records), target_faces=len(faces), verified=False)
    interval = island_interval(records[:, 3], len(faces))
    if interval is None:
        return result
    lo, hi, maximum = interval
    result.update(discard_max=lo, retain_min=hi, largest=maximum,
                  lower_exclusive=lo/maximum if lo else None, upper_inclusive=hi/maximum)
    xyz, tri, _ = compact(xyz, records, hi)
    if len(xyz) != len(target):
        return result
    match, distance, direction = match_mesh(xyz, tri, target, faces)
    result.update(max_mm=distance, mapping=direction)
    result['verified'] = match == (len(faces), len(faces)) and distance <= .001
    return result


def evaluate(db, reference, probe, level, passes, min_fraction=0., patches=None):
    if patches is not None:
        with patches.open(newline='') as stream:
            centers = np.array([[float(r[k]) for k in ('x_mm', 'y_mm', 'z_mm')]
                                for r in csv.DictReader(stream)])
    xyz, tri, excluded = predict(db, probe, level, passes, min_fraction)
    target, faces = igl.read_triangle_mesh(str(reference))
    if not len(tri) or not len(faces):
        raise ValueError('empty output or reference')
    sizes = components(xyz, tri)[1]
    result = dict(name=db.stem, level=level, passes=passes, vertices=len(xyz),
                  min_fraction=min_fraction, excluded_faces=excluded,
                  reference_vertices=len(target), triangles=len(tri), reference_faces=len(faces),
                  largest_parts=sizes[:5], parts=len(sizes))
    for key, a, d, match in mesh_queries(xyz, tri, target, faces):
        if match is not None:
            result['mapping'] = key
            result['shared_faces'], result['shared_oriented_faces'] = match
        result[key] = dict(within_0_0001_mm=int((d <= .0001).sum()),
                           p99_mm=float(np.quantile(d, .99)), max_mm=float(d.max()))
        if patches is not None:
            result[key]['bands'] = patch_bands(a, d, centers)
            source_faces = faces if key == 'reference_to_prediction' else tri
            result[key]['connections'] = patch_connections(a, source_faces, d, centers)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db', type=Path)
    parser.add_argument('reference', type=Path)
    parser.add_argument('--probe', default='target/release/examples/credibility')
    parser.add_argument('--level', required=True, type=float)
    parser.add_argument('--passes', required=True, type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--min-fraction', type=float, default=0.)
    mode.add_argument('--infer-islands', action='store_true', help='fit interval using export face count')
    parser.add_argument('--patches', type=Path, help='obscan_patches CSV in the same mm coordinates')
    args = vars(parser.parse_args())
    if args.pop('infer_islands'):
        if args.pop('patches') is not None:
            parser.error('island inference does not use marker coordinates')
        args.pop('min_fraction')
        result = infer_islands(**args)
    else:
        result = evaluate(**args)
    print(json.dumps(result, allow_nan=False))
