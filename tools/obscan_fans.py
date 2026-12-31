"""Read-only test of centroid interpolation on oriented triangle fans, not RAW."""
import argparse
import json
from pathlib import Path

import numpy as np
from obscan_mesh import load_cache_records


def measure(v, f, q, pitch, normals=None):
    if (not np.isfinite(pitch) or pitch <= 0 or v.shape != (len(q), 3)
            or q.ndim != 1 or not np.isfinite(v).all() or not np.isfinite(q).all()
            or f.shape != (len(f), 3) or not len(f) or f.dtype.kind not in 'iu'
            or f.min() < 0 or f.max() >= len(v)):
        raise ValueError('invalid fan input')
    # First screen by outgoing-neighbor centroid. Only then check each link
    # is one directed cycle: otherwise outgoing neighbors are not the ring.
    degree = np.bincount(f.ravel().astype(np.intp), minlength=len(v))
    delta = np.empty(v.shape, dtype=float)
    def residual(axis):
        total = sum(np.bincount(f[:, i], weights=axis[f[:, (i+1) % 3]], minlength=len(v))
                    for i in range(3))
        return total / degree.clip(1) - axis
    for j, axis in enumerate(v.T):
        delta[:, j] = residual(axis)
    err = np.linalg.norm(delta, axis=1)
    candidates = (degree >= 3) & ((err <= .005*pitch) | (abs(residual(q)) <= 1e-6))
    links = {}
    for i in range(3):
        for face in f[candidates[f[:, i]]]:
            c, a, b = map(int, np.roll(face, -i))
            links.setdefault(c, []).append((a, b))
    ids, means = [], []
    for c, pairs in links.items():
        succ = dict(pairs)
        if len(succ) != len(pairs) or c in succ:
            continue
        start = node = pairs[0][0]
        while node in succ:
            node = succ.pop(node)
        if not succ and node == start:
            ids.append(c)
            means.append(q[[a for a, _ in pairs]].mean(dtype=float))
    ids = np.asarray(ids, dtype=np.intp)
    means = np.asarray(means)
    score = abs(q[ids]-means) <= 1e-6
    geom = err[ids] <= .005*pitch
    match = score & geom
    displaced = ids[score & ~geom]
    def aligned(indices):
        if normals is None:
            return None
        if normals.shape != v.shape or not np.isfinite(normals).all():
            raise ValueError('invalid normals')
        n = normals[indices].astype(float)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        d = delta[displaced]
        tangent = d - (n*d).sum(axis=1, keepdims=True)*n
        return int((np.linalg.norm(tangent, axis=1) <= .005*pitch).sum())
    return dict(vertices=len(v), candidates=len(links), closed=len(ids), geometry=int(geom.sum()),
                score=int(score.sum()), normal_only=aligned(displaced),
                normal_control=aligned((displaced+1333) % len(q)),
                both=int(match.sum()), shifted=int((abs(q[(ids[geom]+1333) % len(q)]-means[geom]) <= 1e-6).sum()),
                both_faces_incident=int(degree[ids[match]].sum()),
                degree_histogram=np.bincount(degree[ids[match]]).tolist())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pitch', type=float)
    parser.add_argument('cache', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.cache:
        data, faces = load_cache_records(path)
        report = measure(data[:, :3].astype(np.float32)*np.float32(1000), faces,
                         data[:, 3], args.pitch, data[:, 4:])
        print(json.dumps(dict(cache=path.name, **report)))
