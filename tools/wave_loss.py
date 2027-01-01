"""Offline audit of 0.50 mm Surface Nets losses; never alter scan geometry."""

import struct
from collections import Counter
from itertools import product

import numpy as np


def edge(tri):
    # The three dual cells share one primal edge. Reject grid-boundary ambiguity.
    v = tri / 0.5 - 0.5
    if np.any(v == np.floor(v)):
        return None
    cells = np.floor(v).astype(int)
    span = np.ptp(cells, axis=0)
    if sorted(span) != [0, 1, 1] or len(set(map(tuple, cells))) != 3:
        return None
    lo = cells.max(0)
    return tuple(lo), tuple(lo + (span == 0))


def status(ends, lookup):
    a, b = map(lookup, ends)
    if a is None or b is None:
        return 'endpoint'
    if (a < 0) == (b < 0):
        return 'same_sign'
    # Four incident cells require all 3 x 3 x 2 samples.
    axes = [range(i-1, i+2) if i == j else (i, j) for i, j in zip(*ends)]
    if any(lookup(k) is None for k in product(*axes)):
        return 'ring'
    return 'crossing'


def field(path):
    with path.open('rb') as f:
        magic, pitch, _, _, _, count = struct.unpack('<8sffIQI', f.read(32))
    if magic != b'TSDFRAW1' or pitch != 0.5:
        raise ValueError('expected 0.50 mm TSDFRAW1')
    # scan-slam tsdf/persistence.rs: x fastest within an 8-cube, packed LE.
    vox = np.dtype([('sdf', '<f4'), ('weight', '<f4'), ('skip', 'V20'),
                    ('obs', '<u2'), ('views', '<u4'), ('synthetic', 'u1')])
    chunk = np.dtype([('key', '<i4', 3), ('data', vox, (8, 8, 8))])
    chunks = np.memmap(path, dtype=chunk, mode='r', shape=(count,), offset=32)
    index = {tuple(k): i for i, k in enumerate(chunks['key'])}

    def lookup(key):
        i = index.get(tuple(x // 8 for x in key))
        if i is None:
            return None
        x, y, z = key
        v = chunks['data'][i, z % 8, y % 8, x % 8]
        if v['synthetic']:
            raise ValueError('unexpected synthetic patch')
        return v['sdf'] if v['weight'] >= 1 and v['obs'] >= 1 else None

    return lookup


def nearest(key, probes, load):
    # Independent exhaustive projected bounds, without centroid or height cutoff.
    tri = load(key)[np.fromfile(key + '.tri', '<u4').reshape(-1, 3)]
    low, high = tri.min(1).T, tri.max(1).T
    for x, y, z in probes:
        candidates = tri[(low[0] <= x) & (x <= high[0]) & (low[2] <= z) & (z <= high[2])]
        best, face = np.inf, None
        for t in candidates:
            a, b, c = t[:, [0, 2]]
            mat = np.stack((b-a, c-a), axis=1)
            if abs(np.linalg.det(mat)) < 1e-10:
                continue
            s, r = np.linalg.solve(mat, [x, z] - a)
            dy = abs(np.dot([1-s-r, s, r], t[:, 1]) - y)
            if min(s, r, 1-s-r) >= 0 and dy < best:
                best, face = dy, t
        yield best, face


def match_surface(point, reference, triangles, radius):
    """Finite triangle distance plus intersections along the old normal, in mm."""
    normal = np.cross(reference[1]-reference[0], reference[2]-reference[0])
    normal = normal / np.linalg.norm(normal)
    near = compatible = np.inf
    hits = []
    for tri in triangles:
        a, b, c = tri - point
        n = np.cross(b-a, c-a)
        length = np.linalg.norm(n)
        if length < 1e-10:
            continue
        n /= length
        cosine = n @ normal
        start = tri - point
        edges = np.roll(start, -1, axis=0) - start
        # All three half-spaces contain the perpendicular foot iff they
        # contain the query when extended parallel to the triangle normal.
        inward = np.cross(n, edges)
        offsets = (inward*start).sum(1)
        if np.all(offsets <= 1e-10):
            distance = abs(n @ a)
        else:
            t = np.clip(-(start*edges).sum(1)/(edges*edges).sum(1), 0, 1)
            distance = np.linalg.norm(start + t[:, None]*edges, axis=1).min()
        near = min(near, distance)
        if cosine >= 0.8:
            compatible = min(compatible, distance)
        if abs(cosine) > 1e-10:
            along = (n @ a) / cosine
            if abs(along) <= radius and np.all(inward @ (along*normal) >= offsets-1e-10):
                hits.append((along, cosine))
    if hits and max(h[0] for h in hits)-min(h[0] for h in hits) > 1e-6:
        return 'multiple', near
    if hits and min(h[1] for h in hits) >= 0.8:
        return 'normal', abs(hits[0][0])
    if compatible <= radius:
        return 'edge', compatible
    return ('angle' if near <= radius else 'absent'), near


def classifications(source, target, radius, samples=None, probes=None):
    """One directed check. Inspect every face center or a fixed area sample."""
    from scipy.spatial import cKDTree

    a, b, c = source.transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b-a, c-a), axis=1)
    valid = area >= 1e-10
    faces = source[valid]
    if samples is None:
        points = faces.mean(axis=1)
    else:
        rng = np.random.default_rng(210240)
        weights = area[valid]
        faces = faces[rng.choice(len(faces), samples, p=weights/weights.sum())]
        bary = rng.dirichlet(np.ones(3), size=samples)
        points = (faces*bary[:, :, None]).sum(axis=1)
    if probes is not None:
        a, b, c = faces.transpose(1, 0, 2)
        n = np.cross(b-a, c-a)
        probes.extend(zip(points, n/np.linalg.norm(n, axis=1)[:, None], strict=True))
    if not len(target):
        return ['absent'] * len(points)
    centers = target.mean(1)
    extent = np.linalg.norm(target-centers[:, None], axis=2).max()
    index = cKDTree(centers)
    labels = []
    for p, face in zip(points, faces, strict=True):
        candidates = target[index.query_ball_point(p, extent+radius+1e-8)]
        # Conservative bounding boxes avoid testing distant triangles.
        close = ((candidates.min(1) <= p+radius) & (candidates.max(1) >= p-radius)).all(1)
        kind, _ = match_surface(p, face, candidates[close], radius)
        labels.append(kind)
    return labels


def compare_meshes(source, target, radius):
    return Counter(classifications(source, target, radius))


def transitions(baseline, comparison):
    return Counter(b if a == 'normal' else 'source_unclear'
                   for a, b in zip(baseline, comparison, strict=True))


def bidirectional(root, oracle=False):
    meshes = {}
    for n in (210, 240):
        name = str(root / f'prefix_{n}')
        vertices = np.fromfile(name, '<f4').reshape(-1, 3).astype(float)
        meshes[n] = vertices[np.fromfile(name + '.tri', '<u4').reshape(-1, 3)]
    for i, j in ((210, 240), (240, 210)):
        probes = []
        baseline = classifications(meshes[i], meshes[i], 0.25, samples=2048, probes=probes)
        other = classifications(meshes[i], meshes[j], 0.25, samples=2048)
        print(i, 'self', Counter(baseline), '->', j, transitions(baseline, other))
        if oracle:
            labels = {'normal': 'Match', 'edge': 'Nearby', 'absent': 'Missing',
                      'multiple': 'Multiple', 'angle': 'Angle'}
            with (root / f'oracle_{i}.txt').open('x') as out:
                for (p, n), a, b in zip(probes, baseline, other, strict=True):
                    print(*p, *n, labels[b] if a == 'normal' else 'SourceUnclear', file=out)


def score(root, q, sample, load, control=None):
    old, new = [str(root / f'prefix_{n}') for n in (210, 240)]
    h, k = [sample(name, q, 1, synthetic=True)[0] for name in (old, new)]
    lost = np.isfinite(h) & ~np.isfinite(k)
    before, after = [field(root / f'field_{n}') for n in (210, 240)]
    counts = Counter()
    regained = Counter()
    recovered = np.zeros(lost.sum(), dtype=bool)
    if control is not None:
        for name in ('raw', 'frames', 'live', 'prefix_210', 'prefix_210.tri'):
            if (control / name).read_bytes() != (root / name).read_bytes():
                raise ValueError(f'different control: {name}')
        alt = str(control / 'prefix_240')
        recovered = np.isfinite(sample(alt, q[lost], 1, synthetic=True)[0])
    # Confirm that retained crossings still emit both triangles after welding.
    mesh = load(new)[np.fromfile(new + '.tri', '<u4').reshape(-1, 3)]
    centers = mesh.mean(1)
    checked = set()
    from scipy.spatial import cKDTree
    index = cKDTree(centers)
    extent = np.linalg.norm(mesh-centers[:, None], axis=2).max()
    diagnostics = {r: Counter() for r in (0.25, 0.50)}
    distances = {r: [] for r in diagnostics}
    probes = iter(q[lost])
    faces = nearest(old, q[lost], load)
    later = nearest(new, q[lost], load)
    for expected, (height, tri), (dy, _), back in zip(
        h[lost], faces, later, recovered, strict=True
    ):
        np.testing.assert_allclose(height, abs(expected), atol=1e-8)
        ends = edge(tri)
        cause = 'ambiguous'
        if ends is not None:
            if status(ends, before) != 'crossing':
                raise ValueError('cannot confirm source edge')
            cause = status(ends, after)
        hit = 'miss' if np.isinf(dy) else 'outside' if dy >= 0.6 else 'search_error'
        counts[cause, hit] += 1
        point = next(probes).copy()
        point[1] += expected
        candidates = mesh[index.query_ball_point(point, extent + max(diagnostics) + 1e-8)]
        for radius, counter in diagnostics.items():
            kind, distance = match_surface(point, tri, candidates, radius)
            counter[cause, kind] += 1
            if kind == 'normal':
                distances[radius].append(distance)
        if back:
            regained[cause] += 1
        if cause == 'crossing' and ends not in checked:
            near = mesh[(abs(centers - (np.mean(ends, axis=0)+0.5)*0.5) <= 0.51).all(1)]
            if sum(edge(t) == ends for t in near) != 2:
                raise ValueError('retained crossing without two confirmed triangles')
            checked.add(ends)
    for radius, counter in diagnostics.items():
        totals = Counter()
        for (_, kind), count in counter.items():
            totals[kind] += count
        print('3D', radius, totals, sorted(counter.items()))
        if distances[radius]:
            print('normal median/p95 mm', np.percentile(distances[radius], [50, 95]))
    print('retained edges', len(checked), 'recovered in control', regained)
    print('210->240 lost probes', lost.sum(), sorted(counts.items()))


if __name__ == '__main__':
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('progress_dir', type=Path)
    parser.add_argument('--oracle', action='store_true', help='write private Rust comparison fixtures')
    args = parser.parse_args()
    bidirectional(args.progress_dir, args.oracle)
