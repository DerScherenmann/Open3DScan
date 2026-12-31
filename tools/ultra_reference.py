"""Secondary oriented ASC reconstruction control; not matched scans or a metrology test.

From repository root, with numpy, scipy and libigl installed:
  cargo build --release --locked --offline -p scan-slam --lib
  rustc --edition 2024 -O tools/ultra_reference.rs -L dependency=target/release/deps \
    --extern scan_slam=target/release/libscan_slam.rlib -o "$TMPDIR/probe"
  python -B tools/ultra_reference.py INPUT.asc INPUT.stl "$TMPDIR/probe" NEW_DIR

Surface Nets, unit observation weights, no camera rays or masks.
Only --patch-control-mm adds diagnostic faces using ASC evidence.
Only the explicit --jacobi-control variant smooths; not a vendor implementation.
ASC radius 6 mm, evaluation radius 4 mm. Distances are area-weighted triangle
centroid to mesh, not exact area coverage. Cycles can be island rims or holes.
"""
import argparse
import csv
import io
import json
from collections import defaultdict
from pathlib import Path
import subprocess

import numpy as np
import fusion_curve as fc

ROWS = (0, 397199, 794398)


def percentile(pair, q):
    d, w = pair
    if not w.sum():
        return None
    order = np.argsort(d)
    return d[order[np.searchsorted(np.cumsum(w[order]), q * w.sum())]]


def boundary(mesh, center):
    # Weld equal positions, not approximate neighbors. Count incidences before ROI.
    x, t = np.unique(mesh.reshape(-1, 3), axis=0, return_inverse=True)
    t = t.reshape(-1, 3)
    a, b = t.ravel(), np.roll(t, -1, axis=1).ravel()
    base = max(1, len(x))
    code, count = np.unique(np.minimum(a, b) * base + np.maximum(a, b), return_counts=True)
    e = np.column_stack(divmod(code, base))
    inside = np.linalg.norm(x - center, axis=1) < 4
    interior = inside[e].all(axis=1)
    return x, e[count == 1], inside, int(np.sum(interior & (count > 2)))


def topology(data, original):
    x, free, inside, overfull = data
    selected = free[inside[free].all(axis=1)]
    graph = defaultdict(list)
    for i, j in free:
        graph[i].append(j)
        graph[j].append(i)
    # Distance to original boundary segments, not only to their endpoints.
    vertices, edges = original[:2]
    start = vertices[edges[:, 0]]
    v = vertices[edges[:, 1]] - start
    vv = np.maximum(np.sum(v*v, axis=1), 1e-30)

    def far(p):
        d = p - start
        t = np.clip(np.sum(d*v, axis=1) / vv, 0, 1)
        return np.all(np.sum((d - t[:, None]*v)**2, axis=1) > .25)

    cycles = remote = 0
    while graph:
        queue = [next(iter(graph))]
        group = []
        cycle = True
        while queue:
            i = queue.pop()
            if i in graph:
                group.append(i)
                neighbors = graph.pop(i)
                cycle &= len(neighbors) == 2 and inside[i]
                queue.extend(neighbors)
        if cycle and len(group) >= 3:
            cycles += 1
            remote += int(all(far(x[i]) for i in group))
    length = np.linalg.norm(x[selected[:, 0]] - x[selected[:, 1]], axis=1).sum()
    return dict(open=len(selected), overfull=overfull, mm=float(length), cycles=cycles, remote=remote)


def jacobi_control(mesh):
    """Independent diagnostic: uniform 1-ring, half step, fixed irregular edges."""
    from scipy.sparse import csr_matrix
    if not len(mesh):
        return mesh.copy()
    x, inverse = np.unique(mesh.reshape(-1, 3), axis=0, return_inverse=True)
    t = inverse.reshape(-1, 3)
    a, b = t.ravel(), np.roll(t, -1, axis=1).ravel()
    codes, counts = np.unique(np.minimum(a, b)*len(x) + np.maximum(a, b), return_counts=True)
    i, j = divmod(codes, len(x))
    edges = csr_matrix((np.ones(len(i)), (i, j)), shape=(len(x), len(x)))
    edges = edges + edges.T
    degree = np.asarray(edges.sum(axis=1)).ravel()
    active = degree >= 3
    irregular = (counts != 2) | (i == j)
    active[i[irregular]] = active[j[irregular]] = False
    for _ in range(10):
        mean = (edges @ x) / np.maximum(degree[:, None], 1.)
        x[active] = .5 * (x[active] + mean[active])
    return x[t]


def supported_patch(mesh, points, diameter, interpolate=False):
    """Diagnostic: choose a measured ASC vertex or an explicit interpolated center.

    No reference mesh, extrapolated centers or changes to existing coordinates.
    Not a general intersection test or a guarantee of watertightness.
    """
    if not len(mesh) or not len(points):
        return mesh.copy()
    x, inverse = np.unique(mesh.reshape(-1, 3), axis=0, return_inverse=True)
    t = inverse.reshape(-1, 3)
    a, b = t.ravel(), np.roll(t, -1, axis=1).ravel()
    codes, first, count = np.unique(np.minimum(a, b)*len(x) + np.maximum(a, b),
                                    return_index=True, return_counts=True)
    banned = set(np.column_stack(divmod(codes[count > 2], len(x))).ravel())
    graph = defaultdict(list)
    for k in first[count == 1]:
        graph[a[k]].append(k)
        graph[b[k]].append(k)
    tree = fc.cKDTree(points[:, :3])
    existing = fc.cKDTree(x)
    patches, consumed = [], set()
    while graph:
        todo = [next(iter(graph))]
        cycle, edges = True, []
        while todo:
            v = todo.pop()
            if v not in graph:
                continue
            pair = graph.pop(v)
            cycle &= v not in banned and len(pair) == 2 and sum(a[k] == v for k in pair) == 1
            for k in pair:
                if a[k] == v:
                    edges.append(k)
                todo.append(b[k] if a[k] == v else a[k])
        if not cycle or not 3 <= len(edges) <= 64:
            continue
        ids = np.asarray(edges)
        u, v = x[b[ids]], x[a[ids]]  # reverse each existing oriented edge
        if np.max(np.linalg.norm(u[:, None] - u, axis=2)) > diameter:
            continue
        center = u.mean(axis=0)
        adj = mesh[ids // 3]
        normals = np.cross(adj[:, 1]-adj[:, 0], adj[:, 2]-adj[:, 0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-20)
        axis = normals.sum(axis=0)
        axis /= max(np.linalg.norm(axis), 1e-20)
        if np.min(normals @ axis) < .85:
            continue
        near = tree.query_ball_point(center, diameter)
        if interpolate:
            # Require coplanar evidence surrounding the center, not just one side.
            q = points[near]
            offsets = q[:, :3] - center
            ok = (np.abs(q[:, 3:] @ axis) >= .9) & (np.abs(offsets @ axis) <= .02)
            delta = offsets[ok]
            if len(delta) < 3:
                continue
            tangent = np.cross(axis, np.eye(3)[np.argmin(np.abs(axis))])
            theta = np.sort(np.arctan2(delta @ np.cross(axis, tangent), delta @ tangent))
            if np.diff(np.r_[theta, theta[0] + 2*np.pi]).max() >= np.pi - 1e-6:
                continue
            candidates = [(None, center)]
        else:
            order = sorted(near, key=lambda i: (np.linalg.norm(points[i, :3]-center), i))
            candidates = [(i, points[i, :3]) for i in order if i not in consumed
                          and abs(points[i, 3:] @ axis) >= .9]
        for idx, p in candidates:
            if np.max(np.abs((u-p) @ axis)) > .02 or existing.query(p)[0] < 1e-6:
                continue
            fan = np.cross(v-u, p-u)
            # Strictly interior in projection, consistent with every adjacent face.
            if np.any(fan @ axis <= 1e-10) or np.any(
                    np.sum(fan*normals, axis=1) < .85*np.linalg.norm(fan, axis=1)):
                continue
            patches.append(np.stack([u, v, np.broadcast_to(p, u.shape)], axis=1))
            if idx is not None:
                consumed.add(idx)
            break
    return np.concatenate([mesh, *patches])


def recipes():
    for pitch in (.10, .05, .02):
        yield 'oriented', pitch, 0., round(3*pitch, 3)
        for radius in (.12, .16):
            yield 'V2-3h', pitch, radius, round(3*pitch, 3)
            yield 'Studio-support', pitch, radius, round(3*pitch, 3)
            yield 'V2-fixed', pitch, radius, .12


def summarize(key, pairs):
    forward, reverse, stats = zip(*pairs)
    f, r = fc.pool(forward), fc.pool(reverse)
    method, pitch, radius, band = key
    row = dict(method=method, pitch_mm=pitch, radius_mm=radius or None, band_mm=band,
               ref_faces=len(f[0]), out_faces=len(r[0]))
    for name, pair in [('ref_to_out', f), ('out_to_ref', r)]:
        for q in (50, 95):
            row[f'{name}_p{q}_mm'] = percentile(pair, q / 100)
    row.update({name: sum(s[name] for s in stats) for name in stats[0]})
    for tol, recall, precision, agreement in zip(fc.TOL, *fc.curve(f, r, fc.TOL).values()):
        yield dict(row, tolerance_mm=tol, completeness=recall, candidate_hit=precision, f1=agreement)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('asc', 'stl', 'probe', 'out'):
        parser.add_argument(arg, type=Path)
    parser.add_argument('--jacobi-control', action='store_true',
                        help='compare Studio support with ten pinned-boundary Jacobi steps')
    parser.add_argument('--patch-control-mm', type=float,
                        help='compare measured and interpolated ASC-supported fans (0..1 mm)')
    args = parser.parse_args()
    if args.patch_control_mm is not None and not 0 < args.patch_control_mm <= 1:
        parser.error('expected a positive diameter up to 1 mm')
    paths = [args.asc, args.stl, args.probe, Path(__file__), Path(fc.__file__)]
    hashes = [fc.digest(p) for p in paths]
    points = np.loadtxt(args.asc, ndmin=2)
    mesh = fc.load_stl(args.stl)
    fc.validate_pair(points, mesh)
    centers = points[list(ROWS), :3]
    if fc.cKDTree(centers).query_pairs(8):
        raise ValueError('Overlapping interiors')
    args.out.mkdir(parents=True, exist_ok=False)
    lo, hi = mesh.min(axis=1), mesh.max(axis=1)
    groups = defaultdict(list)
    patches, records = [], []
    for index, c in zip(ROWS, centers):
        ref = mesh[((lo <= c+6) & (hi >= c-6)).all(axis=1)]
        original = boundary(ref, c)
        p = points[np.linalg.norm(points[:, :3]-c, axis=1) <= 6]
        data = io.BytesIO()
        np.savetxt(data, p)
        patches.append(dict(row=index, points=len(p), reference=topology(original, original)))
        for key in recipes():
            if (args.jacobi_control or args.patch_control_mm) and (key[0] != 'Studio-support' or key[2] != .16):
                continue
            flags = ['--positive-support'] if key[0] == 'Studio-support' else []
            raw = subprocess.check_output([args.probe.resolve(), *flags, *map(str, key[1:])],
                                          input=data.getvalue(), timeout=180)
            candidate = np.frombuffer(raw, '<f4').reshape(-1, 3, 3).astype(float)
            if not np.isfinite(candidate).all():
                raise ValueError('Non-finite probe output')
            variants = [(key, candidate)]
            if args.jacobi_control:
                variants.append((('Jacobi-control', *key[1:]), jacobi_control(candidate)))
            if args.patch_control_mm:
                label = f'ASC-fan-{args.patch_control_mm:g}mm'
                variants.append(((label, *key[1:]), supported_patch(candidate, p, args.patch_control_mm)))
                label = f'Interpolated-fan-{args.patch_control_mm:g}mm'
                variants.append(((label, *key[1:]), supported_patch(
                    candidate, p, args.patch_control_mm, interpolate=True)))
            for key, candidate in variants:
                f = fc.distances(ref, candidate, c, 4)
                r = fc.distances(candidate, ref, c, 4)
                if not f[1].sum() or (len(r[0]) and r[0].max() >= 2):
                    raise ValueError('Empty reference or insufficient STL margin')
                pair = f, r, topology(boundary(candidate, c), original)
                groups[key].append(pair)
                records.extend(dict(row=index, **s) for s in summarize(key, [pair]))
                print(index, key, len(r[0]), flush=True)
    if hashes != [fc.digest(p) for p in paths]:
        raise RuntimeError('Input changed')
    pooled = [s for k, pairs in groups.items() for s in summarize(k, pairs)]
    for filename, rows in [('curve.csv', pooled), ('patches.csv', records)]:
        with (args.out / filename).open('x', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    summary = dict(asc_rows=len(points), stl_faces=len(mesh), patches=patches,
                   sha256=dict(zip(['asc', 'stl', 'probe', 'script', 'fusion_curve'], hashes)))
    (args.out / 'report.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
