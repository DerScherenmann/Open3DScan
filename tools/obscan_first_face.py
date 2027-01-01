"""Compare first vs last vs mean face normals on complete block-interior cubes.
The model is used only for scoring. No adjustment of pose or winding.
"""
import argparse
import json
from pathlib import Path

import igl
import numpy as np
from scipy.spatial import cKDTree
from obscan_lom import load
from obscan_model import read_model


def unit(n):
    length = np.linalg.norm(n, axis=1, keepdims=True)
    return np.divide(n, length, out=np.full_like(n, np.nan, dtype=float), where=length > 0)


def face_normals(x, f):
    a, b, c = x[f].transpose(1, 0, 2)
    return unit(np.cross(b-a, c-a))


def first_normals(x, f):
    vertex, offset = np.unique(f.ravel(), return_index=True)
    result = np.full((len(x), 3), np.nan)
    result[vertex] = face_normals(x, f)[offset//3]
    return result


def local_vertices(data, pitch, edges, f):
    """Use libigl's packed edge indices, not rounded mesh coordinates."""
    keys = np.empty(len(edges), dtype=np.uint64)
    keys[list(edges.values())] = list(edges.keys())
    a, b = (keys & 0xffffffff).astype('i8'), (keys >> 32).astype('i8')
    width = 9 if data['s'].shape[1] == 729 else 8
    stride = np.array([1, width, width**2])
    block = a//width**3
    if np.any(block != b//width**3) or not np.isin(b-a, stride).all():
        raise ValueError('expected block-interior grid edges')
    local = a[:, None] // stride % width
    step = (b-a)[:, None] == stride
    s = data['s'].ravel()
    t = s[a] / (s[a] - s[b])
    h = np.float32(pitch*.001)
    origin = data['key'][block].astype('f') * (np.float32(8)*h)
    start = origin + (local.astype('f') + np.float32(.5))*h
    xyz = start + step * t[:, None] * h
    # Infer cube from all three edges of the first incident triangle.
    _, first = np.unique(f.ravel(), return_index=True)
    if len(first) != len(edges):
        raise ValueError('unreferenced grid edge')
    corner = local[f].min(axis=1)[first//3]
    tags = data['id'][block, corner @ [1, 8, 64]]
    result = xyz[:, [1, 0, 2]] * np.array([-1, 1, 1], dtype='f'), tags
    return (*result, (local < 8).all(axis=1)) if width == 9 else result


def interior(data, pitch, cube_peak=0):
    w = 9 if data['s'].shape[1] == 729 else 8
    cell = np.arange(w**3)
    grid = cell[:, None] // [1, w, w*w] % w
    ids = cell[(grid < w-1).all(1)][:, None] + np.array([0, 1, w+1, w]*2) + np.repeat([0, w*w], 4)
    s = data['s'][:, ids]
    block, cube = np.where((s.min(2) < 0) & (s.max(2) >= 0) & (s.max(2) < 999))
    if cube_peak:
        keep = data['w'][block[:, None], ids[cube]].max(axis=1) >= cube_peak
        block, cube = block[keep], cube[keep]
    if not len(block):
        return None
    cells = ids[cube] + w**3*block[:, None]
    xyz = ((data['key'].astype(float)[:, None, :]*8 + grid + .5)*pitch).reshape(-1, 3)
    v, f, edges = igl.marching_cubes(data['s'].ravel().astype(float), xyz, cells.astype('i8'))
    return v[:, [1, 0, 2]] * [-1, 1, 1], f, edges


def positive_halo(part, data, lookup, weights=False):
    grid = np.arange(729)[:, None] // [1, 9, 81] % 9
    field = np.full((len(part), 729), 999, dtype='f')
    weight = np.zeros_like(field) if weights else None
    for delta in np.ndindex(2, 2, 2):
        cols = np.flatnonzero((grid//8 == delta).all(axis=1))
        keys = part['key'].astype('i8') + delta
        rows = np.array([lookup.get(tuple(k), -1) for k in keys])
        ok = rows >= 0
        src = np.ix_(rows[ok], (grid[cols] % 8) @ [1, 8, 64])
        field[np.ix_(ok, cols)] = data['s'][src]
        if weights:
            weight[np.ix_(ok, cols)] = data['w'][src]
    return dict(key=part['key'], s=field, id=part['id'], w=weight)


def batches(data, pitch, size, halo=False, cube_peak=0):
    if not np.isfinite(cube_peak) or cube_peak < 0:
        raise ValueError('invalid cube peak threshold')
    if not 1 <= size <= 4000:
        raise ValueError('expected 1..4000 blocks per batch')
    lookup = {tuple(k): i for i, k in enumerate(data['key'])} if halo else None
    for offset in range(0, len(data), size):
        part = data[offset:offset+size]
        if halo:
            part = positive_halo(part, data, lookup, weights=cube_peak > 0)
        mesh = interior(part, pitch, cube_peak)
        if mesh is None:
            continue
        x, f, edges = mesh
        local, tags, *mask = local_vertices(part, pitch, edges, f)
        owner = mask[0] if halo else slice(None)
        yield x[owner], first_normals(local, f)[owner], tags[owner]


def full_volume(path, model, blocks, halo=False, cube_peak=0):
    data, pitch = load(path)
    with model.open('rb') as stream:
        ref, intensity = read_model(stream)
    tree = cKDTree(ref[:, :3])
    seen = np.zeros(len(ref), dtype=bool)
    report = dict(blocks=len(data), reference=len(ref), candidates=0, matched=0,
                  tag_equal=0, joint_001=0, joint_1e6=0, undefined=0)
    report['halo'] = halo
    report.update(cube_peak=cube_peak, outside_bbox=0, beyond_5mm=0)
    low, high = tree.mins - .0001, tree.maxes + .0001
    for x, n, tags in batches(data, pitch, blocks, halo, cube_peak):
        dist, i = tree.query(x, distance_upper_bound=.0001)
        good = np.isfinite(dist)
        # Model bounds are a diagnostic only, never an extraction mask.
        report['outside_bbox'] += int(((x < low) | (x > high)).any(axis=1).sum())
        far = tree.query(x[~good], distance_upper_bound=5.)[0]
        report['beyond_5mm'] += int(np.isinf(far).sum())
        j = i[good]
        seen[j] = True
        same = tags[good] == intensity[j]
        error = np.linalg.norm(n[good] - ref[j, 3:], axis=1)
        report['candidates'] += len(x)
        report['matched'] += len(j)
        report['tag_equal'] += int(same.sum())
        report['undefined'] += int((~np.isfinite(n).all(axis=1)).sum())
        report['joint_001'] += int((same & (error <= .001)).sum())
        report['joint_1e6'] += int((same & (error <= 1e-6)).sum())
    report['distinct_reference_hits'] = int(seen.sum())
    return report


def evaluate(path, model, blocks):
    if not 1 <= blocks <= 4000:
        raise ValueError('expected 1..4000 blocks')
    data, pitch = load(path)
    sample = data[:blocks]
    mesh = interior(sample, pitch)
    if mesh is None:
        raise ValueError('no complete crossing cubes in sample')
    x, f, edges = mesh
    local, tags = local_vertices(sample, pitch, edges, f)
    with model.open('rb') as stream:
        ref, intensity = read_model(stream)
    dist, i = cKDTree(ref[:, :3]).query(x)
    good = dist <= .0001
    target = ref[i[good], 3:]
    report = dict(blocks=len(sample), candidates=len(x), matched=int(good.sum()))
    tag_ok = tags[good] == intensity[i[good]]
    report['first_cube_tag'] = int(tag_ok.sum())
    local_n = first_normals(local, f)
    report['joint_local_001'] = int((tag_ok & (np.linalg.norm(local_n[good]-target, axis=1) <= .001)).sum())
    mean = np.zeros_like(x)
    normals = face_normals(x, f)
    for col in f.T:
        np.add.at(mean, col, normals)
    for name, n in [('local', local_n), ('first', first_normals(x, f)), ('last', first_normals(x, f[::-1])),
                    ('mean', unit(mean)), ('first_f32_m', first_normals((x*.001).astype('f'), f))]:
        error = np.linalg.norm(n[good] - target, axis=1)
        report[name] = {str(t): int((error <= t).sum()) for t in (1e-6, 1e-4, .001)}
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('--blocks', type=int, default=4000)
    parser.add_argument('--all-blocks', action='store_true', help='use --blocks as batch size')
    parser.add_argument('--halo', action='store_true', help='include positive block seams with --all-blocks')
    parser.add_argument('--cube-peak', type=float, default=0,
                        help='experiment: minimum largest corner weight before meshing (0: off)')
    args = parser.parse_args()
    if (args.halo or args.cube_peak) and not args.all_blocks:
        parser.error('--halo and --cube-peak require --all-blocks')
    print(json.dumps(full_volume(args.path, args.model, args.blocks, args.halo, args.cube_peak)
                     if args.all_blocks else evaluate(args.path, args.model, args.blocks)))
