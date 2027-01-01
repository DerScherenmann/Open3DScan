"""Read a closed OBMC volume. Export zero crossings, NOT raw frames or a mesh.
Coordinates: fixed (-y,x,z) convention in mm. No registration or hole filling.
"""
import argparse
import json
from pathlib import Path
import struct

import numpy as np
from scipy.spatial import cKDTree
from obscan_model import read_model

MAGIC = b'OBScanLOFBigEndian\x01\x00\xff\xaf'
BLOCK = np.dtype([('key', '<i4', 3), ('s', '<f4', 512), ('w', '<f4', 512), ('id', '<u4', 512)])


def load(path):
    with path.open('rb') as stream:
        header = stream.read(30)
        if len(header) != 30 or not header.startswith(MAGIC):
            raise ValueError('unsupported OBMC header')
        pitch, count = struct.unpack_from('<fI', header, 22)
        if not (0 < count <= 100000 and .00001 <= pitch <= .01
                and path.stat().st_size == 30 + count*BLOCK.itemsize):
            raise ValueError('invalid volume size or pitch')
        data = np.fromfile(stream, BLOCK, count=count)
        if len(data) != count or stream.read(1):
            raise ValueError('incomplete volume')
    if len(np.unique(data['key'], axis=0)) != count:
        raise ValueError('duplicate block')
    for i in range(0, count, 2048):
        s, w = (data[field][i:i+2048] for field in ('s', 'w'))
        # Both empty codes occur in the same volume. Canonicalize only the
        # in-memory copy; the zero-weight invariant below applies to both.
        s[s == 99999] = 999
        if (not np.isfinite(w).all() or not np.isfinite(s).all() or (w < 0).any()
                or np.any((s == 999) != (w == 0)) or np.any((s != 999) & (abs(s) > 1.00001))):
            raise ValueError('unsupported distance or weight field')
    return data, pitch*1000


def _edges(data, pitch, need_neighbors=False):
    keys = data['key'].astype(np.int64)
    lookup = {tuple(k): i for i, k in enumerate(keys)}
    s = data['s']
    cells = np.arange(512)
    coords = np.column_stack((cells % 8, cells//8 % 8, cells//64))
    adjacent = {}
    if need_neighbors:
        for j, unit in enumerate(np.eye(3, dtype=int)):
            for sign in (-1, 1):
                adjacent[j, sign] = np.array([lookup.get(tuple(k), -1) for k in keys+sign*unit])
    for axis, stride in enumerate((1, 8, 64)):
        step = np.eye(3, dtype=int)[axis]
        neighbors = np.array([lookup.get(tuple(k), -1) for k in keys+step])
        border = coords[:, axis] == 7
        for start in range(0, len(keys), 1024):
            a = s[start:start+1024]
            b = np.full_like(a, 999)
            b[:, ~border] = a[:, cells[~border]+stride]
            other = neighbors[start:start+len(a)]
            good = other >= 0
            b[np.ix_(good, border)] = s[np.ix_(other[good], cells[border]-7*stride)]
            row, col = np.where((a != 999) & (b != 999) & ((a < 0) != (b < 0)))
            if not len(row):
                continue
            left = a[row, col].astype(float)
            xyz = 8*keys[start+row] + coords[col] + .5
            xyz[:, axis] += left / (left - b[row, col])
            yield xyz[:, [1, 0, 2]] * [-pitch, pitch, pitch], start+row, col, adjacent, axis


def crossings(data, pitch):
    for xyz, _, _, _, _ in _edges(data, pitch):
        yield xyz


def cube_anchor(col, axis):
    """First incident cube in local raster order, without wrapping at seams."""
    anchor = col.copy()
    for j, stride in enumerate((1, 8, 64)):
        if j != axis:
            anchor -= stride * (col // stride % 8 != 0)
    return anchor


def oriented(data, pitch, min_weight, *, tag_source='lower'):
    """Explicit candidate rule, not a reconstruction of actual per-frame poses."""
    if tag_source not in ('lower', 'block-cube'):
        raise ValueError('unsupported tag source')
    if not np.isfinite(min_weight) or min_weight < 0:
        raise ValueError('invalid lower-endpoint weight')
    counts = dict(crossings=0, below_weight=0, missing_neighbors=0, zero_gradient=0)
    chunks = []
    for xyz, row, col, adjacent, axis in _edges(data, pitch, True):
        counts['crossings'] += len(row)
        if counts['crossings'] > 8000000:
            raise ValueError('point budget exceeded')
        enough = data['w'][row, col] >= min_weight
        counts['below_weight'] += int((~enough).sum())
        row, col, xyz = row[enough], col[enough], xyz[enough]
        valid = np.ones(len(row), dtype=bool)
        gradient = np.zeros_like(xyz)
        for j, stride in enumerate((1, 8, 64)):
            for sign in (-1, 1):
                seam = col//stride % 8 == (0 if sign < 0 else 7)
                block = np.where(seam, adjacent[j, sign][row], row)
                cell = col + np.where(seam, -7, 1)*stride*sign
                sample = data['s'][block.clip(min=0), cell]
                valid &= (block >= 0) & (sample != 999)
                gradient[:, j] += sign*sample
        counts['missing_neighbors'] += int((~valid).sum())
        length = np.linalg.norm(gradient, axis=1)
        counts['zero_gradient'] += int((valid & (length == 0)).sum())
        valid &= length > 0
        normal = gradient[valid][:, [1, 0, 2]] * [-1, 1, 1] / length[valid, None]
        source = col[valid] if tag_source == 'lower' else cube_anchor(col[valid], axis)
        tags = data['id'][row[valid], source]
        if np.any(tags > 2**24):
            raise ValueError('tag outside exact f32 integer range')
        chunks.append(np.column_stack((xyz[valid], tags, normal)))
    points = np.vstack(chunks) if chunks else np.empty((0, 7))
    return points, dict(counts, emitted=len(points), min_weight=min_weight, tag_source=tag_source)


def distances(a, b):
    d = cKDTree(b).query(a, workers=4)[0]
    return dict(n=len(a), within_0_0001=int((d <= .0001).sum()),
                median_mm=float(np.median(d)), p95_mm=float(np.quantile(d, .95)), max_mm=float(d.max()))


def run(path, model=None, output=None):
    data, pitch = load(path)
    chunks = []
    total = 0
    for part in crossings(data, pitch):
        total += len(part)
        if total > 8000000:
            raise ValueError('point budget exceeded')
        chunks.append(part)
    if not chunks:
        raise ValueError('no observed zero crossings')
    points = np.vstack(chunks)
    result = dict(blocks=len(data), pitch_mm=pitch, observed=int((data['w'] > 0).sum()),
                  crossings=len(points), max_tag=int(data['id'].max()))
    if model is not None:
        with model.open('rb') as stream:
            vertices, _ = read_model(stream)
        ref = vertices[:, :3]
        result.update(model_to_volume=distances(ref, points), volume_to_model=distances(points, ref))
    if output is not None:
        with output.open('xb') as stream:
            stream.write(('ply\nformat binary_little_endian 1.0\ncomment OBMC zero crossings mm\n'
                          f'element vertex {len(points)}\nproperty float x\nproperty float y\n'
                          'property float z\nend_header\n').encode('ascii'))
            points.astype('<f4').tofile(stream)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--model', type=Path)
    parser.add_argument('--output', type=Path)
    print(json.dumps(run(**vars(parser.parse_args()))))
