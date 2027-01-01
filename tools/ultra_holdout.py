"""Held-out registered laser points to whole mesh, without ICP or distance clipping.
Run after ultra_detail --whole ... --omit-zero-area --holdout-from=SEQ.
Requires numpy and libigl. Correlated poses: consistency, not absolute accuracy.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import zlib

import igl
import numpy as np


def observations(path, cut):
    for seq, world, _ in registered_views(path, cut):
        yield seq, world


def registered_views(path, cut):
    with path.open('rb') as f:
        magic, version, records, _, _, name = struct.unpack('<8sIIQIH', f.read(30))
        if magic != b'RAPTDERV' or version != 3:
            raise ValueError('expected Derived v3')
        f.read(name)
        seen = set()
        for _ in range(records):
            kind, size = struct.unpack('<BI', f.read(5))
            if kind != 1 or size > 64 << 20:
                raise ValueError('invalid record')
            p = f.read(size)
            if zlib.crc32(p) != struct.unpack('<I', f.read(4))[0]:
                raise ValueError('bad CRC')
            seq, = struct.unpack_from('<I', p)
            count, flags = struct.unpack_from('<IB', p, 64)
            if flags != 4 or seq in seen or count > 1200000:
                raise ValueError('expected unique laser frames')
            seen.add(seq)
            reg = p[69 + 12 * count + 44]
            if seq < cut or not reg:
                continue
            pose = np.frombuffer(p, '<f4', 12, 12).astype(float).reshape(4, 3)
            xyz = np.frombuffer(p, '<f4', count * 3, 69).reshape(-1, 3)
            world = xyz @ pose[:3] + pose[3]
            if reg not in (1, 2) or not np.isfinite(world).all() or not count:
                raise ValueError('invalid registered measurement')
            yield seq, world, pose[3].copy()
        if f.read(1):
            raise ValueError('unexpected trailing bytes')


def report(dist):
    return dict(n=len(dist), median_mm=float(np.median(dist)),
                p95_mm=float(np.quantile(dist, .95)),
                hits={str(t): int((dist <= t).sum()) for t in (.05, .1, .2, .5)})


def first_depth_errors(vertices, faces, origins, points):
    """Signed first-hit range minus measured range in mm; NaN means missed ray."""
    if origins.shape != points.shape or points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('invalid ray dimensions')
    direction = points - origins
    ranges = np.linalg.norm(direction, axis=1)
    if not np.isfinite(ranges).all() or np.any(ranges <= 0):
        raise ValueError('invalid measurement rays')
    tree = igl.AABB()
    tree.init(vertices, faces)
    ids, depth, _ = tree.intersect_ray_first(vertices, faces, origins, direction / ranges[:, None])
    hit = ids >= 0
    if not np.isfinite(depth[hit]).all() or np.any(depth[hit] < 0):
        raise ValueError('invalid first hit')
    return np.where(hit, depth - ranges, np.nan)


def depth_report(errors):
    if np.isinf(errors).any():
        raise ValueError('invalid range error')
    return dict(n=len(errors), miss=int(np.isnan(errors).sum()),
                hits={str(t): int((np.abs(errors) <= t).sum()) for t in (.05, .1, .2, .5)},
                **{'early_0.5': int((errors < -.5).sum()), 'late_0.5': int((errors > .5).sum())})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('derived', type=Path)
    parser.add_argument('cut', type=int)
    parser.add_argument('motion_end', type=int, help='exclusive frame sequence')
    parser.add_argument('meshes', type=Path, nargs='+')
    parser.add_argument('--first-hit', action='store_true',
                        help='compare visible range along measured rays instead of nearest surface')
    args = parser.parse_args()
    with args.derived.open('rb') as f:
        digest = hashlib.file_digest(f, 'sha256').hexdigest()
    frames = list(registered_views(args.derived, args.cut))
    points = np.vstack([p for _, p, _ in frames])
    moving = np.concatenate([np.full(len(p), seq < args.motion_end) for seq, p, _ in frames])
    if args.first_hit:
        origins = np.vstack([np.broadcast_to(o, p.shape) for _, p, o in frames])
    for path in args.meshes:
        with path.open('rb') as f:
            header = f.readline(1024).decode().strip()
        if f'SHA256 {digest} holdout_from=Some({args.cut}) ' not in header or not header.endswith('region=None'):
            raise ValueError('mesh archive, scope or split mismatch')
        vertices, faces = igl.read_triangle_mesh(str(path))
        if args.first_hit:
            d = first_depth_errors(vertices, faces, origins, points)
            summarize = depth_report
        else:
            sq, _, _ = igl.point_mesh_squared_distance(points, vertices, faces)
            d = np.sqrt(sq)
            if not np.isfinite(d).all():
                raise ValueError('invalid distances')
            summarize = report
        row = dict(header=header, cut=args.cut, motion_end=args.motion_end,
                   frames=len(frames), all_registered=summarize(d))
        if args.first_hit:
            row['metric'] = 'first_hit_range_mm'
        if moving.any():
            row['motion'] = summarize(d[moving])
        print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
