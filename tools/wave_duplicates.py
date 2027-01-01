"""Read-only duplicate accounting for archived IR payloads and camera points."""

import argparse
import hashlib
import struct
import zlib
from pathlib import Path

import numpy as np
import p3_pattern as p3


class Audit:
    def __init__(self):
        self.keys = set()
        self.payloads = set()
        self.previous = None
        self.count = self.empty = 0
        self.repeated_keys = self.repeated_payloads = self.adjacent = 0

    def add(self, key, payload):
        self.count += 1
        self.repeated_keys += key in self.keys
        self.keys.add(key)
        if payload:
            digest = hashlib.sha256(payload).digest()
            self.repeated_payloads += digest in self.payloads
            self.adjacent += digest == self.previous
            self.payloads.add(digest)
            self.previous = digest
        else:
            self.empty += 1
            self.previous = None

    def report(self, name):
        print(name, 'N empty repeated-id content adjacent', self.count, self.empty,
              self.repeated_keys, self.repeated_payloads, self.adjacent)


def point_key(points):
    # Compare complete XYZ multisets without quantization, preserving multiplicity.
    return points[np.lexsort(points.T)].tobytes()


def read(src, size):
    if size > 128*1024*1024:
        raise ValueError('oversized record')
    data = src.read(size)
    if len(data) != size:
        raise ValueError('short record')
    return data


def images(src):
    magic, version, flags = struct.unpack('<8sII', read(src, 16))
    if magic != b'RAPTRAW1' or (version, flags) not in ((1, 0), (2, 1)):
        raise ValueError('raw header')
    streams = {1: Audit(), 2: Audit()}
    while header := src.read(28):
        if len(header) != 28:
            raise ValueError('short header')
        seq, ts, size = struct.unpack_from('<IqI', header, 12)
        payload = read(src, size)
        if flags and zlib.crc32(payload, zlib.crc32(header)) != struct.unpack('<I', read(src, 4))[0]:
            raise ValueError('record CRC')
        if header[0] in streams:
            streams[header[0]].add((seq, ts), payload)
    return streams


def camera_frames(root, meta):
    folder = root / 'raw-stage-cache' / ('capture-'+meta['capture'])
    with (folder / 'raw-stage-cache.rptcache').open('rb') as src:
        if hashlib.file_digest(src, 'sha256').hexdigest() != meta['cache_sha256']:
            raise ValueError('wrong cache')
        src.seek(0)
        magic, version, records, length = struct.unpack('<8sII12xH', read(src, 30))
        if (magic, version) != (b'RAPTCACH', 1):
            raise ValueError('cache header')
        read(src, length)
        for _ in range(records):
            data = read(src, struct.unpack('<I', read(src, 4))[0])
            if zlib.crc32(data) != struct.unpack('<I', read(src, 4))[0]:
                raise ValueError('cache CRC')
            status, seg, seq, ts, hp, n = struct.unpack_from('<BII4xqBI', data)
            if status != 1:
                continue
            if not hp:
                raise ValueError('no pose')
            p = np.frombuffer(data, '<f4', n*3, 122).reshape(n, 3)
            yield (seg, seq, ts), p


def camera(root, meta, left):
    audit = Audit()
    unmatched = 0
    for (seg, seq, ts), p in camera_frames(root, meta):
        audit.add((seg, seq, ts), point_key(p))
        unmatched += (seq, ts) not in left.keys
    if audit.count != meta['accepted_frames']:
        raise ValueError('frame count')
    audit.report('camera')
    print('not in IR1', unmatched)


def matched_lags(frame, uv, line, view):
    """One short and one long revisit per anchor; never select by height."""
    from scipy.spatial import cKDTree

    tree = cKDTree(uv)
    frame = frame.astype(np.int64)
    result = [np.empty((0, 3), dtype=int)]
    for start in range(0, len(frame), 10000):
        anchors = np.arange(start, min(start+10000, len(frame)))
        hits = tree.query_ball_point(uv[anchors], .15)
        i = np.repeat(anchors, [len(row) for row in hits])
        j = np.concatenate(hits).astype(int)
        lag = abs(frame[i]-frame[j])
        angle = np.degrees(np.arccos(np.clip((view[i]*view[j]).sum(axis=1), -1, 1)))
        valid = (line[i] == line[j]) & (angle < 5) & (lag > 0) & ((lag <= 3) | (lag >= 50))
        i, j, angle, lag = (a[valid] for a in (i, j, angle, lag))
        distance = np.linalg.norm(uv[i]-uv[j], axis=1)
        # Unique key per anchor, radial bin and one-degree sight bin.
        key = i*100 + (distance/.025).astype(int)*10 + angle.astype(int)
        order = np.lexsort((j, distance, key))
        short = order[lag[order] <= 3]
        long = order[lag[order] >= 50]
        _, a, b = np.intersect1d(key[short], key[long], return_indices=True)
        left, right = short[a], long[b]
        _, first = np.unique(i[left], return_index=True)
        result.append(np.column_stack((i[left], j[left], j[right]))[first])
    return np.concatenate(result)


def coupling(directory, case):
    from wave_transfer import capture

    _, frame, h, uv, groups, view = capture(directory, case)
    anchor, short, long = matched_lags(frame, uv, groups['line'], view).T
    print('matched anchors / frames', len(anchor), len(np.unique(frame[anchor])))
    if len(anchor):
        ds = np.linalg.norm(uv[anchor]-uv[short], axis=1)
        dl = np.linalg.norm(uv[anchor]-uv[long], axis=1)
        # Longer intervals offer many more candidates even in a common bin.
        for tol in (.025, .002):
            keep = abs(ds-dl) < tol
            print('distance tolerance [mm], anchors', tol, keep.sum())
            if keep.any():
                for name, other in [('short', short), ('long', long)]:
                    delta = 1000*(h[anchor[keep]]-h[other[keep]])
                    print(name, 'absolute median / P95 and RMS [um]',
                          np.percentile(abs(delta), [50, 95]), np.sqrt(np.mean(delta**2)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--coupling', action='store_true')
    args = parser.parse_args()
    directory = args.root
    for case in p3.cases(directory):
        print(case['capture'])
        path = directory / 'reference' / f"capture-346570-{case['capture']}.raptor-raw"
        with path.open('rb') as src:
            if hashlib.file_digest(src, 'sha256').hexdigest() != case['raw_sha256']:
                raise ValueError('wrong recording')
            src.seek(0)
            ir = images(src)
        for stream, audit in ir.items():
            audit.report('IR'+str(stream))
        camera(directory, case, ir[1])
        if args.coupling:
            coupling(directory, case)
