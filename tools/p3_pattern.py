#!/usr/bin/env python3
"""Read-only P3 raw-stage diagnostics; lengths in mm."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import unittest
import zlib

import numpy as np


class Tests(unittest.TestCase):
    def test_world_half_open(self):
        p = np.array([[3., 4., 0.], [3., 3., 0.]])
        pose = np.array([0., 1., 0., -1., 0., 0., 0., 0., 1., 11., 12., 13.])
        w = world(p, pose)
        np.testing.assert_equal(w[0], [7, 15, 13])
        np.testing.assert_equal(crop(w, [7, 15, 13, 8, 16, 14]), [True, False])

    def test_reference_counts(self):
        for meta in cases(ROOT):
            w, near, frame, pose, label = load(ROOT, meta)
            result = analyze(meta['capture'], w, near, frame, pose, label)
            self.assertEqual(result['points'], {'20931299862': 14531, '21008802033': 12075}[meta['capture']])
            self.assertEqual(result['near'], 0)
            self.assertEqual(len(w), meta['masks']['all_accepted_points'])
            self.assertEqual(len(np.unique(frame)), meta['accepted_frames'])
            plane = meta['plane']
            h = (w - plane['center_mm']) @ plane['oriented_normal']
            self.assertEqual(int(((abs(h) < 3) & ~near & (label >= 0)).sum()),
                             meta['masks']['retained_before_cell_support'])

    def test_synthetic_cross(self):
        x = np.random.default_rng(42).uniform(-10, 10, (5000, 2))
        h = .2*np.cos(np.pi*(x[:, 0]+x[:, 1])) + .15*np.sin(np.pi*(x[:, 1]-x[:, 0]))
        p = np.column_stack((x, -h))
        uv, residual, normal = fit_plane(p)
        self.assertLess(normal[2], -.999)
        peaks = modes(uv, residual)
        np.testing.assert_allclose(peaks[:, :2], [[.5, .5], [-.5, .5]], atol=1e-8)
        np.testing.assert_allclose(peaks[:, 2], [.2, .15], atol=.02)
        self.assertGreater(transfer(uv, residual, np.arange(len(p)) % 2 == 0)[1], .99)

    def test_synthetic_groups(self):
        x = np.arange(60)
        line = x % 2
        h = line*2.-1
        self.assertAlmostEqual(block_gain(h, x, line, 10), 1.)
        self.assertAlmostEqual(block_gain(h, x, x, 10), 0.)
        uv = np.column_stack((x*.1, x*0))
        pairs = pair_stats(uv, h, x*50, line, line*np.pi/2)
        self.assertEqual(pairs['cross'][0], 59)
        self.assertEqual(pairs['parallel_same'][0], 58)
        self.assertAlmostEqual(pairs['cross'][1], -1.)
        ring = pair_stats(uv, h, x*50, line, line*np.pi/2, .05, .15)
        self.assertNotIn('parallel_same', ring)
        self.assertEqual(ring['cross_other'][0], 59)


def world(p, pose):
    return p @ pose[:9].reshape(3, 3) + pose[9:]


def crop(w, box):
    return ((w >= box[:3]) & (w < box[3:])).all(axis=1)


ROOT = Path(__file__).resolve().parents[2] / 'daten/precision-research-20261222'


def cases(root):
    report = root / 'laser-residual-analysis-v4/metrics_v4.json'
    return json.loads(report.read_text())['captures']


def sheets(path, expected, *, cameras=None):
    snapshots = []
    digest = hashlib.sha256()
    with path.open('rb') as src:
        header = src.read(16)
        digest.update(header)
        if header[:8] != b'RAPTRAW1':
            raise ValueError(path)
        crc = struct.unpack_from('<I', header, 12)[0] & 1
        while head := src.read(28):
            ts, size = struct.unpack_from('<qI', head, 16)
            data = src.read(size + 4 * crc)
            digest.update(head)
            digest.update(data)
            if head[0] == 5 and data.startswith(b'ACTCAL01'):
                if cameras is not None:
                    cameras.add((struct.unpack_from('<4d', data, 16),
                                 struct.unpack_from('<8d', data, 8+3*40)))
                offset = 8 + 3*40 + 3*64 + 2*96
                count, = struct.unpack_from('<I', data, offset)
                snapshots.append((ts, np.array([struct.unpack_from('<B5d', data, offset+4+41*i)
                                                for i in range(count)])))
    if not snapshots or digest.hexdigest() != expected:
        raise ValueError(path)
    return snapshots


def labels(p, cal):
    ids, a, b, c, d, e = cal.T
    y = p[:, 1:2]
    dist = abs(p @ cal[:, 1:4].T + d + y*y*e) / np.sqrt(a*a + (b+2*y*e)**2 + c*c)
    order = dist.argsort(axis=1)
    first, second = np.take_along_axis(dist, order[:, :2], axis=1).T
    return np.where((first < .005) & (second > .5), ids[order[:, 0]], -1).astype(int)


def load(root, meta, *, world_markers=None, cameras=None):
    tag = meta['capture']
    folder = root / 'raw-stage-cache' / f'capture-{tag}'
    snaps = sheets(root / 'reference' / f'capture-346570-{tag}.raptor-raw', meta['raw_sha256'],
                   cameras=cameras)
    markers = {}
    for row in (folder / 'marker-observations.jsonl').read_text().splitlines():
        item = json.loads(row)
        key = tuple(item[k] for k in ('segment', 'ir1_sequence', 'timestamp_us'))
        if key in markers:
            raise ValueError(key)
        markers[key] = np.asarray(item['markers_mm']).reshape(-1, 3)
    path = folder / 'raw-stage-cache.rptcache'
    chunks = []
    with path.open('rb') as src:
        if hashlib.file_digest(src, 'sha256').hexdigest() != meta['cache_sha256']:
            raise ValueError(path)
        src.seek(0)
        magic, version, records, length = struct.unpack('<8sII12xH', src.read(30))
        if (magic, version) != (b'RAPTCACH', 1):
            raise ValueError(path)
        src.read(length)
        for _ in range(records):
            size, = struct.unpack('<I', src.read(4))
            data = src.read(size)
            if zlib.crc32(data) != struct.unpack('<I', src.read(4))[0]:
                raise ValueError('cache CRC')
            status, seg, seq, ts, hp, n = struct.unpack_from('<BII4xqBI', data)
            if status != 1:
                continue
            if not hp:
                raise ValueError('missing pose')
            pose = np.frombuffer(data, '<f8', 12, 26)
            p = np.frombuffer(data, '<f4', n*3, 122).reshape(n, 3)
            m = markers.pop((seg, seq, ts))
            if world_markers is not None:
                world_markers.append(world(m, pose))
            near = (((p[:, None] - m)**2).sum(axis=2) < 81).any(axis=1)
            cal = next((s for t, s in reversed(snaps) if t <= ts), snaps[0][1])
            chunks.append((world(p, pose), near, np.full(n, len(chunks)), pose[None], labels(p, cal)))
    return tuple(np.concatenate(parts) for parts in zip(*chunks))


def fit_plane(p):
    q = p - p.mean(axis=0)
    n = np.linalg.eigh(q.T @ q)[1][:, 0]
    if n[2] > 0:
        n = -n
    u = np.eye(3)[0] - n[0]*n
    u /= np.linalg.norm(u)
    return q @ np.column_stack((u, np.cross(u, n))), q @ n, n


def modes(uv, h):
    # Direct Fourier sums at irregular samples, including the sampling window.
    a = np.arange(-40, 41) / 20
    b = a[40:]
    x, y = np.meshgrid(a, b, indexing='ij')
    left = np.exp(-2j*np.pi*np.outer(a, uv[:, 0]))
    right = np.exp(-2j*np.pi*np.outer(uv[:, 1], b))
    amp = 2*abs((left*h) @ right) / len(h)
    density = abs(left @ right) / len(h)
    radius = np.hypot(x, y)
    valid = (radius >= .2) & (radius <= 2) & ((y > 0) | (x > 0))
    peaks = []
    for _ in range(2):
        i = np.unravel_index(np.where(valid, amp, -1).argmax(), amp.shape)
        peaks.append([x[i], y[i], amp[i], density[i]])
        valid &= abs(x*x[i]+y*y[i]) <= np.cos(np.pi/6)*radius*radius[i]
    return np.array(peaks)


def gain(y, pred):
    return 1 - np.mean((y-pred)**2) / np.mean(y**2)


def transfer(uv, h, train):
    peaks = modes(uv[train], h[train])
    angle = 2*np.pi*uv @ peaks[:, :2].T
    design = np.column_stack((np.sin(angle), np.cos(angle)))
    coeff = np.linalg.lstsq(design[train], h[train], rcond=None)[0]
    pred = design @ coeff
    return gain(h[train], pred[train]), gain(h[~train], pred[~train])


def block_gain(h, frame, group, size=50):
    # Leave out whole consecutive accepted-frame blocks, unseen groups predict zero.
    _, g = np.unique(group, return_inverse=True)
    _, bg = np.unique((frame//size)*len(g)+g, return_inverse=True)
    count = np.bincount(g)[g] - np.bincount(bg)[bg]
    total = np.bincount(g, h)[g] - np.bincount(bg, h)[bg]
    return gain(h, total / np.maximum(count, 1))


def pair_stats(uv, h, frame, line, angle, low=0., high=.25):
    # Enumerate unordered neighbours without a dense NxN distance matrix.
    order = uv[:, 0].argsort()
    u = uv[order, 0]
    index = np.arange(len(u))
    count = np.searchsorted(u, u+high, side='right') - index - 1
    i = np.repeat(index, count)
    j = i + 1 + np.arange(len(i)) - np.repeat(count.cumsum()-count, count)
    i, j = order[i], order[j]
    dist2 = ((uv[i]-uv[j])**2).sum(axis=1)
    ok = (dist2 >= low**2) & (dist2 <= high**2) & (abs(frame[i]-frame[j]) >= 50)
    i, j = i[ok], j[ok]
    cosine = abs(np.cos(angle[i]-angle[j]))
    parallel = cosine >= np.cos(np.pi/12)
    same = line[i] == line[j]
    result = {}
    for key, keep in [('parallel_same', parallel & same), ('parallel_other', parallel & ~same),
                      ('cross_same', (cosine <= .5) & same),
                      ('cross_other', (cosine <= .5) & ~same),
                      ('cross', cosine <= .5), ('all', cosine <= 1)]:
        a, b = h[i[keep]], h[j[keep]]
        if len(a):
            mu = (a.mean()+b.mean())/2
            corr = 2*np.mean((a-mu)*(b-mu))/np.mean((a-mu)**2+(b-mu)**2)
            result[key] = [len(a), corr, np.sqrt(np.mean((a-b)**2))]
    return result


BOXES = {
    '20931299862': [-50, 20, 384, -30, 40, 399],
    '21008802033': [35, 75, 347, 55, 95, 362],
}


def analyze(tag, w, near, frame, pose, label):
    box = BOXES[tag]
    k = crop(w, box)
    p, f, line = w[k], frame[k], label[k]
    if np.any(line < 0):
        raise ValueError('unassigned sheet in ROI')
    uv, h, n = fit_plane(p)
    u = np.eye(3)[0] - n[0]*n
    u /= np.linalg.norm(u)
    axes = np.column_stack((u, np.cross(u, n)))
    sensor = pose[f, 3:6] @ axes
    angle = np.arctan2(sensor[:, 1], sensor[:, 0])
    direction = np.floor((angle % (2*np.pi))*12/np.pi).astype(int)
    gains = {'sheet': block_gain(h, f, line), 'pose_y': block_gain(h, f, direction),
             'both': block_gain(h, f, direction*10+line)}
    for pitch in (.5, 1, 2):
        cells = np.floor(uv/pitch).astype(int)
        gains[str(pitch)] = block_gain(h, f, cells[:, 0]*1000+cells[:, 1])
    splits = {'blocks': (f//50)%2 == 0, 'origin_x': pose[f, 9] < np.median(pose[f, 9])}
    transfers = {key: [transfer(uv, h, train), transfer(uv, h, ~train)]
                 for key, train in splits.items()}
    tiles = np.floor((p[:, :2]-box[:2])/5).astype(int)
    counts = np.bincount(tiles[:, 0]*4+tiles[:, 1], minlength=16)
    return dict(capture=tag, box=box, points=len(p), frames=len(np.unique(f)),
                near=int(near[k].sum()), min_tile=int(counts.min()), lines=np.bincount(line).tolist(),
                center=p.mean(axis=0).tolist(), normal=n.tolist(), rms=np.sqrt(np.mean(h*h)),
                abs95=np.quantile(abs(h), .95), max_abs=abs(h).max(),
                peaks=modes(uv, h).tolist(), transfer=transfers, gain=gains,
                pairs=pair_stats(uv, h, f, line, angle),
                ring=pair_stats(uv, h, f, line, angle, .05, .15))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, nargs='?', default=ROOT)
    root = parser.parse_args().root
    for meta in cases(root):
        print(json.dumps(analyze(meta['capture'], *load(root, meta)), allow_nan=False))
