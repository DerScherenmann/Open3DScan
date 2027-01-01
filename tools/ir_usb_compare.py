"""Offline IR1: compare full Linux usbmon bulk completions to sealed RAW v2.

Require little-endian classic PCAP, capture before STREAMON, zero capture drops.
The UVC payload limit must be known independently. Matching bytes give positive
 evidence only; an unmatched frame is not evidence that V4L2 corrupted it.
"""
import argparse
import hashlib
import struct
import zlib
from collections import Counter
from typing import NamedTuple


class Sample(NamedTuple):
    us: int
    digest: bytes


def require(ok, message):
    if not ok:
        raise ValueError(message)


def frames(source, bus, device, limit, packet=1024):
    magic, _, _, _, _, _, link = struct.unpack('<IHHIIII', source.read(24))
    require(magic in (0xa1b2c3d4, 0xa1b23c4d) and link in (189, 220), 'expected Linux USB pcap')
    require(2 <= limit <= 4194304, 'invalid UVC limit')
    size = 64 if link == 220 else 48
    payload, image = bytearray(), bytearray()
    fid = previous = None
    while header := source.read(16):
        sec, frac, cap, length = struct.unpack('<IIII', header)
        require(size <= cap <= 4194368, 'bad pcap record size')
        record = source.read(cap)
        require(len(record) == cap, 'truncated pcap')
        event, kind, ep, addr, number = struct.unpack_from('<BBBBH', record, 8)
        if (kind, ep, addr, number) != (3, 0x81, device, bus) or event == ord('S'):
            continue
        status, actual, saved = struct.unpack_from('<iII', record, 28)
        require(event == ord('C') and not status, 'failed USB transfer')
        require(length == cap and actual == saved == cap-size and (not actual or not record[15]),
                'incomplete usbmon payload')
        payload.extend(record[size:])
        require(len(payload) <= limit, 'unexpected bulk framing')
        if not payload or (len(payload) < limit and actual % packet == 0):
            continue
        require(len(payload) >= 2, 'missing UVC header')
        n, flags = payload[:2]
        minimum = 2 + 4*bool(flags & 4) + 6*bool(flags & 8)
        require(minimum <= n <= len(payload) and flags & 0x80 and not flags & 0x40, 'bad UVC header or ERR')
        if fid is None:
            fid = flags & 1
            require(fid != previous, 'missing FID toggle')
        require(fid == flags & 1, 'missing EOF')
        image.extend(payload[n:])
        payload.clear()
        require(len(image) <= 4608000, 'IR1 frame too large')
        if flags & 2:
            require(image, 'empty frame')
            yield sec*1000000 + (frac if magic == 0xa1b2c3d4 else frac//1000), bytes(image)
            image.clear()
            previous, fid = fid, None
    require(not payload and fid is None, 'incomplete final frame')


def raw_index(source):
    require(source.read(16) == struct.pack('<8sII', b'RAPTRAW1', 2, 1), 'expected RAW v2')
    samples, sequences, rejected = [], [], set()
    pending = None
    while header := source.read(28):
        kind = header[0]
        seq, stamp, n = struct.unpack_from('<IqI', header, 12)
        require(n <= 32*1024*1024, 'record too large')
        data = source.read(n)
        require(len(data) == n and source.read(4) == struct.pack('<I', zlib.crc32(data, zlib.crc32(header))), 'RAW CRC')
        if pending is not None:
            require(kind == 13 and len(data) == 28 and data[:4] == b'\x01\x01\x01\0' and
                    (seq, stamp) == (sequences[-1], int.from_bytes(data[8:16], 'little', signed=True)) and
                    struct.unpack_from('<Iqq', data, 4) == (seq, stamp, pending[0]), 'missing IR1 timing')
            samples.append(Sample(stamp, pending[1]))
            pending = None
        elif kind == 1:
            require(not sequences or seq == sequences[-1]+1, 'IR1 gap or restart: use one continuous session')
            sequences.append(seq)
            pending = stamp, hashlib.sha256(data).digest()
        elif kind == 12 and data[:1] == b'\x01':
            _, number, reason = struct.unpack('<BIH', data)
            if reason == 0:
                rejected.add(number)
        elif kind == 7:
            require(not n and not source.read(1) and samples, 'invalid end or missing IR1')
            return samples, sequences, rejected
    raise ValueError('unsealed RAW')


def compare(raw, usb):
    counts = Counter(s.digest for s in raw)
    observed = Counter(s.digest for s in usb)
    positions = {s.digest: i for i, s in enumerate(usb) if observed[s.digest] == 1}
    matches = [i for i, s in enumerate(raw) if counts[s.digest] == 1 and s.digest in positions]
    require(len(matches) >= 3, 'insufficient unique anchors')
    indices = [positions[raw[i].digest] for i in matches]
    require(all(b-a == j-i for a, b, i, j in zip(indices, indices[1:], matches, matches[1:])), 'order or gap')
    offsets = [usb[j].us-raw[i].us for i, j in zip(matches, indices)]
    require(max(offsets)-min(offsets) <= 10000, 'inconsistent clock offset')
    return matches


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw')
    parser.add_argument('pcap')
    for key in ('bus', 'device', 'payload-limit'):
        parser.add_argument('--'+key, type=int, required=True)
    args = parser.parse_args()
    with open(args.raw, 'rb') as src:
        raw, sequences, errors = raw_index(src)
    with open(args.pcap, 'rb') as src:
        usb = [Sample(t, hashlib.sha256(b).digest()) for t, b in frames(src, args.bus, args.device, args.payload_limit)]
    hits = compare(raw, usb)
    failed = [sequences[i] for i in hits if sequences[i] in errors]
    print(f'IR1 RAW={len(raw)} USB={len(usb)} identical={len(hits)} decode_errors={len(errors)}')
    print('Decode errors already byte-identical at USB completion:', failed)
    print('Unmatched frames are inconclusive.')
