"""Compare Rust equal-face normals against unmodified cache coordinates in metres."""
import argparse
import json
from pathlib import Path
import struct
import subprocess

import numpy as np
from obscan_mesh import load_cache_records


def compare(binary, path, millimetres=False):
    v, f = load_cache_records(path)
    return dict(cache=path.name, millimetres=millimetres,
                **compare_arrays(binary, v, f, millimetres))


def compare_arrays(binary, v, f, millimetres=False, area=False):
    cmd = [str(binary.resolve())] + (['--area'] if area else [])
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as p:
        with p.stdin as stream:
            stream.write(struct.pack('<III', 0x4e524d31, len(v), len(f)))
            for array, dtype, factor in ((v[:, :3], '<f4', 1000 if millimetres else 1),
                                         (f, '<u4', 1), (v[:, 4:], '<f4', 1)):
                for i in range(0, len(array), 100000):
                    block = np.array(array[i:i+100000], dtype=dtype, copy=True, order='C')
                    if factor != 1:
                        block *= factor
                    stream.write(block.tobytes())
        output = p.stdout.read().split()
        if p.wait() or len(output) != 6:
            raise ValueError('normal comparison failed')
    nv, nf, exact, close, zero = map(int, output[:5])
    if (nv, nf) != (len(v), len(f)):
        raise ValueError('incomplete comparison')
    return dict(vertices=nv, faces=nf,
                bit_exact=exact, within_1e_6=close, zero=zero, max_error=float(output[5]))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('cache', type=Path, nargs='+')
    parser.add_argument('--millimetres', action='store_true')
    args = parser.parse_args()
    for path in args.cache:
        print(json.dumps(compare(args.binary, path, args.millimetres)))
