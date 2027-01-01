#!/usr/bin/env python3
"""Inventory closed Creality .obscan SQLite stores without decoding opaque data.

python -B tools/obscan_frames.py path/to/resources.obscan [...]

Each JSON line corresponds to one argument in order. IDs refer to numbered
resources, NOT necessarily single frames. Names suggest roles only. No raw
capture, coordinate system, pose or point count is inferred from blob sizes.
"""
import argparse
from contextlib import closing, contextmanager, ExitStack
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import sys
import tempfile


NUMBERED = re.compile(r'(bfi|bfp|mesh_t|mesh_vn|editMdata|editPdata)_([0-9]{1,10})\.bat')
KNOWN = {'bfm', 'rotate_pose', 'tf', 'di', 'camera_intrin', 'extern_c',
         'a_extern_c', 'mesh_ob', 'mesh_info', 'time_rec', 'proj', 'rs'}


@contextmanager
def database(path):
    path = path.resolve(strict=True)
    wal = Path(str(path) + '-wal')

    def snapshot():
        if Path(str(path) + '-journal').exists() or wal.is_symlink():
            raise ValueError('unsafe sidecar')
        return [(s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns)
                for s in (p.stat() for p in (path, wal) if p.exists())]

    before = snapshot()
    with ExitStack() as stack:
        uri = path.as_uri() + '?immutable=1&mode=ro'
        if len(before) == 2:
            if not os.environ.get('TMPDIR') or not wal.is_file():
                raise ValueError('WAL needs private temporary storage')
            tmp = stack.enter_context(tempfile.TemporaryDirectory(dir=os.environ['TMPDIR']))
            copy = Path(tmp).resolve() / 'scan.db'
            shutil.copyfile(path, copy)
            shutil.copyfile(wal, str(copy) + '-wal')
            if before != snapshot():
                raise ValueError('source changed during copy')
            # SQLite rebuilds the WAL index only in the private directory.
            uri = copy.as_uri() + '?mode=ro'
        db = stack.enter_context(closing(sqlite3.connect(uri, uri=True)))
        db.execute('PRAGMA trusted_schema=OFF')
        db.execute('PRAGMA query_only=ON')
        db.execute('PRAGMA temp_store=MEMORY')
        yield db
        if before != snapshot():
            raise ValueError('source changed during inspection')


# Count rows with plausible headers, not decoded images. In particular,
# a bare JPEG SOI is too short to identify a compressed camera frame.
HEADERS = {
    'png': re.compile(rb'\x89PNG\r\n\x1a\n\0\0\0\rIHDR'),
    'jpeg': re.compile(rb'\xff\xd8\xff[\xe0-\xef\xdb\xc4\xc0-\xc3\xfe]'),
    'ply': re.compile(rb'ply\r?\nformat (?:binary|ascii)'),
    'webp': re.compile(rb'RIFF....WEBP', re.DOTALL),
    'obscan_container': re.compile(rb'^\xff{4}\xaa\xaa\0\0'),
}


def signatures(blob):
    found = set()
    tail = b''
    while chunk := blob.read(1024 * 1024):
        data = tail + chunk
        for label, pattern in HEADERS.items():
            if label == 'obscan_container' and tail:
                continue
            if label in found:
                continue
            for match in pattern.finditer(data):
                if label == 'jpeg':
                    pos = match.end()
                    length = int.from_bytes(data[pos:pos + 2], 'big')
                    if length < 2 or data[pos + length:pos + length + 1] != b'\xff':
                        continue
                found.add(label)
                break
        # Keep a complete maximum-length JPEG first segment across reads.
        tail = data[-(65535 + 4):]
    return sorted(found)


def inspect(path, probe=False):
    report = {}
    pairs = {}
    with database(path) as db:
        tables = {r[0] for r in db.execute("SELECT name FROM sqlite_schema WHERE type='table'")}
        if 'files' not in tables:
            raise ValueError('not an obscan database')
        for table in ('files', 'editDatas'):
            if table not in tables:
                continue
            groups = report[table] = {}
            query = f"SELECT rowid, name, CASE WHEN typeof(data)='blob' THEN length(data) END FROM {table}"
            for rowid, name, size in db.execute(query):
                if not isinstance(name, str):
                    name = ''
                match = NUMBERED.fullmatch(name)
                kind = match[1] if match else name.removesuffix('.bat')
                if not match and kind not in KNOWN:
                    kind = 'other'
                group = groups.setdefault(kind, {'rows': 0, 'bytes': 0, 'empty_or_invalid': 0})
                group['rows'] += 1
                group['bytes'] += size or 0
                group['empty_or_invalid'] += int(not size)
                if probe and size:
                    hits = group.setdefault('signature_rows', {})
                    with db.blobopen(table, 'data', rowid, readonly=True) as blob:
                        for label in signatures(blob):
                            hits[label] = hits.get(label, 0) + 1
                if table == 'files' and match and kind in ('bfi', 'bfp'):
                    entry = pairs.setdefault(int(match[2]), {})
                    if kind in entry:
                        raise ValueError('duplicate resource index')
                    entry[kind] = size
    report['paired_ids'] = []
    report['incomplete_ids'] = []
    for index, parts in sorted(pairs.items()):
        complete = parts.get('bfi') and parts.get('bfp')
        report['paired_ids' if complete else 'incomplete_ids'].append(index)
    return report


def extract_pair(path, index):
    """Preserve two opaque blocks verbatim. This is not a frame decoder."""
    if not os.environ.get('TMPDIR') or index < 0:
        raise ValueError('need TMPDIR and nonnegative block index')
    with ExitStack() as cleanup:
        out = Path(tempfile.mkdtemp(prefix='obscan-', dir=os.environ['TMPDIR']))
        cleanup.callback(shutil.rmtree, out)
        with database(path) as db:
            for kind in ('bfi', 'bfp'):
                stem = f'{kind}_{index}'
                rows = db.execute("SELECT rowid FROM files WHERE name=? AND typeof(data)='blob' LIMIT 2",
                                  (stem + '.bat',)).fetchall()
                if len(rows) != 1:
                    raise ValueError('missing or ambiguous block')
                with db.blobopen('files', 'data', rows[0][0], readonly=True) as blob:
                    if not HEADERS['obscan_container'].match(blob.read(8)):
                        raise ValueError('unknown block format')
                    blob.seek(0)
                    with (out / (stem + '.bin')).open('xb') as dest:
                        shutil.copyfileobj(blob, dest)
        cleanup.pop_all()
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='+', type=Path)
    parser.add_argument('--probe', action='store_true',
                        help='stream blobs for header signatures (Python 3.11+, not decoding)')
    parser.add_argument('--extract-pair', type=int, metavar='ID',
                        help='save opaque bfi/bfp blocks verbatim in a new private TMPDIR folder')
    args = parser.parse_args()
    if args.extract_pair is not None and len(args.paths) != 1:
        parser.error('extraction requires exactly one input')
    status = 0
    for path in args.paths:
        try:
            result = inspect(path, args.probe)
            if args.extract_pair is not None:
                if args.extract_pair not in result['paired_ids']:
                    raise ValueError('no matching pair')
                result['opaque_blocks_dir'] = str(extract_pair(path, args.extract_pair))
        except (OSError, sqlite3.Error, ValueError):
            result = {'error': 'Unreadable, inconsistent or unsupported store; close writer and check source.'}
            status = 1
        print(json.dumps(result))
    return status


if __name__ == '__main__':
    sys.exit(main())
