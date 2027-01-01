"""Run with python -B tools/obscan_frames_test.py."""
import json
import os
from pathlib import Path
import sqlite3
import tempfile
import unittest

import obscan_frames as obs


class Inventory(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=os.environ['TMPDIR'])
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'scan #?.obscan'
        self.db = sqlite3.connect(self.path)
        self.addCleanup(self.db.close)
        self.db.execute('CREATE TABLE files(name TEXT, data BLOB)')

    def insert(self, *rows):
        with self.db:
            self.db.executemany('INSERT INTO files VALUES (?,?)', rows)

    def test_wal_read_from_copy_only(self):
        self.db.execute('PRAGMA journal_mode=WAL')
        self.insert(('bfp_1.bat', b'data'), ('bfi_1.bat', b'data'))
        def snapshot():
            return {p.name: p.read_bytes() for p in self.path.parent.iterdir()}
        before = snapshot()
        self.assertIn(self.path.name + '-wal', before)
        with obs.database(self.path) as db:
            self.assertNotEqual(Path(db.execute('PRAGMA database_list').fetchone()[2]), self.path)
            with self.assertRaises(sqlite3.OperationalError):
                db.execute('DELETE FROM files')
        self.assertEqual(obs.inspect(self.path)['paired_ids'], [1])
        self.assertEqual(before, snapshot())

    def test_stream_signatures_with_boundary_and_false_positive(self):
        data = b'x' * (1024 * 1024 - 2) + b'\x89PNG\r\n\x1a\n\0\0\0\rIHDR'
        self.insert(('bfp_0.bat', data), ('bfi_0.bat', b'\xff\xd8\xff\xff'))
        report = obs.inspect(self.path, probe=True)
        self.assertEqual(report['files']['bfp']['signature_rows'], {'png': 1})
        self.assertEqual(report['files']['bfi']['signature_rows'], {})

    def test_private_opaque_pair(self):
        head = b'\xff' * 4 + b'\xaa\xaa\0\0'
        self.insert(('bfp_4.bat', head + b'points?'), ('bfi_4.bat', head + b'info?'),
                    ('bfp_5.bat', head), ('name.bat', b'private'))
        with self.assertRaises(ValueError):
            obs.extract_pair(self.path, 5)
        with tempfile.TemporaryDirectory(dir=os.environ['TMPDIR']) as tmp:
            from unittest.mock import patch
            with patch.dict(os.environ, TMPDIR=tmp):
                out = obs.extract_pair(self.path, 4)
                self.assertEqual(out.parent, Path(tmp))
                self.assertFalse(out.stat().st_mode & 0o077)
                self.assertEqual({p.name: p.read_bytes() for p in out.iterdir()},
                                 {'bfp_4.bin': head + b'points?', 'bfi_4.bin': head + b'info?'})

    def test_jpeg_marker_requires_next_segment(self):
        start = b'\xff\xd8\xff\xe9\x00\x04ab'
        self.insert(('bfp_0.bat', start + b'x'),
                    ('bfi_0.bat', b'x' * (1024 * 1024 - 7) + start + b'\xff\xdb'))
        groups = obs.inspect(self.path, probe=True)['files']
        self.assertEqual(groups['bfp']['signature_rows'], {})
        self.assertEqual(groups['bfi']['signature_rows'], {'jpeg': 1})

    def test_inventory(self):
        self.insert(('bfp_10.bat', b'123'), ('bfi_10.bat', b'12'),
                    ('bfp_2.bat', b'xyz'), ('bfi_2.bat', None),
                    ('rotate_pose.bat', b'opaque'), ('private', b'private'))
        before = self.path.read_bytes()
        report = obs.inspect(self.path)
        self.assertEqual(report['paired_ids'], [10])
        self.assertEqual(report['incomplete_ids'], [2])
        self.assertEqual(report['files']['bfp']['bytes'], 6)
        self.assertEqual(report['files']['rotate_pose']['bytes'], 6)
        self.assertNotIn('private', json.dumps(report))
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])


if __name__ == '__main__':
    unittest.main()
