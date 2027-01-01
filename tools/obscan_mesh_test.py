import struct
import unittest
import numpy as np
import obscan_mesh as om


class MeshTest(unittest.TestCase):
    def test_big_endian_records(self):
        data = struct.pack('>7f', .125, -.25, .5, .4, 0, 0, 1)
        size = len(data) + 20
        blob = struct.pack('>QQQ8s4s12xI', size, 32, size, b'\xfa'*8, bytes.fromhex('ffc10100'), 1) + data
        np.testing.assert_array_equal(om.records(blob, 'vn')[0, :3], [.125, -.25, .5])
        for bad in (blob[:-1], blob + b'x', blob[:51] + b'\x02' + blob[52:]):
            with self.assertRaises(ValueError):
                om.records(bad, 'vn')
        with self.assertRaises(ValueError):
            om.records(blob, 't')

    def test_reindexed_and_modified(self):
        v = np.array([[0.,0,0],[1,0,0],[0,1,0],[1,1,0]])
        f = np.array([[0,1,2],[2,1,3]])
        p = v[::-1].copy()
        p[0,2] += .01
        report = om.compare(v, f, p, 3 - f[:, ::-1])
        self.assertEqual(report['exact_xyz'], 3)
        self.assertEqual(report['common_unambiguous_faces'], 1)
        self.assertEqual(report['db_components'], [4])
        measured = om.compare(v, f, p, 3 - f[:, ::-1], scalar=np.array([.4, .1, .2, .8]))
        self.assertEqual(measured['scalar_exact_range'], [.1, .4])
        self.assertEqual(measured['scalar_other_range'], [.8, .8])

    def test_ambiguous_endpoint(self):
        v = np.array([[0.,0,0],[1,0,0],[0,1,0],[0,1,0]])
        f = np.array([[0,1,2],[0,1,3]])
        self.assertEqual(om.compare(v, f, v, f)['common_unambiguous_faces'], 0)
        result = om.compare(v, f, v, f, scalar=np.array([.1, .2, -.8, .9]))
        self.assertEqual(result['scalar_exact_range'], [.1, .2])
        self.assertEqual(result['scalar_other_range'], [-.8, .9])
        with self.assertRaises(ValueError):
            om.compare(v, f + 1, v, f)
