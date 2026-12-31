import unittest
from io import BytesIO
import numpy as np
from obscan_model import read_model, centers


class ModelTest(unittest.TestCase):
    def test_exact_layout_no_intensity_as_normal(self):
        header = ('ply\nformat binary_little_endian 1.0\ncomment File generated\nelement vertex 1\n' +
                  ''.join('property float '+s+'\n' for s in 'x y z intensity nx ny nz'.split()) + 'end_header\n').encode()
        data = header + np.array([3,4,5,1329,0,1,0], '<f4').tobytes()
        points, labels = read_model(BytesIO(data))
        np.testing.assert_array_equal(points, [[3,4,5,0,1,0]])
        self.assertEqual(labels.tolist(), [1329])
        for bad in (data[:-1], data+b'x', data.replace(b'intensity',b'weight')):
            with self.assertRaises(ValueError):
                read_model(BytesIO(bad))

    def test_centers_do_not_overlap(self):
        points = np.array([[0,0,0],[1,0,0],[30,0,0]],float)
        a,b = centers(points,2)
        self.assertGreater(np.linalg.norm(a-b), 12)
        with self.assertRaises(ValueError):
            centers(points,3)
