"""Geometry and invalid points at both supported image sizes."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))


@unittest.skipUnless(importlib.util.find_spec("numpy"), "point clouds require NumPy")
class ProjectionTests(unittest.TestCase):
    def test_front_strip(self):
        import numpy as np
        from vrchat_ros2_plugins.cloud import front_covered
        for w, h in ((80, 60), (160, 120)):
            z = np.full((h, w), 2., dtype="<f4")
            self.assertTrue(front_covered(z.tobytes(), w, h, .4, 8.))
            for invalid in (np.nan, np.inf, .1, 9.):
                z[:, w//2:w//2+w//16] = invalid
                self.assertFalse(front_covered(z.tobytes(), w, h, .4, 8.))

    def test_plane_and_hole(self):
        import numpy as np
        from vrchat_ros2_plugins.cloud import xyzrgb
        for w, h in ((80, 60), (160, 120)):
            f = h / (2 * math.tan(math.pi / 6))
            k = [f, 0, (w - 1)/2, 0, f, (h - 1)/2, 0, 0, 1]
            z = np.full((h, w), 2., dtype="<f4")
            z[0, :3] = [np.nan, np.inf, 0.]
            data, dense = xyzrgb(bytes([255, 2, 3]) * (w*h), z.tobytes(), w, h, k)
            self.assertFalse(dense)
            points = np.frombuffer(data, dtype="<f4").reshape(h, w, 4)
            self.assertTrue(np.isnan(points[0, :3, :3]).all())
            self.assertEqual(data[-4:], bytes([3, 2, 255, 0]))
            np.testing.assert_allclose(points[-1, -1, :3], [(w-1)/f, (h-1)/f, 2.])
            np.testing.assert_allclose(points[h//2-1, w//2-1, :3], [-1/f, -1/f, 2.])
