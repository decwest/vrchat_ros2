"""Geometry and invalid points at both supported image sizes."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))


@unittest.skipUnless(importlib.util.find_spec("numpy"), "point clouds require NumPy")
class ProjectionTests(unittest.TestCase):
    def test_height_scan_pitched_camera(self):
        import numpy as np
        from vrchat_ros2_plugins.height_scan import HeightScan, add_scan_frame, mount_transform
        from vrchat_ros2_plugins.model import Camera
        robot = ET.fromstring("""<robot>
          <joint type="fixed"><parent link="base_footprint"/><child link="torso"/>
            <origin xyz="0.1 0 1" rpy="0 0 1.5707963267948966"/></joint>
          <joint type="fixed"><parent link="torso"/><child link="head"/>
            <origin xyz="0.2 0 0.38" rpy="0 0.1 0"/></joint>
        </robot>""")
        c = Camera("head", 160, 120, math.pi/2, .1, 8.)
        bounds = (.2, .4)
        add_scan_frame(robot, c, bounds)
        scan = HeightScan(c, robot, bounds)
        pos, rot = mount_transform(robot, scan.frame)
        np.testing.assert_allclose(pos, [.1, .2, .3])
        np.testing.assert_allclose(rot[:, 0], [0, 1, 0], atol=1e-12)
        z = np.full((120, 160), np.nan, dtype="<f4")
        z[59:61] = .5  # Closer, but too high.
        z[119] = 2.5  # Below the floor.
        self.assertTrue(all(map(math.isnan, scan.ranges(z.tobytes()))))
        z[98] = 1.866
        ranges = scan.ranges(z.tobytes())
        # Both columns straddling 0 degrees must not skip the centre bin.
        forward = 1.866 * (math.cos(.1) - 38.5/80 * math.sin(.1))
        self.assertAlmostEqual(ranges[scan.count//2], math.hypot(forward, 1.866/160), places=5)
        z[100] = 1.824
        self.assertLess(scan.ranges(z.tobytes())[scan.count//2], ranges[scan.count//2])
        with self.assertRaises(ValueError):
            add_scan_frame(robot, c, bounds)

    def test_height_scan_limits_and_invalid_chain(self):
        import numpy as np
        from vrchat_ros2_plugins.height_scan import HeightScan, add_scan_frame, mount_transform
        from vrchat_ros2_plugins.model import Camera
        c = Camera("base_footprint", 80, 60, math.pi/2, .1, 8.)
        robot = ET.fromstring("<robot/>")
        bounds = (.02, .03)
        add_scan_frame(robot, c, bounds)
        scan = HeightScan(c, robot, bounds)
        z = np.full((60, 80), np.nan, dtype="<f4")
        z[29, 0] = 2.
        z[30] = 2.
        z[29, 1:5] = [np.inf, .05, 9., 0.]
        v = scan.ranges(z.tobytes())
        self.assertTrue(math.isfinite(v[-1]) and all(map(math.isnan, v[:-1])))
        with self.assertRaises(ValueError):
            mount_transform(robot, "absent")

    def test_depth_scan(self):
        import numpy as np
        from vrchat_ros2_plugins.cloud import DepthScan
        from vrchat_ros2_plugins.model import Camera
        for w, h in ((80, 60), (160, 120)):
            c = Camera("head", w, h, math.pi/2, .1, 8.)
            proj = DepthScan(c)
            z = np.full((h, w), 2., dtype="<f4")
            ranges = proj.ranges(z.tobytes())
            self.assertTrue(all(map(math.isfinite, ranges)))
            self.assertAlmostEqual(proj.step * (len(ranges)-1), 2 * proj.half)
            self.assertAlmostEqual(ranges[0], 2 / math.cos(proj.half))
            z[:] = np.nan
            z[h//2-1, 0] = 1.
            z[h//2, 0] = 3.
            z[h//2, -1] = 4.
            z[h//2-2, w//2] = 1.
            z[h//2, 5:9] = [0., .05, np.inf, 9.]
            ranges = proj.ranges(z.tobytes())
            self.assertAlmostEqual(ranges[-1], 1 / math.cos(proj.half))
            self.assertAlmostEqual(ranges[0], 4 / math.cos(proj.half))
            self.assertTrue(all(map(math.isnan, ranges[1:-1])))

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
