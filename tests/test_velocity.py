import math
import unittest

from vrchat_ros2_plugins.velocity import STOP, VelocityControl


class MotionTest(unittest.TestCase):
    def test_differential(self):
        with self.assertRaises(ValueError):
            VelocityControl(0, 5, drive="other")
        v = VelocityControl(0, 5, drive="differential")
        self.assertTrue(v.command(0, .25, 0., 1.))
        self.assertGreater(v.advance(.1).yaw, 0.)
        self.assertFalse(v.command(.1, .1, .2, 0.))
        self.assertEqual(v.velocity, STOP)
        self.assertTrue(v.command(.2, -.25, 0., 0.))

    def test_timeout(self):
        v = VelocityControl(0, 5)
        v.command(1, 0., .5, 0., age=.1)
        self.assertAlmostEqual(v.advance(10).y, .2)
        self.assertEqual(v.velocity, STOP)
        self.assertAlmostEqual(v.advance(15).y, .2)

    def test_rotating(self):
        v = VelocityControl(0, 5)
        v.command(0, 1., 0., math.pi)
        pose = v.advance(.5)
        self.assertAlmostEqual(pose.x, 1/math.pi)
        self.assertAlmostEqual(pose.y, 1/math.pi)
        v.command(.5, 0., 1., 0.)
        self.assertAlmostEqual(v.advance(.75).x, 1/math.pi - .25)

    def test_reject(self):
        v = VelocityControl(0, .1)
        for args in [(math.nan, 0., 0.), (1., 1., 0.), (0., 0., 4.), (1., 0., 0., .5)]:
            self.assertFalse(v.command(0, *args))
        v.command(0, 1., 0., 0.)
        self.assertEqual(v.advance(.2).x, 0.)
        self.assertEqual(v.velocity, STOP)
