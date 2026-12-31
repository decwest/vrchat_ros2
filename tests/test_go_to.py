"""World goal control under delayed planar feedback."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))

from vrchat_ros2_plugins.go_to import Arrival, command
from vrchat_ros2_plugins.velocity import Pose, STOP, VelocityControl


class GoalTest(unittest.TestCase):
    def test_delay(self):
        for drive in ("omni", "differential"):
            for goal in (Pose(-.6, .3, -2.), Pose(0., -.5, 0.), Pose(0., 0., math.pi)):
                with self.subTest(drive=drive, goal=goal):
                    control = VelocityControl(0., 5., drive=drive)
                    last = control.pose
                    arrival = Arrival()
                    for i in range(500):
                        now = i * .04
                        current = control.advance(now)
                        v = command(goal, last, drive)
                        last = current
                        self.assertLessEqual(math.hypot(*v[:2]), .250001)
                        self.assertLessEqual(abs(v[2]), .8)
                        if drive == "differential":
                            self.assertEqual(v[1], 0.)
                        self.assertTrue(control.command(now, *v))
                        if arrival.update(i * 40_000_000, v):
                            break
                    else:
                        self.fail("did not settle")
                    self.assertLessEqual(math.dist(goal[:2], current[:2]), .005)
                    self.assertLessEqual(abs(goal.relative_to(current).yaw), math.radians(.5))

    def test_wrap(self):
        self.assertAlmostEqual(command(Pose(0., 0., math.radians(-179)),
                                       Pose(0., 0., math.radians(179)), "omni")[2],
                               math.radians(5))

    def test_arrival(self):
        a = Arrival()
        for ms in (0, 200, 200, 500, 600):
            self.assertFalse(a.update(ms * 1000000, STOP))
        self.assertFalse(a.update(700000000, (.1, 0., 0.)))
        for ms in (800, 1000):
            self.assertFalse(a.update(ms * 1000000, STOP))
        self.assertTrue(a.update(1100000000, STOP))
        with self.assertRaises(RuntimeError):
            a.update(0, STOP)
