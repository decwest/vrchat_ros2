import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "ros2/vrchat_ros2_plugins"))

from observer_trial import MARKS, plan, validate, velocity
from vrchat_ros2_plugins.velocity import VelocityControl


class ObserverTrialTest(unittest.TestCase):
    def test_explicit_distance(self):
        for route, value in (("long", None), ("long", 101), ("short", 100)):
            with self.assertRaises(ValueError):
                plan(route, value)
        self.assertEqual(plan("short"), (.25, (1.5, 0)))
        self.assertEqual(plan("long", 100)[1], (5, 10, 25, 50, 100, 50, 25, 10, 5, 0))

    def test_round_trips(self):
        for distance in MARKS:
            speed, marks = plan("long", distance)
            self.assertEqual(max(marks), distance)
            now = 0.
            c = VelocityControl(now, 100)
            for mark in marks:
                end = now + 1.3 * abs(c.pose.x-mark) / speed + 6
                while True:
                    vx = velocity(mark-c.pose.x, speed)
                    self.assertLessEqual(abs(vx), speed)
                    self.assertTrue(c.command(now, vx, 0., 0.))
                    now += .04
                    c.advance(now)
                    self.assertFalse(c.workspace_limited)
                    self.assertLess(now, end)
                    if not vx:
                        break
                self.assertAlmostEqual(c.pose.x, mark, delta=.001)
            self.assertAlmostEqual(c.pose.x, 0., delta=.001)

    def test_guards(self):
        ok = dict(ready="True", state="PLAYING", external="True", position_sync="split",
                  workspace_extent_m="100.0", workspace_limited="False", pose_age_s=".01")
        def check(status=ok, age=.04, pose=(0, 0, 0)):
            validate(status, "PLAYING", age, (0, 0, 0), pose, 5)
        check()
        for key in ok:
            with self.assertRaises(RuntimeError):
                check({k: v for k, v in ok.items() if k != key})
        for pose in [(.31, 0, 0), (math.nan, 0, 0), (6, 0, 0), (0, .2, 0), (0, 0, .4)]:
            with self.assertRaises(RuntimeError):
                check(pose=pose)
        with self.assertRaises(RuntimeError):
            check(age=.7)
        with self.assertRaises(RuntimeError):
            velocity(math.inf, .5)
