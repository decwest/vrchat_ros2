import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.lifecycle import Session, State
from vrchat_ros2_plugins.velocity import STOP, Pose, VelocityControl


class Lifecycle(unittest.TestCase):
    def setUp(self):
        self.c = VelocityControl(0., 5)
        self.s = Session(self.c, camera=True)
        self.s.pause(0.)

    def ready(self):
        self.s.external = True
        self.s.lock_at = self.s.depth_at = 0.
        self.s.observe(0., Pose(10., 2., math.pi / 2))
        self.assertEqual(self.s.play(0.), "")

    def test_gate(self):
        self.assertIn("External", self.s.play(0))
        self.s.external = True
        self.assertIn("Lock", self.s.play(0))
        self.s.lock_at = 0
        self.assertIn("world pose", self.s.play(0))
        self.s.observe(0., Pose(*STOP))
        self.assertIn("RGB-D", self.s.play(0))
        self.assertEqual(self.s.state, State.PAUSED)

    def test_anchor_lifetime(self):
        self.s.external = True
        self.s.lock_at = 0.
        origin = Pose(1., 2., .5)
        self.assertFalse(self.s.observe(0., origin, math.nan))
        self.assertTrue(self.s.observe(0., origin, -2.))
        self.assertTrue(self.s.world_available(.5))
        self.assertFalse(self.s.world_available(1.1))
        self.s.reset(.6)
        self.assertFalse(self.s.world_available(.6))
        self.s.observe(.7, origin, -1.9)
        self.assertEqual(self.s.origin_height, -2.)
        self.s.stop(.8)
        self.assertFalse(self.s.world_available(.8))
        self.assertIsNone(self.s.origin_height)

    def test_hold_resume_stop(self):
        self.ready()
        self.c.command(0., 1., 0., 0.)
        self.s.pause(.2)
        self.assertEqual(self.c.advance(.4), (.2, 0., 0.))
        self.assertEqual(self.s.play(.4), "")
        self.assertEqual(self.c.advance(.6), (.2, 0., 0.))
        self.s.stop(.6)
        self.assertFalse(self.s.external)
        self.assertIsNone(self.s.origin)
        self.assertEqual(self.c.pose, STOP)

    def test_disagreement_and_reset(self):
        self.ready()
        self.c.command(0., 1., 0., 0.)
        self.c.advance(.25)
        self.s.observe(.25, Pose(10., 2., math.pi / 2))
        self.assertTrue(self.s.check(.3))
        self.s.observe(.4, Pose(10., 2.25, math.pi / 2))
        self.assertIsNone(self.s.mismatch_since)
        self.s.observe(.45, Pose(10., 2.25, math.pi))
        self.assertFalse(self.s.check(.96))
        self.assertIn("differs", self.s.fault)
        self.s.reset(.97)
        self.assertTrue(self.s.play(.97))
        self.s.observe(.98, Pose(10., 2.25, math.pi / 2))
        self.s.depth_at = .98
        self.assertIn("reset origin", self.s.play(.98))
        self.assertFalse(self.s.observe(.99, Pose(10., 2., math.pi / 2)))
        self.assertIn("reset origin", self.s.play(.99))
        self.assertTrue(self.s.observe(1., Pose(10., 2., math.pi / 2)))
        self.assertEqual(self.s.play(1.), "")

    def test_reset_requires_consecutive_origin_observations(self):
        self.ready()
        self.s.reset(.1)
        home = self.s.origin
        for stale, z in [(Pose(10., 2.01, home.yaw), 0.),
                         (Pose(10., 2., home.yaw + .02), 0.), (home, .01)]:
            self.assertFalse(self.s.observe(.2, home))
            self.assertFalse(self.s.observe(.3, stale, z))
            self.assertFalse(self.s.world_available(.3))
        self.assertFalse(self.s.observe(.4, home))
        self.s.lock_at = 1.5
        self.assertFalse(self.s.observe(1.5, home))
        self.assertTrue(self.s.observe(1.55, Pose(10., 2.001, home.yaw + math.tau)))
        self.assertTrue(self.s.world_available(1.55))
        self.s.reset(1.6)
        self.s.stop(1.7)
        self.assertFalse(self.s.placement_pending)

    def test_world_placement(self):
        self.ready()
        self.s.pause(.1)
        target = self.s.local_target(Pose(11., 7., -math.pi), .001)
        self.assertAlmostEqual(target.x, 5.)
        self.assertAlmostEqual(target.y, -1.)
        self.assertAlmostEqual(target.yaw, math.pi/2)
        for point, z in [(Pose(10., 7.001, 0.), 0.), (Pose(float("nan"), 0., 0.), 0.),
                         (self.s.origin, .1), (self.s.origin, float("inf"))]:
            with self.assertRaises(ValueError):
                self.s.local_target(point, z)
        self.s.place(.2, target)
        self.assertFalse(self.s.observe(.3, self.s.origin))
        self.assertFalse(self.s.observe(.4, Pose(11., 7., math.pi)))
        self.assertTrue(self.s.observe(.5, Pose(11., 7., -math.pi)))
        self.assertTrue(self.s.world_available(.5))
        self.s.reset(.6)
        self.assertEqual(self.c.pose, STOP)
        self.assertEqual(self.s.origin, Pose(10., 2., math.pi/2))

    def test_loss_is_latched(self):
        self.ready()
        self.s.lock_at = self.s.pose_at = 1.
        self.assertFalse(self.s.check(1.01))
        self.assertIn("RGB-D", self.s.fault)
        self.s.depth_at = 1.02
        self.assertFalse(self.s.check(1.02))
        self.assertEqual(self.s.play(1.03), "")
        self.assertFalse(self.s.check(2.1))
        self.assertIn("Lock", self.s.fault)

    def test_without_camera(self):
        s = Session(self.c)
        s.pause(0.)
        s.external = True
        s.lock_at = 0.
        self.assertEqual(s.play(0.), "")
        self.assertTrue(s.check(.9))
        self.assertFalse(s.check(1.1))
