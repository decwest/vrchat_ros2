"""Gazebo drive settings, signed ramps and control lifecycle."""
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.compatibility import Report
from vrchat_ros2_plugins.lifecycle import Session
from vrchat_ros2_plugins.profile import configure, read_profile
from vrchat_ros2_plugins.velocity import STOP, VelocityControl


def convert(name, fields):
    robot = ET.fromstring(f"""<robot name="cart"><link name="base_footprint"/>
        <gazebo><plugin name="gz::sim::systems::{name}">{fields}</plugin></gazebo>
        </robot>""")
    report = Report()
    configure(robot, "Cart", report=report)
    return read_profile(ET.fromstring(ET.tostring(robot))).limits, report.entries


class DriveLimits(unittest.TestCase):
    def test_specific_fields_override_generic_per_side(self):
        for name in ("MecanumDrive", "DiffDrive"):
            limits, entries = convert(name, """
                <max_linear_velocity>0.2</max_linear_velocity><max_velocity>0.3</max_velocity>
                <min_velocity>-0.1</min_velocity><min_angular_velocity>-0.4</min_angular_velocity>
                <min_acceleration>-0.5</min_acceleration><max_acceleration>0.7</max_acceleration>
                <min_linear_acceleration>-0.9</min_linear_acceleration>
                <max_angular_acceleration>1</max_angular_acceleration><max_jerk>2</max_jerk>""")
            self.assertEqual(limits, dict(max_linear_velocity=.2, max_angular_velocity=.3,
                min_linear_velocity=-.1, min_angular_velocity=-.4, min_linear_acceleration=-.9,
                min_angular_acceleration=-.5, max_linear_acceleration=.7, max_angular_acceleration=1.))
            status = {r["field"]: r["status"] for r in entries}
            self.assertEqual(status[name + ".max_jerk"], "IGNORED")
            self.assertEqual(status[name + ".min_acceleration"], "SUPPORTED")

    def test_other_systems(self):
        limits, entries = convert("VelocityControl", "<max_velocity>0.1</max_velocity>")
        self.assertEqual(limits, {})
        self.assertIn("VelocityControl.max_velocity", [r["field"] for r in entries if r["status"] == "IGNORED"])

    def test_invalid(self):
        for tag, v in [("max_velocity", "NaN"), ("min_linear_velocity", ".2"),
                       ("max_angular_acceleration", "-1"), ("min_acceleration", "0"),
                       ("min_velocity", "-inf"), ("max_acceleration", ""),
                       ("max_velocity", "0.2</max_velocity><max_velocity>0.3")]:
            with self.subTest(tag=tag, v=v), self.assertRaises(ValueError):
                convert("DiffDrive", f"<{tag}>{v}</{tag}>")

    def test_one_sided_limits(self):
        v = VelocityControl(0, 5, limits={"max_linear_velocity": .2, "max_angular_acceleration": .5})
        v.command(0, .5, -.5, 1.)
        self.assertEqual(v.velocity, (.2, -.5, 0.))
        v.advance(.2)
        self.assertAlmostEqual(v.velocity[2], .1)
        v.command(.2, -.7, 0., -1.)
        self.assertEqual(v.velocity, (-.7, 0., -1.))

    def test_diagonal_per_axis(self):
        v = VelocityControl(0, 5, limits={"max_linear_velocity": .2, "max_acceleration": 1.})
        v.command(0, .6, .6, .8)
        v.advance(.4)
        for value, expected in zip(v.velocity, (.2, .2, .4)):
            self.assertAlmostEqual(value, expected)

    def test_reversal_and_stop(self):
        for period in (.1, .025):
            v = VelocityControl(0, 5, drive="differential", limits=dict(
                min_velocity=-.1, max_velocity=.2, max_acceleration=.5, min_acceleration=-1.))
            for i in range(round(.6/period)):
                v.command(i*period, .5, 0., 0.)
            v.command(.6, -.5, 0., 0.)
            self.assertAlmostEqual(v.pose.x, .08)
            v.advance(.8)
            self.assertAlmostEqual(v.velocity[0], 0.)
            v.command(.95, *STOP)
            self.assertAlmostEqual(v.velocity[0], -.1)
            v.advance(1.15)
            self.assertAlmostEqual(v.velocity[0], 0.)
            self.assertAlmostEqual(v.pose.x, .08)

    def test_no_residual_motion(self):
        for action in ("pause", "reset", "timeout", "invalid", "boundary"):
            v = VelocityControl(0., .02 if action == "boundary" else 5.,
                                limits=dict(min_acceleration=-.2, max_acceleration=.5))
            session = Session(v)
            v.command(0., .5, 0., 0.)
            v.advance(.2)
            if action == "timeout":
                v.advance(1.)
                self.assertAlmostEqual(v.pose.x, .0625)
            elif action == "invalid":
                self.assertFalse(v.command(.2, math.nan, 0., 0.))
            elif action == "boundary":
                v.advance(.4)
                self.assertTrue(v.workspace_limited)
            else:
                getattr(session, action)(.2)
            self.assertEqual(v.velocity, STOP)
            self.assertEqual(v.target, STOP)
            pose = v.pose
            self.assertEqual(v.advance(2.), pose)

    def test_axis_switch_keeps_workspace_speed_guard(self):
        v = VelocityControl(0., 5., limits=dict(min_linear_acceleration=-.1))
        v.command(0., 1., 0., 0.)
        v.command(.1, 0., 1., 0.)
        for i in range(40):
            v.advance(.1+i*.01)
            self.assertLessEqual(math.hypot(*v.velocity[:2]), 1.+1e-12)
        self.assertFalse(v.command(.5, 1., 1., 0.))
