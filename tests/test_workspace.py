"""Planar workspace contract across prepared profiles, odometry and OSC."""
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
for path in ("ros2/vrchat_ros2_bridge", "ros2/vrchat_ros2_plugins", "tools"):
    sys.path.insert(0, str(ROOT / path))

from pilot import Pilot
from vrchat_ros2_bridge.osc import EXTENT, PREFIX, messages, pose_packets
from vrchat_ros2_plugins.lifecycle import Session
from vrchat_ros2_plugins.profile import configure, read_profile
from vrchat_ros2_plugins.velocity import DEFAULT_EXTENT, STOP, VelocityControl


def robot(extra=""):
    return ET.fromstring(f'<robot name="demo"><link name="base_footprint"/>{extra}</robot>')


class WorkspaceTests(unittest.TestCase):
    def test_legacy(self):
        r = robot()
        configure(r, "Demo", "omni")
        self.assertNotIn("workspace_extent", r.find("vrchat").attrib)
        self.assertEqual(read_profile(r).workspace_extent, DEFAULT_EXTENT)
        self.assertEqual(EXTENT, 5.)
        self.assertEqual(pose_packets(2, -1, 0), pose_packets(2, -1, 0, extent=5))
        with self.assertRaises(ValueError):
            pose_packets(5.001, 0, 0)

    def test_source_and_cli(self):
        for src, cli in [("", 100.), ('<vrchat_workspace extent="100"/>', None),
                         ('<vrchat_workspace extent="100"/>', 100.)]:
            r = robot(src)
            configure(r, "Demo", "omni", extent=cli)
            self.assertIsNone(r.find("vrchat_workspace"))
            profile = read_profile(ET.fromstring(ET.tostring(r)))
            self.assertEqual(profile.workspace_extent, 100.)
            self.assertEqual(profile.scan_max, 5.)

    def test_split_profile(self):
        r = robot('<vrchat_workspace extent="100" position_sync="split"/>')
        configure(r, "Demo", "omni")
        self.assertTrue(read_profile(r).split_position)
        with self.assertRaises(ValueError):
            configure(robot('<vrchat_workspace extent="100" position_sync="split"/>'),
                      "Demo", "omni", position_sync="single")
        with self.assertRaises(ValueError):
            read_profile(robot('<vrchat drive="omni" position_sync="invalid"/>'))

    def test_split_bundle(self):
        for extent in (5, 100, 200):
            for i in range(-127, 127):
                for offset in (0, .49999, .5, .50001, 1):
                    x = max(-extent, min(extent, extent * (i + offset) / 127))
                    bundle, = pose_packets(x, x, math.pi / 2, extent=extent, split=True)
                    self.assertEqual(bundle[:16], b"#bundle\0" + (1).to_bytes(8, "big"))
                    data = dict(messages(bundle))
                    self.assertIs(data[PREFIX + "Lock"], True)
                    self.assertEqual(data[PREFIX + "Yaw"], -.5)
                    for axis, target in (("X", -x), ("Z", x)):
                        coarse, fine = (data[PREFIX + axis + k] for k in ("", "Fine"))
                        self.assertLessEqual(max(abs(coarse), abs(fine)), 1)
                        self.assertAlmostEqual(extent * (coarse + fine / 254), target, places=4)
                        peer = extent * (round(coarse * 127) + round(fine * 127) / 254) / 127
                        self.assertLessEqual(abs(peer - target), extent / (2 * 254 * 127) + 1e-6)

    def test_invalid(self):
        item = '<vrchat_workspace extent="100"/>'
        for src in [item * 2, item, '<vrchat_workspace/>', '<vrchat_workspace extent="5" extra="x"/>']:
            with self.assertRaises(ValueError):
                configure(robot(src), "Demo", "omni", extent=25.)
        for val in (0., -.1, .001, 201., math.inf, math.nan):
            with self.assertRaises(ValueError):
                read_profile(robot(f'<vrchat drive="omni" workspace_extent="{val}"/>'))
            with self.assertRaises(ValueError):
                VelocityControl(0, val)

    def test_each_axis_and_recovery(self):
        for extent in (5, 10, 25, 50, 100, 200):
            for vx, vy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
                c = VelocityControl(0, extent)
                for i in range(4*extent + 1):
                    self.assertTrue(c.command(i/4, vx, vy, 0))
                c.advance(extent + .25)
                self.assertEqual(c.pose, (extent*vx, extent*vy, 0))
                self.assertEqual(c.velocity, STOP)
                self.assertTrue(c.workspace_limited)
                c.command(extent+.25, -vx, -vy, 0)
                c.advance(extent+.5)
                self.assertFalse(c.workspace_limited)
                self.assertEqual(c.pose, ((extent-.25)*vx, (extent-.25)*vy, 0))

    def test_corner_and_yaw(self):
        for e in (5, 10, 25, 50, 100, 200):
            parts = pose_packets(e, -e, math.pi/2, extent=e)
            data = dict(item for p in parts for item in messages(p))
            self.assertEqual([data[PREFIX + k] for k in ("X", "Z", "Yaw")], [1., 1., -.5])
            with self.assertRaises(ValueError):
                pose_packets(0, -e-.001, 0, extent=e)

    def test_reset_clears_limit(self):
        c = VelocityControl(0, .1)
        s = Session(c)
        c.command(0, 1, 0, 0)
        c.advance(.2)
        self.assertTrue(c.workspace_limited)
        s.reset(.2)
        self.assertFalse(c.workspace_limited)

    def test_pilot_scale_survives_follow(self):
        p = Pilot(0., 100.)
        p.event("Follow", 0.)
        p.event("Anchor", 0.)
        p.event("Forward", 0.)
        for i in range(1, 21):
            p.advance(i/10)
        self.assertAlmostEqual(dict(messages(p.output()[1]))[PREFIX+"Z"], .005)
