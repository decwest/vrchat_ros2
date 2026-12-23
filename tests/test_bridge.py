"""Run from the checkout with python -m unittest discover -s tests."""

import math
from pathlib import Path
import socket
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
for pkg in ("vrchat_ros2_bridge", "vrchat_ros2_plugins"):
    sys.path.insert(0, str(ROOT / "ros2" / pkg))

from vrchat_ros2_bridge import osc
from vrchat_ros2_plugins import scan


class PoseTests(unittest.TestCase):
    def test_yaw_compensation_is_opt_in_and_wraps_before_mapping(self):
        angle = math.radians(10)
        for compensate, expected in [(False, 10.0), (True, 10.11187756)]:
            for sign in (-1, 1):
                packet = osc.pose_packets(0, 0, sign * (math.tau + angle), compensate=compensate)[2]
                self.assertAlmostEqual(-180 * next(osc.messages(packet))[1], sign * expected, places=5)

    def test_frame(self):
        values = dict(item for data in osc.pose_packets(2, 1, math.pi / 2)
                      for item in osc.messages(data))
        self.assertAlmostEqual(values[osc.PREFIX + "X"], -0.2)
        self.assertAlmostEqual(values[osc.PREFIX + "Z"], 0.4)
        self.assertAlmostEqual(values[osc.PREFIX + "Yaw"], -0.5)
        self.assertIs(values[osc.PREFIX + "Lock"], True)

    def test_limits_and_wrap(self):
        for value in (5.01, -5.01, math.nan, math.inf):
            with self.assertRaises(ValueError):
                osc.pose_packets(value, 0, 0)
        yaw = osc.pose_packets(-5, 5, 1.5 * math.pi)[2]
        self.assertAlmostEqual(next(osc.messages(yaw))[1], 0.5)

    def test_wire_format(self):
        self.assertEqual(osc.packet("X", 0.5),
                         b"/avatar/parameters/VRCROS_X\0,f\0\0\x3f\x00\x00\x00")
        self.assertEqual(osc.packet("Lock", False)[-4:], b",F\0\0")

    def test_malformed_packets(self):
        for bad in (b"", b"\xff\x00\x00\x00", b"/abc", b"#bundle\0", b"/x\0!"):
            with self.assertRaises(ValueError):
                list(osc.messages(bad))


class ScanTests(unittest.TestCase):
    def setUp(self):
        self.rays = scan.ScanBuffer(0.25)

    def beam(self, i, value, stamp=1.0):
        self.rays.update(osc.PREFIX + f"R{i:02d}_Ratio", value, stamp)

    def test_scan_and_miss(self):
        self.beam(0, 1.0)
        self.beam(9, 0.5)
        self.beam(18, 0.0)
        data = self.rays.take(1.0)
        self.assertEqual(len(data), 19)
        self.assertEqual(data[0], math.inf)
        self.assertEqual(data[9], 2.5)
        self.assertTrue(math.isnan(data[1]) and math.isnan(data[18]))
        self.assertAlmostEqual(scan.ANGLE_MIN + 9 * scan.ANGLE_STEP, 0)
        self.assertIsNone(self.rays.take(1.01))

    def test_scan_diagnostics_do_not_consume_or_refresh_samples(self):
        self.assertEqual(self.rays.statistics(0)[1]["scan_state"], "waiting")
        self.beam(0, 1.)
        self.beam(1, .5)
        self.beam(2, 0.)
        _, stats = self.rays.statistics(1.25)
        self.assertEqual((stats["scan_state"], stats["scan_hits"], stats["scan_misses"],
                          stats["scan_unknown"]), ("receiving", "1", "1", "17"))
        self.assertEqual(self.rays.take(1.25)[1], 2.5)
        last, stats = self.rays.statistics(1.26)
        self.assertEqual((last, stats["scan_state"], stats["scan_unknown"]), (1., "stale", "19"))
        self.assertIsNone(self.rays.take(1.26))
        self.rays.clear()
        self.assertEqual(self.rays.statistics(2)[1]["scan_state"], "waiting")

    def test_expiry_and_avatar_reset(self):
        self.beam(9, 0.1)
        self.beam(10, 0.2, 1.3)
        self.assertTrue(math.isnan(self.rays.take(1.3)[9]))
        self.rays.update("/avatar/change", "new", 1.31)
        self.beam(9, 0.3, 1.32)
        self.assertTrue(math.isnan(self.rays.take(1.32)[10]))

    def test_invalid(self):
        for ratio in (-0.01, 1.01, math.nan, True, 1, "x"):
            self.beam(4, ratio)
        self.beam(19, 0.1)
        self.assertIsNone(self.rays.take(1.0))
        with self.assertRaises(ValueError):
            scan.ScanBuffer(0)

    def test_real_udp_bundle(self):
        beams = (osc.packet("R00_Ratio", 0.25), osc.packet("R18_Ratio", 1.0))
        bundle = b"#bundle\0" + struct.pack(">Q", 1)
        for element in beams:
            bundle += struct.pack(">I", len(element)) + element
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as server, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
            server.bind(("127.0.0.1", 0))
            server.setblocking(False)
            client.sendto(bundle[:-1], server.getsockname())
            client.sendto(bundle, server.getsockname())
            import select
            self.assertTrue(select.select([server], [], [], 2.0)[0])
            osc.receive(server, self.rays, 1.0)
        data = self.rays.take(1.0)
        self.assertEqual(data[0], 1.25)
        self.assertEqual(data[-1], math.inf)
