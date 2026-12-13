"""Wire-format checks independent of ROS 2 and the Windows capture backend."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.observation import DEPTH_BYTES, RGB_BYTES, newer, pack, unpack
from vrchat_ros2_plugins.pose import Observation, Pose


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.sample = Observation(42, Pose(-1, 2, -math.pi / 2), 0.08)

    def test_pose_only_and_complete_pair(self):
        self.assertEqual(unpack(pack(self.sample)), (self.sample, b"", b""))
        rgb, depth = bytes([17]) * RGB_BYTES, bytes([23]) * DEPTH_BYTES
        self.assertEqual(unpack(pack(self.sample, rgb, depth)), (self.sample, rgb, depth))
        with self.assertRaises(ValueError):
            pack(self.sample, rgb)

    def test_invalid(self):
        good = pack(self.sample)
        for payload in (b"", good + b"x", b"x" + good[1:], good[:-1],
                        pack(self.sample._replace(height=math.nan)),
                        pack(self.sample._replace(pose=Pose(0, 0, 4)))):
            self.assertIsNone(unpack(payload))

    def test_large_frames(self):
        from vrchat_ros2_plugins.observation import Assembler, packets
        a = Assembler()
        rgb = bytes(range(256)) * 225
        depth = bytes(range(256)) * 300
        chunks = packets(self.sample, rgb, depth)
        for i in (1, 1, 3, 0):
            self.assertIsNone(a.feed(chunks[i]))
        self.assertIsNone(a.feed(chunks[2][:-1]))
        self.assertEqual(a.feed(chunks[2]), (self.sample, rgb, depth))
        b = packets(self.sample._replace(network_ms=43), rgb, depth)
        for msg in (chunks[0], b[1], b[2], chunks[0], b[3]):
            self.assertIsNone(a.feed(msg))
        self.assertEqual(a.feed(b[0])[0].network_ms, 43)

    def test_ticks(self):
        self.assertTrue(newer(0, None))
        self.assertTrue(newer(42, 41))
        self.assertTrue(newer(2, 0xfffffffe))
        self.assertFalse(newer(42, 42))
        self.assertFalse(newer(41, 42))
        self.assertFalse(newer(0xfffffffe, 2))
