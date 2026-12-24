"""Check screen decoding and pose-only fallback without a desktop or GPU."""

import csv
import importlib.util
import io
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import shader_stream
from spout_reader import SpoutReader
from vrchat_ros2_plugins.observation import unpack
from vrchat_ros2_plugins.pose import Observation, Pose


def panel():
    # Constant 2 m plane. 1000 two-millimetre steps = 0x3e8, check nibble 0xf.
    word = 0x3e8f
    pixels = bytearray(480 * 240 * 4)
    for i in range(16):
        y, x = divmod(i, 4)
        v = 255 if word & (1 << (15 - i)) else 0
        for row in range(y, 240, 4):
            pixels[(row * 480 + 160 + x) * 4 + 1:(row + 1) * 480 * 4:16] = bytes([v]) * 80
    pixels[481 * 4:482 * 4] = bytes((30, 20, 10, 255))
    return pixels


class SpoutTests(unittest.TestCase):
    def test_pose_profile_reads_only_marker(self):
        args = SimpleNamespace(camera=False, spout="sender", publish=9010, seconds=2)
        reader, sock = Mock(), Mock()
        sample = Observation(10, Pose(0, 0, 0), 0.08)
        reader.grab.return_value = ("ok", bytes(128 * 32 * 4))
        with patch.object(shader_stream, "decode_grid", return_value=sample), \
                patch.object(shader_stream.time, "perf_counter", side_effect=range(4)), \
                patch.object(shader_stream.time, "sleep"), patch("builtins.print"):
            shader_stream.stream(args, reader, sock, None)
        reader.grab.assert_called_once_with(128, 32)
        self.assertEqual(unpack(sock.sendto.call_args.args[0]), (sample, b"", b""))

    def test_sender_loss_resize_and_crop(self):
        reader = SpoutReader("wanted")
        reader.receiver = r = Mock()
        reader.format = 1
        r.getSenderList.return_value = ["other"]
        self.assertEqual(reader.grab(2, 1), ("no_sender", None))
        r.receiveImage.assert_not_called()
        r.getSenderList.return_value = ["wanted"]
        r.getSenderWidth.return_value = 11
        r.getSenderHeight.return_value = 9
        r.isUpdated.return_value = False
        self.assertEqual(reader.grab(2, 1), ("resizing", None))
        r.getSenderFormat.return_value = 87  # BGRA8
        reader.buffer[384:392] = b"12345678"
        self.assertEqual(reader.grab(2, 1), ("ok", b"12345678"))
        r.getSenderFormat.return_value = 28  # VRChat RGBA8
        self.assertEqual(reader.grab(2, 1), ("ok", b"32147658"))
        self.assertEqual(reader.buffer[384:392], b"12345678")
        r.receiveImage.return_value = False
        self.assertEqual(reader.grab(2, 1), ("unavailable", None))
        r.getSenderWidth.return_value = 9
        r.receiveImage.return_value = True
        self.assertEqual(reader.grab(2, 1), ("resizing", None))
        self.assertEqual(reader.grab(2, 1), ("too_small", None))


@unittest.skipUnless(importlib.util.find_spec("numpy"), "camera tests require NumPy")
class CameraTests(unittest.TestCase):
    def test_bits_orientation_and_rejection(self):
        import numpy as np
        from camera_grid import decode_camera
        pixels = panel()
        rgb, depth, fraction = decode_camera(pixels)
        self.assertEqual(fraction, 1)
        self.assertEqual(rgb[0, 0].tolist(), [10, 20, 30])
        self.assertTrue((depth == 2).all())
        for i in range(241):  # 5% + one cell
            y, x = divmod(i, 80)
            pixels[(4 * y * 480 + 160 + x * 4) * 4 + 1] ^= 255
            if i == 239:
                _, depth, fraction = decode_camera(pixels)
                self.assertEqual(fraction, .95)
                self.assertTrue(np.isnan(depth[:3]).all())
                self.assertTrue((depth[3:] == 2).all())
        self.assertEqual(decode_camera(pixels), (None, None, 4559 / 4800))
        self.assertEqual(decode_camera(pixels[:-1]), (None, None, 0.0))

    def test_pair_gap_repeat_recovery(self):
        args = SimpleNamespace(camera=True, publish=9010, seconds=8)
        sock, reader = Mock(), Mock()
        csv_log = io.StringIO()
        sample = Observation(10, Pose(0, 0, 0), 0.08)
        fresh = bytes(480 * 152 * 4) + panel()
        missing = bytes(len(fresh))
        reader.grab.side_effect = [("ok", pixels) for pixels in (fresh, missing, fresh, fresh)]
        observations = [sample._replace(network_ms=t) for t in (10, 11, 11, 12)]
        with patch.object(shader_stream, "decode_grid", side_effect=observations), \
                patch.object(shader_stream.time, "perf_counter", side_effect=range(10)), \
                patch.object(shader_stream.time, "sleep"), patch("builtins.print"):
            shader_stream.stream(args, reader, sock, csv.writer(csv_log))
        rows = list(csv.DictReader(io.StringIO(csv_log.getvalue())))
        self.assertEqual([r["status"] for r in rows], ["ok", "pose_only", "old_tick", "ok"])
        self.assertEqual(rows[1]["intact_fraction"], "0.0")
        self.assertEqual(rows[-1]["rgb_change"], "")
        sent = [unpack(call.args[0]) for call in sock.sendto.call_args_list]
        self.assertEqual([s.network_ms for s, _, _ in sent], [10, 11, 12])
        self.assertEqual(sent[1][1:], (b"", b""))
        self.assertEqual(sent[2][1][:3], bytes((10, 20, 30)))
        self.assertEqual(struct.unpack_from("<f", sent[2][2])[0], 2.0)
