"""Tests for the optical marker and the alternate Contact measurement."""

import csv
from contextlib import redirect_stdout
import io
import math
import os
from pathlib import Path
import re
import struct
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import pose_trial
import pose_report
import shader_stream
from vrchat_ros2_plugins.observation import pack
from vrchat_ros2_bridge import osc
from vrchat_ros2_plugins.pose import CONTACT_FIELDS, Pose, contact_pose, decode_grid


def grid(payload, cell=4):
    """Expand a 32-byte wire packet into square pixel cells."""
    pixels = bytearray()
    for row in struct.unpack(">8I", payload):
        line = b"".join(bytes((v, v, v, 255)) * cell
                        for i in reversed(range(32))
                        for v in [255 if (row >> i) & 1 else 0])
        pixels.extend(line * cell)
    return pixels


# Bits read from a Unity 2022.3.22f1 D3D11 render at (1.234, -0.02, -2.345), Y = -37°.
GPU = bytes.fromhex("56505231000000003f9df3b6bca3d70ac016147bbf1a108c3f4c73615029f036")


class GridTests(unittest.TestCase):
    @unittest.skipUnless(os.getenv("VRCROS_GPU_LOG"), "Unity render log not provided")
    def test_render_log(self):
        text = Path(os.environ["VRCROS_GPU_LOG"]).read_text(encoding="utf-8", errors="replace")
        packets = re.findall(r"^VPR1_GPU (\d+) ([0-9A-F]{64})", text, re.MULTILINE)
        self.assertEqual([idx for idx, _ in packets], list("01234"))
        expected = [(0, 0, 0, 0.08), (2, 1.25, -90, 0.08),
                    (-2.345, -1.234, 37, -0.02), (5, -5, -179.75, 1), (0, 0, 0, 0.08)]
        for (_, raw), (x, y, yaw, height) in zip(packets, expected):
            sample = decode_grid(grid(bytes.fromhex(raw)))
            self.assertIsNotNone(sample)
            self.assertLess(math.hypot(sample.pose.x - x, sample.pose.y - y), 1e-5)
            self.assertAlmostEqual(sample.height, height, places=5)
            self.assertAlmostEqual(math.degrees(sample.pose.yaw), yaw, places=4)
        stops = re.findall(r"^VPR1_FX (\d+) ([0-9A-F]{64})", text, re.MULTILINE)
        self.assertEqual([idx for idx, _ in stops], list("012345"))
        observations = [decode_grid(grid(bytes.fromhex(raw))) for _, raw in stops]
        self.assertTrue(all(observations))
        expected = [(0, 0, 0), (0, 0, 0), (1, 0, 0), (1, 0, 90), (1, 0.6, 90), (1, 0, 90)]
        for sample, (x, y, yaw) in zip(observations, expected):
            pose = sample.pose.relative_to(observations[0].pose)
            self.assertLess(math.hypot(pose.x - x, pose.y - y), 1e-5)
            self.assertAlmostEqual(math.degrees(pose.yaw), yaw, places=4)

    def test_compact_grid(self):
        pixels = grid(GPU, 2)
        self.assertEqual(len(pixels), 64 * 16 * 4)
        self.assertEqual(decode_grid(pixels), decode_grid(grid(GPU)))
        self.assertIsNone(decode_grid(pixels[:-1]))
        pixels[-3] ^= 255
        self.assertIsNone(decode_grid(pixels))

    def test_desktop_urdf_reader(self):
        xml = (b'<robot><link name="base_footprint"/>'
               b'<vrchat drive="omni" pose="desktop"/></robot>')
        argv = ["shader_stream.py", "--urdf", "test.urdf", "--publish", "9010"]
        with patch.object(sys, "argv", argv), patch.object(Path, "read_bytes", return_value=xml), \
                patch.object(shader_stream, "GridReader") as reader, \
                patch.object(shader_stream.socket, "socket") as udp, \
                patch.object(shader_stream.time, "sleep"), patch("builtins.print"):
            frame = ("ok", grid(GPU, 2))
            reader.return_value.grab.side_effect = [frame, frame, ("obscured", None), KeyboardInterrupt]
            shader_stream.main()
            self.assertEqual(reader.return_value.grab.call_count, 4)
            for call in reader.return_value.grab.call_args_list:
                self.assertEqual(call.args, (64, 16))
            udp.return_value.__enter__.return_value.sendto.assert_called_once_with(
                pack(decode_grid(grid(GPU))), ("127.0.0.1", 9010))

    def test_actual_shader_packet(self):
        measurement = decode_grid(grid(GPU))
        self.assertEqual(measurement.network_ms, 0)
        self.assertAlmostEqual(measurement.height, -0.02)
        self.assertAlmostEqual(measurement.pose.x, -2.345)
        self.assertAlmostEqual(measurement.pose.y, -1.234)
        self.assertAlmostEqual(math.degrees(measurement.pose.yaw), 37, places=4)

    def test_unreadable_or_corrupt(self):
        self.assertIsNone(decode_grid(b""))
        self.assertIsNone(decode_grid(bytes(128 * 32 * 4)))
        for i in range(32):
            data = bytearray(GPU)
            data[i] ^= 1
            self.assertIsNone(decode_grid(grid(data)))

    def test_malformed_coordinates_even_with_valid_checksum(self):
        for pos, fx, fz in [(math.inf, 0, 1), (0, math.nan, 1), (0, 0, 0), (0, 1, 1)]:
            payload = struct.pack(">II5f", 0x56505231, 42, pos, 0, 0, fx, fz)
            check = 2166136261
            for word in struct.unpack(">7I", payload):
                check = ((check ^ word) * 16777619) & 0xffffffff
            self.assertIsNone(decode_grid(grid(payload + struct.pack(">I", check))))

    def test_nonzero_origin_and_wrap(self):
        motion = Pose(3, 5, -math.pi).relative_to(Pose(4, 3, math.pi / 2))
        for observed, expected in zip(motion, (2, 1, math.pi / 2)):
            self.assertAlmostEqual(observed, expected)

    def test_observe_does_not_fill_gaps_or_repeats(self):
        obs = decode_grid(grid(GPU))
        reader = Mock()
        reader.read.side_effect = [("ok", obs), ("obscured", None),
                                   ("ok", obs), ("ok", obs._replace(network_ms=1))]
        stream = io.StringIO()
        with patch.object(pose_trial.time, "perf_counter", side_effect=range(10)), \
                patch.object(pose_trial.time, "sleep"), patch("builtins.print"):
            pose_trial.record(reader, csv.writer(stream), None, 8)
        rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual([row["grid"] for row in rows], ["ok", "obscured", "repeat", "ok"])
        self.assertEqual([row["relative_x"] for row in rows], ["0.0", "", "", "0.0"])
        self.assertTrue(all(row["cmd_x"] == "" for row in rows))

    def test_no_capture_when_marker_is_covered_or_minimized(self):
        reader = pose_trial.GridReader.__new__(pose_trial.GridReader)
        reader.user, reader.window, reader.capture = Mock(), 101, Mock()
        reader.user.IsIconic.return_value = True
        self.assertEqual(reader.read(), ("unavailable", None))
        reader.user.IsIconic.return_value = False
        reader.user.WindowFromPoint.side_effect = [101, 101, 102]
        self.assertEqual(reader.read(), ("obscured", None))
        reader.capture.grab.assert_not_called()
        reader.user.WindowFromPoint.side_effect = [101] * 4
        reader.capture.grab.return_value.raw = bytes(128 * 32 * 4)
        self.assertEqual(reader.read(), ("invalid", None))
        reader.capture.grab.assert_called_once()

    def test_release_lock_on_capture_error(self):
        reader, sock = Mock(), Mock()
        reader.read.side_effect = RuntimeError("capture stopped")
        sock.recv.side_effect = BlockingIOError
        with patch.object(pose_trial.time, "sleep"), self.assertRaisesRegex(RuntimeError, "capture stopped"):
            pose_trial.record(reader, csv.writer(io.StringIO()), sock, 0)
        self.assertEqual(sock.sendto.call_args_list[-2].args[0], osc.packet("Lock", True))
        self.assertEqual(sock.sendto.call_args_list[-1].args[0], osc.packet("Lock", False))

    def test_reference_waits_for_stationary_origin(self):
        for t in (1.41, 1.89):
            self.assertEqual(pose_trial.trajectory(t), ("hold", Pose(0, 0, 0)))
        self.assertEqual(pose_trial.trajectory(1.91), ("origin", Pose(0, 0, 0)))
        self.assertEqual(pose_trial.trajectory(3.41)[0], "forward")
        self.assertIsNone(pose_trial.trajectory(20.41))

    def test_checkpoints_are_static_in_bounds_and_return_to_origin(self):
        self.assertEqual(pose_trial.trajectory(2, True), ("origin", Pose(0, 0, 0)))
        for i, point in enumerate(pose_trial.CHECKPOINTS):
            for dt in (0.01, 1.49):
                self.assertEqual(pose_trial.trajectory(3.4 + 1.5 * i + dt, True), point)
            self.assertEqual(len(osc.pose_packets(*point[1])), 4)
        self.assertEqual(pose_trial.trajectory(15.3, True)[1], Pose(0, 0, 0))
        self.assertIsNone(pose_trial.trajectory(15.5, True))

    def test_yaw_experiment_inverts_45_degree_blend(self):
        for degree in range(-180, 181):
            angle = math.radians(degree)
            sent = osc.compensate_yaw(angle)
            start = math.radians(45 * (degree // 45))
            t = (sent - start) / (math.pi / 4)
            blended = (1 - t) + t * complex(math.cos(math.pi / 8), math.sin(math.pi / 8))
            result = start + 2 * math.atan2(blended.imag, blended.real)
            self.assertAlmostEqual(result, angle, places=12)
            if degree % 45 == 0:
                self.assertAlmostEqual(sent, angle)

    def test_stops_report_missing_source_and_wrapped_turn(self):
        rows = [dict(elapsed_s=str(t), phase="end", grid="ok", cmd_x="1", cmd_y="0",
                     cmd_yaw=str(math.pi / 2), relative_x="1.001", relative_y="0",
                     relative_yaw=str(-3 * math.pi / 2), contact_x="") for t in (0, 0.1, 0.7)]
        with redirect_stdout(io.StringIO()) as output:
            pose_report.summarize(rows)
        lines = output.getvalue().splitlines()
        self.assertEqual(lines[-2].split(), ["end", "relative", "1", "1.001", "0.000",
                                             "90.000", "1.0000", "0.00000"])
        self.assertEqual(lines[-1].split(), ["end", "contact", "0"])

    def test_previous_command_stays_within_each_trial(self):
        def row(t, x, measured):
            return dict(elapsed_s=str(t), phase="forward", cmd_x=str(x), cmd_y="0",
                        cmd_yaw="0", relative_x=str(measured), relative_y="0",
                        relative_yaw="0", contact_x="")
        with redirect_stdout(io.StringIO()) as output:
            pose_report.compare([[row(0, 0, 0), row(0.03, 0.01, 0)],
                                 [row(0, 1, 1), row(0.03, 1.01, 1)]])
        lines = output.getvalue().splitlines()
        self.assertEqual(lines[-2].split()[:4], ["moving", "relative-cmd", "4", "10.00000/10.00000"])
        self.assertEqual(lines[-1].split()[:4], ["prevCmd", "relative-cmd", "2", "0.00000/0.00000"])


class ContactTests(unittest.TestCase):
    def test_left_turn_and_partial_or_invalid_updates(self):
        values = dict(zip(CONTACT_FIELDS, (-0.075, 0.125, -0.2, 0.125)))
        self.assertEqual(contact_pose(values), Pose(1, 0.6, math.pi / 2))
        for bad in (math.inf, math.nan, True, -0.075, 1.0):
            values[CONTACT_FIELDS[2]] = bad
            self.assertIsNone(contact_pose(values))
        del values[CONTACT_FIELDS[2]]
        self.assertIsNone(contact_pose(values))

    def test_separate_ages_invalid_input_and_avatar_change(self):
        buf = pose_trial.Contacts()
        for i, field in enumerate(CONTACT_FIELDS):
            buf.update(osc.PREFIX + field, i * 0.01, i + 1)
        self.assertEqual(list(buf.times.values()), [1, 2, 3, 4])
        buf.update(osc.PREFIX + CONTACT_FIELDS[1], math.nan, 5)
        self.assertNotIn(CONTACT_FIELDS[1], buf.values)
        self.assertNotIn(CONTACT_FIELDS[1], buf.times)
        buf.update("/avatar/change", "new", 6)
        self.assertFalse(buf.times)
        self.assertFalse(buf.values)
        self.assertTrue(buf.changed)


if __name__ == "__main__":
    unittest.main()
