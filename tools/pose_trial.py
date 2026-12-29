"""Windows-only local pose experiment. Store measurements, never screen images."""

import argparse
import csv
import ctypes
from ctypes import wintypes
import math
from pathlib import Path
import socket
import sys
import time

for pkg in ("vrchat_ros2_bridge", "vrchat_ros2_plugins"):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / pkg))

from vrchat_ros2_bridge import osc
from vrchat_ros2_plugins.velocity import workspace_extent
from vrchat_ros2_plugins.pose import CONTACT_FIELDS, Pose, contact_pose, decode_grid


class GridReader:
    """Read the visible VRChat marker and optional camera panel in physical pixels."""

    def __init__(self):
        import mss
        self.user = ctypes.windll.user32
        self.user.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
        self.user.FindWindowW.argtypes = [wintypes.LPCWSTR, wintypes.LPCWSTR]
        self.user.FindWindowW.restype = wintypes.HWND
        self.user.WindowFromPoint.argtypes = [wintypes.POINT]
        self.user.WindowFromPoint.restype = wintypes.HWND
        self.user.ClientToScreen.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.POINT)]
        self.user.IsIconic.argtypes = [wintypes.HWND]
        self.window = self.user.FindWindowW("UnityWndClass", "VRChat")
        if not self.window:
            raise RuntimeError("Open desktop VRChat first")
        self.capture = mss.mss()

    def grab(self, width=128, height=32):
        """Grab the pose marker, optionally with its adjoining camera panel."""
        point = wintypes.POINT(8, 8)
        if self.user.IsIconic(self.window) or not self.user.ClientToScreen(self.window, ctypes.byref(point)):
            return "unavailable", None
        corners = [(x, y) for x in (0, min(width, 128) - 1) for y in (0, min(height, 32) - 1)]
        if height > 32:
            corners.extend((x, y) for x in (0, 80, 159, 320, width - 1)
                           for y in (152, 212, 272, height - 1))
        for dx, dy in corners:
            if self.user.WindowFromPoint(wintypes.POINT(point.x + dx, point.y + dy)) != self.window:
                return "obscured", None
        patch = self.capture.grab((point.x, point.y, point.x + width, point.y + height))
        return "ok", patch.raw

    def read(self):
        state, pixels = self.grab()
        if pixels is None:
            return state, None
        sample = decode_grid(pixels)
        return ("ok" if sample else "invalid"), sample


class Contacts:
    def __init__(self):
        self.values = {}
        self.times = {}
        self.changed = False

    def update(self, address, value, now):
        if address == "/avatar/change":
            self.values.clear()
            self.times.clear()
            self.changed = True
        elif address.startswith(osc.PREFIX):
            field = address[len(osc.PREFIX):]
            if field not in CONTACT_FIELDS:
                return
            if type(value) is float and math.isfinite(value):
                self.values[field] = value
                self.times[field] = now
            else:
                self.values.pop(field, None)
                self.times.pop(field, None)


# Move all four measured Contact axes during setup. A constant value may
# otherwise never be sent. Keep the following reference period stationary.
SETUP = (
    ("prime", 0.6, Pose(0.12, 0.12, 0.2)),
    ("settle", 0.8, Pose(0, 0, 0)),
    # The first sample after sending zero can still show the previous pose.
    ("hold", 0.5, Pose(0, 0, 0)),
    ("origin", 1.5, Pose(0, 0, 0)),
)

LEGS = SETUP + (
    ("forward", 5.0, Pose(1, 0, 0)),
    ("straight_end", 1.0, Pose(1, 0, 0)),
    ("left", 2.0, Pose(1, 0, math.pi / 2)),
    ("left_end", 1.0, Pose(1, 0, math.pi / 2)),
    ("approach", 3.0, Pose(1, 0.6, math.pi / 2)),
    ("near", 1.0, Pose(1, 0.6, math.pi / 2)),
    ("return", 3.0, Pose(1, 0, math.pi / 2)),
    ("end", 1.0, Pose(1, 0, math.pi / 2)),
)

# Static placement only. Include angles between the FX blend tree's 45° keys.
CHECKPOINTS = (
    ("check_10", Pose(1, 0, math.radians(10))),
    ("check_35", Pose(1, 0, math.radians(35))),
    ("check_neg10", Pose(1, 0, math.radians(-10))),
    ("check_fr", Pose(5, -5, 0)),
    ("check_fl", Pose(5, 5, math.pi / 2)),
    ("check_bl", Pose(-5, 5, math.pi)),
    ("check_br", Pose(-5, -5, -math.pi / 2)),
    ("check_back", Pose(0, 0, 0)),
)


def trajectory(t, checkpoints=False):
    start = Pose(0, 0, 0)
    for phase, duration, goal in (SETUP if checkpoints else LEGS):
        if t < duration:
            return phase, Pose(*(a + (b - a) * t / duration for a, b in zip(start, goal)))
        start = goal
        t -= duration
    if checkpoints:
        index = int(t / 1.5)
        if index < len(CHECKPOINTS):
            return CHECKPOINTS[index]
    return None


def record(reader, writer, sock, observe, checkpoints=False, compensate=False, extent=osc.EXTENT, split=False):
    target = ("127.0.0.1", 9000)
    contacts = Contacts()
    empty = ("", "", "")
    last_tick = reference = None
    total = frames = repeated = valid = 0
    if sock:
        sock.bind(("127.0.0.1", 9001))
        sock.setblocking(False)
        sock.sendto(osc.packet("Lock", False), target)
        time.sleep(0.5)
    writer.writerow(["elapsed_s", "read_unix_ns", "phase", "cmd_x", "cmd_y", "cmd_yaw", "sent_yaw", "grid",
                     "network_ms", "world_x", "world_y", "world_yaw", "height_m",
                     "relative_x", "relative_y", "relative_yaw",
                     "contact_x", "contact_y", "contact_yaw",
                     *CONTACT_FIELDS, *("age_" + k + "_s" for k in CONTACT_FIELDS)])
    start = time.perf_counter()
    try:
        while True:
            t = time.perf_counter() - start
            if sock:
                leg = trajectory(t, checkpoints)
                if not leg:
                    break
                phase, cmd = leg
                osc.receive(sock, contacts, t)
                if contacts.changed:
                    raise RuntimeError("Avatar changed. Restart the trial with a new reference.")
                sent_yaw = osc.compensate_yaw(cmd.yaw) if compensate else cmd.yaw
                for packet in osc.pose_packets(cmd.x, cmd.y, sent_yaw, extent=extent, split=split):
                    sock.sendto(packet, target)
            else:
                if t >= observe:
                    break
                phase, cmd, sent_yaw = "observe", empty, ""
            state, sample = reader.read()
            read_ns = time.time_ns()
            total += 1
            if sample and sample.network_ms == last_tick:
                state = "repeat"
                repeated += 1
                sample = None
            if sample:
                last_tick = sample.network_ms
                frames += 1
                if reference is None and phase in ("origin", "observe"):
                    reference = sample.pose
            relative = sample.pose.relative_to(reference) if sample and reference else empty
            world = (last_tick, *sample.pose, sample.height) if sample else ("",) * 5
            estimate = contact_pose(contacts.values)
            if estimate:
                valid += 1
            ages = (t - contacts.times[k] if k in contacts.times else "" for k in CONTACT_FIELDS)
            axes = (contacts.values.get(k, "") for k in CONTACT_FIELDS)
            writer.writerow([t, read_ns, phase, *cmd, sent_yaw, state, *world, *relative,
                             *(estimate or empty), *axes, *ages])
            time.sleep(max(0, 1 / 30 - (time.perf_counter() - start - t)))
    finally:
        if sock:
            sock.sendto(osc.packet("Lock", False), target)
    print(f"Samples {total}, distinct shader frames {frames}, repeats {repeated}, "
          f"missing {total - frames - repeated}, "
          f"Contact snapshots (including held values) {valid}")
    if not reference:
        print("No valid shader reference. Check the local pose test avatar and window visibility.")
    if sock:
        print("Received Contact axes:", ", ".join(sorted(contacts.values)) or "none")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--compensate-yaw", action="store_true",
                        help="experimentally correct yaw for this avatar's 45-degree FX keys")
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--drive", action="store_true", help="run a standalone OSC trial without ROS")
    modes.add_argument("--checkpoints", action="store_true",
                       help="place the local robot at static test poses including the +/-5 m corners")
    modes.add_argument("--observe", type=float, metavar="SECONDS", help="passive shader-only capture")
    parser.add_argument("--position-sync", choices=("single", "split"), default="single")
    parser.add_argument("--workspace-extent", type=workspace_extent, default=osc.EXTENT,
                        help="Match the avatar build in metres per axis")
    args = parser.parse_args()
    if args.observe is None and args.workspace_extent < (5 if args.checkpoints else 1):
        parser.error("Workspace too small for this trajectory")
    if args.observe is not None and not (math.isfinite(args.observe) and args.observe > 0):
        parser.error("--observe must be finite and positive")
    if args.observe is not None and args.compensate_yaw:
        parser.error("--observe does not send commands")
    reader = GridReader()
    with reader.capture, args.csv.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        if args.drive or args.checkpoints:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                record(reader, writer, sock, 0, args.checkpoints, args.compensate_yaw, args.workspace_extent,
                       args.position_sync == "split")
        else:
            record(reader, writer, None, args.observe)


if __name__ == "__main__":
    main()
