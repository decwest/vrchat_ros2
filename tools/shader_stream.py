"""Passive Windows shader reader. Optionally send validated samples to localhost."""

import argparse
from collections import Counter
import csv
import math
from pathlib import Path
import socket
import time
import xml.etree.ElementTree as ET

from pose_trial import GridReader
from vrchat_ros2_plugins.observation import newer, pack, packets
from vrchat_ros2_plugins.pose import decode_grid


def read_panel(reader, scale=1):
    # One display capture ties the pose and panel to the same desktop sample.
    # Do not keep the space between the marker and the camera panel.
    state, view = reader.grab(480 * scale, 152 + 240 * scale)
    if view is None:
        return state, None, None
    stride = 480 * scale * 4
    marker = b"".join(view[y * stride:y * stride + 512] for y in range(32))
    sample = decode_grid(marker)
    if sample is None:
        return "invalid", None, None
    return "ok", sample, memoryview(view)[152 * stride:]


def stream(args, reader, sock, output):
    scale = 2 if getattr(args, 'large', False) else 1
    compact = getattr(args, "compact", False)
    if args.camera:
        import numpy as np
        from camera_grid import decode_camera
    if output:
        output.writerow(["elapsed_s", "read_unix_ns", "status", "network_ms",
                         "world_x", "world_y", "world_yaw", "height_m",
                         "intact_fraction", "valid_depth", "center_m", "mean_rgb", "rgb_change"])
    counts = Counter()
    last_tick = previous_rgb = None
    start = time.perf_counter()
    try:
        while True:
            before = time.perf_counter()
            elapsed = before - start
            if args.seconds and elapsed >= args.seconds:
                break
            if args.camera:
                status, sample, panel = read_panel(reader, scale)
            elif getattr(args, "spout", None) or compact:
                status, marker = reader.grab(64, 16) if compact else reader.grab(128, 32)
                sample = decode_grid(marker) if marker is not None else None
                if marker is not None and sample is None:
                    status = "invalid"
            else:
                status, sample = reader.read()
            read_ns = time.time_ns()
            pose, metrics = ("",) * 5, ("",) * 5
            if sample and not newer(sample.network_ms, last_tick):
                status, sample = "old_tick", None
            if sample:
                last_tick = sample.network_ms
                pose = (last_tick, *sample.pose, sample.height)
                batch = (pack(sample),)
                if args.camera:
                    rgb, depth, intact = decode_camera(panel, scale)
                    if rgb is None:
                        status = "pose_only"
                        metrics = (intact, "", "", "", "")
                        previous_rgb = None
                    else:
                        center = depth[30*scale-1:30*scale+1, 40*scale-1:40*scale+1]
                        change = (float(np.abs(rgb.astype(np.int16) - previous_rgb).mean())
                                  if previous_rgb is not None else "")
                        previous_rgb = rgb
                        metrics = (intact, int(np.isfinite(depth).sum()),
                                   float(np.nanmedian(center)) if np.isfinite(center).any() else "",
                                   float(rgb.mean()), change)
                        batch = packets(sample, rgb.tobytes(), depth.astype("<f4", copy=False).tobytes())
                if sock:
                    for index, data in enumerate(batch):
                        # Avoid bursting all four datagrams into Docker Desktop at once.
                        if index:
                            time.sleep(.004)
                        sock.sendto(data, ("127.0.0.1", args.publish))
            elif status != "old_tick":
                previous_rgb = None
            counts[status] += 1
            if output:
                output.writerow([elapsed, read_ns, status, *pose, *metrics])
            time.sleep(max(0, 1 / 30 - (time.perf_counter() - before)))
    except KeyboardInterrupt:
        pass
    print("RGB-D" if args.camera else "Pose", dict(counts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list-spout", action="store_true", help="list local Spout sender names and exit")
    parser.add_argument("--spout", metavar="NAME", help="read RGB-D from a named Spout sender instead of the desktop")
    parser.add_argument("--urdf", type=Path, help="select the pose transport and panel size from an expanded URDF")
    parser.add_argument('--large', action='store_true', help='use the Spout 160 avatar (160x120)')
    parser.add_argument("--invert", action="store_true", help="flip Spout input vertically")
    parser.add_argument("--camera", action="store_true", help="include the camera panel; requires NumPy")
    parser.add_argument("--publish", type=int, metavar="PORT", help="send to local ROS receiver (usually 9010)")
    parser.add_argument("--seconds", type=float, help="duration, otherwise run until interrupted")
    parser.add_argument("--csv", type=Path, help="new file for metrics only, no images")
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be finite and positive")
    if args.publish is not None and not 1 <= args.publish <= 65535:
        parser.error("invalid UDP port")
    if args.list_spout:
        import SpoutGL
        with SpoutGL.SpoutReceiver() as receiver:
            print(receiver.getSenderList())
        return
    args.compact = False
    pose_only = False
    if args.urdf:
        if args.large:
            parser.error("--urdf replaces --large")
        from vrchat_ros2_plugins.model import camera_from_urdf
        xml = args.urdf.read_bytes()
        root = ET.fromstring(xml)
        if root.find("vrchat") is not None:
            from vrchat_ros2_plugins.profile import read_profile
            profile = read_profile(root)
            if not profile.pose:
                parser.error("This robot has no pose probe")
            pose_only = not profile.camera
            args.compact = profile.desktop_pose
        if args.compact and (args.spout is not None or args.camera):
            parser.error("Desktop pose uses only the VRChat window")
        if not args.compact and not args.spout:
            parser.error("This model requires --spout")
        if not pose_only:
            args.large = camera_from_urdf(xml).width == 160
    if args.spout is not None:
        if not args.spout.strip():
            parser.error("provide a specific Spout sender name")
        from spout_reader import SpoutReader
        args.camera = not pose_only
        reader = SpoutReader(args.spout, args.invert)
        capture = reader.open()
    else:
        if args.invert or args.large:
            parser.error("--invert and --large require --spout")
        reader = GridReader()
        capture = reader.capture
    with capture, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        output = args.csv.open("x", newline="", encoding="utf-8") if args.csv else None
        try:
            stream(args, reader, udp if args.publish else None, csv.writer(output) if output else None)
        finally:
            if output:
                output.close()


if __name__ == "__main__":
    main()
