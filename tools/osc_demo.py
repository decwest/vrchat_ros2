"""Send a 1 m straight run and a left turn to a local test avatar without ROS."""

import argparse
import math
from pathlib import Path
import socket
import sys
import time

for pkg in ("vrchat_ros2_bridge", "vrchat_ros2_plugins"):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / pkg))

from vrchat_ros2_bridge import osc
from vrchat_ros2_plugins.velocity import workspace_extent
from vrchat_ros2_plugins.scan import ScanBuffer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--docker", action="store_true", help="use the Docker Desktop host")
    parser.add_argument("--position-sync", choices=("single", "split"), default="single")
    parser.add_argument("--workspace-extent", type=workspace_extent, default=osc.EXTENT,
                        help="Match the avatar build in metres per axis")
    args = parser.parse_args()
    if args.workspace_extent < 1:
        parser.error("Demo needs at least 1 m of travel")
    host = "host.docker.internal" if args.docker else "127.0.0.1"
    target = (socket.gethostbyname(host), 9000)
    rays = ScanBuffer()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("0.0.0.0" if args.docker else "127.0.0.1", 9001))
        sock.setblocking(False)
        sock.sendto(osc.packet("Lock", False), target)
        time.sleep(0.5)
        started = time.monotonic()
        next_log = 0.0
        try:
            while (elapsed := time.monotonic() - started) < 10:
                x = max(0, min(1.0, (elapsed - 1) / 5))
                yaw = max(0, min(math.pi / 2, (elapsed - 6) * math.pi / 4))
                for data in osc.pose_packets(x, 0, yaw, extent=args.workspace_extent,
                                             split=args.position_sync == "split"):
                    sock.sendto(data, target)
                osc.receive(sock, rays, elapsed)
                if elapsed >= next_log:
                    ranges = rays.take(elapsed)
                    center = ranges[9] if ranges is not None else math.nan
                    print(f"x={x:.2f} m  yaw={math.degrees(yaw):.0f} deg  "
                          f"front={center:.2f} m  (nan = no fresh ray)")
                    next_log += 0.2
                time.sleep(1 / 30)
        finally:
            sock.sendto(osc.packet("Lock", False), target)


if __name__ == "__main__":
    main()
