"""Count complete ROS 2 observations over a finite interval. No images are saved."""
import argparse
from functools import partial
import math
import statistics
import struct
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=25)
    parser.add_argument("--points", action="store_true", help="include the organized XYZRGB cloud")
    parser.add_argument("--large", action="store_true", help="expect 160x120")
    args = parser.parse_args()
    w, h = (160, 120) if args.large else (80, 60)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")

    rclpy.init()
    node = rclpy.create_node("camera_topic_check")
    topics = {"vrchat/pose": PoseStamped}
    for name in ("color", "depth"):
        topics[f"vrchat/camera/{name}/image_raw"] = Image
        topics[f"vrchat/camera/{name}/camera_info"] = CameraInfo
    if args.points:
        topics['vrchat/camera/points'] = PointCloud2
    stamps = {topic: set() for topic in topics}
    centers = []

    def observe(topic, msg):
        if topic.endswith("depth/image_raw"):
            if (msg.encoding, msg.width, msg.height, msg.step, msg.is_bigendian) != ("32FC1", w, h, w*4, 0):
                raise ValueError("Unexpected depth image format")
            values = [struct.unpack_from("<f", msg.data, row * msg.step + col * 4)[0]
                      for row in (h//2-1, h//2) for col in (w//2-1, w//2)]
            valid = [z for z in values if math.isfinite(z)]
            if valid:
                centers.append(statistics.median(valid))
        if topic.endswith("color/image_raw") and (msg.encoding, msg.width, msg.height) != ("rgb8", w, h):
            raise ValueError("Unexpected color image format")
        if isinstance(msg, PointCloud2):
            if (msg.width, msg.height, msg.point_step, len(msg.data)) != (w, h, 16, w*h*16):
                raise ValueError("Unexpected cloud layout")
        stamp = msg.header.stamp
        stamps[topic].add(stamp.sec * 1_000_000_000 + stamp.nanosec)

    try:
        for topic, cls in topics.items():
            node.create_subscription(cls, topic, partial(observe, topic), qos_profile_sensor_data)
        until = time.monotonic() + args.seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        for topic, times in stamps.items():
            print(f"/{topic}: {len(times)} distinct stamps")
        complete = len(set.intersection(*stamps.values()))
        print(f"Complete observations: {complete}")
        if centers:
            print(f"Central depth: {min(centers):.3f} to {max(centers):.3f} m")
        if not complete:
            raise SystemExit("No complete RGB-D observations in this interval")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
