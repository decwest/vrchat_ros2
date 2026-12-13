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
from sensor_msgs.msg import CameraInfo, Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=25)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")

    rclpy.init()
    node = rclpy.create_node("camera_topic_check")
    topics = {"vrchat/pose": PoseStamped}
    for name in ("color", "depth"):
        topics[f"vrchat/camera/{name}/image_raw"] = Image
        topics[f"vrchat/camera/{name}/camera_info"] = CameraInfo
    stamps = {topic: set() for topic in topics}
    centers = []

    def observe(topic, msg):
        if topic.endswith("depth/image_raw"):
            if (msg.encoding, msg.width, msg.height, msg.step, msg.is_bigendian) != ("32FC1", 80, 60, 320, 0):
                raise ValueError("Unexpected depth image format")
            values = [struct.unpack_from("<f", msg.data, row * msg.step + col * 4)[0]
                      for row in (29, 30) for col in (39, 40)]
            valid = [z for z in values if math.isfinite(z)]
            if valid:
                centers.append(statistics.median(valid))
        if topic.endswith("color/image_raw") and (msg.encoding, msg.width, msg.height) != ("rgb8", 80, 60):
            raise ValueError("Unexpected color image format")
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
