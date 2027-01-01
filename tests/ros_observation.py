"""ROS 2 loopback check for the independent shader stream. Run inside Docker."""
import math
import socket
import struct
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from vrchat_ros2_bridge.pose_publisher import PosePublisher
from vrchat_ros2_plugins.observation import HEIGHT, WIDTH, pack
from vrchat_ros2_plugins.pose import Observation, Pose


def run():
    rclpy.init(args=["--ros-args", "-p", "listen_port:=19010"])
    node = PosePublisher()
    world = []
    node.create_subscription(PoseStamped, "world/pose", world.append, qos_profile_sensor_data)
    records = {"pose": []}
    node.create_subscription(PoseStamped, "vrchat/pose", records["pose"].append, qos_profile_sensor_data)
    for name in ("color", "depth"):
        for suffix, cls in (("image_raw", Image), ("camera_info", CameraInfo)):
            key = name + "/" + suffix
            records[key] = []
            node.create_subscription(cls, "vrchat/camera/" + key, records[key].append, qos_profile_sensor_data)

    clouds = []
    node.create_subscription(PointCloud2, "vrchat/camera/points", clouds.append, qos_profile_sensor_data)

    def spin_until(done):
        until = time.monotonic() + 5
        while not done():
            if time.monotonic() > until:
                raise TimeoutError({key: len(msgs) for key, msgs in records.items()})
            rclpy.spin_once(node, timeout_sec=.05)

    try:
        # Humble supports matching counts on publishers across all topics.
        publishers = [node.pose_pub, node.world_pub, node.cloud_pub, *[pub for pair in node.cameras.values() for pub in pair]]
        spin_until(lambda: all(pub.get_subscription_count() for pub in publishers))
        sample = Observation(41, Pose(2, -1, math.pi / 2), .08)
        target = ("127.0.0.1", 19010)
        rgb = bytes((123, 12, 77)) * (WIDTH * HEIGHT)
        depth = struct.pack("<f", 2.25) * (WIDTH * HEIGHT)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(pack(sample), target)
            spin_until(lambda: len(records["pose"]) == 1)
            sock.sendto(pack(sample, rgb, depth), target)  # same tick
            sock.sendto(b"broken", target)
            until = time.monotonic() + .15
            spin_until(lambda: time.monotonic() > until)
            assert len(records["pose"]) == 1 and not records["color/image_raw"]
            sock.sendto(pack(sample._replace(network_ms=42), rgb, depth), target)
            spin_until(lambda: len(records["pose"]) == 2 and all(records.values()) and clouds)
            # A rejected camera panel must not repeat the previous image pair.
            sock.sendto(pack(sample._replace(network_ms=43)), target)
            spin_until(lambda: len(records["pose"]) == 3)
            until = time.monotonic() + .15
            spin_until(lambda: time.monotonic() > until)
        assert world == records["pose"]
        pose = records["pose"][1]
        assert len(clouds) == 1 and clouds[0].header.stamp == pose.header.stamp
        assert clouds[0].is_dense and clouds[0].point_step == 16
        x, y, z, rgb_word = struct.unpack_from("<fffI", clouds[0].data)
        assert x < 0 and y < 0 and z == 2.25 and rgb_word == 0x7b0c4d
        assert pose.header.frame_id == "world"
        assert (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z) == (2, -1, .08)
        assert abs(pose.pose.orientation.z - math.sqrt(.5)) < 1e-6
        for key, msgs in records.items():
            if key == "pose":
                continue
            assert len(msgs) == 1
            msg = msgs[0]
            assert msg.header.stamp == pose.header.stamp
            assert msg.header.frame_id == "vrchat_camera_optical_frame"
            assert (msg.width, msg.height) == (WIDTH, HEIGHT)
            if isinstance(msg, CameraInfo):
                assert abs(msg.k[0] - 51.961524) < 1e-5 and msg.k[2] == 39.5 and msg.k[5] == 29.5
            elif key.startswith("color"):
                assert msg.encoding == "rgb8" and bytes(msg.data) == rgb
            else:
                assert msg.encoding == "32FC1" and bytes(msg.data) == depth and msg.step == 320
        print("PASS: shader pose, dropped repeats, aligned RGB-D messages and CameraInfo")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run()
