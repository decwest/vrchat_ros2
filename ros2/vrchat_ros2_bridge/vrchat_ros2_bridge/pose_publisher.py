"""Experimental, observation-only ROS 2 endpoint for the desktop shader reader."""

import math
import socket

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from vrchat_ros2_plugins.observation import HEIGHT, MAX_SIZE, WIDTH, newer, unpack


def camera_info():
    info = CameraInfo()
    info.width, info.height = WIDTH, HEIGHT
    f = HEIGHT / (2 * math.tan(math.radians(30)))
    cx, cy = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
    info.distortion_model = "plumb_bob"
    info.d = [0.0] * 5
    info.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]
    info.header.frame_id = "vrchat_camera_optical_frame"
    return info


class PosePublisher(Node):
    def __init__(self):
        super().__init__("pose_publisher")
        host = self.declare_parameter("listen_host", "127.0.0.1").value
        port = self.declare_parameter("listen_port", 9010).value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.last = None
        self.pose_pub = self.create_publisher(PoseStamped, "vrchat/pose", qos_profile_sensor_data)
        self.info = camera_info()
        self.cameras = {}
        for name in ("color", "depth"):
            prefix = "vrchat/camera/" + name + "/"
            self.cameras[name] = (
                self.create_publisher(Image, prefix + "image_raw", qos_profile_sensor_data),
                self.create_publisher(CameraInfo, prefix + "camera_info", qos_profile_sensor_data))
        self.create_timer(0.01, self.poll)

    def poll(self):
        # Emit at most the newest complete sample per poll, with the ROS receive time.
        latest = None
        for _ in range(16):
            try:
                data = self.sock.recv(MAX_SIZE + 1)
            except BlockingIOError:
                break
            pair = unpack(data)
            if pair and newer(pair[0].network_ms, self.last):
                self.last = pair[0].network_ms
                latest = pair
        if latest is None:
            return
        sample, rgb, depth = latest
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "vrchat_world"
        pos, rot = pose.pose.position, pose.pose.orientation
        pos.x, pos.y, pos.z = sample.pose.x, sample.pose.y, sample.height
        rot.z, rot.w = math.sin(sample.pose.yaw / 2), math.cos(sample.pose.yaw / 2)
        self.pose_pub.publish(pose)
        if not rgb:
            return
        self.info.header.stamp = pose.header.stamp
        for name, encoding, pixel_bytes, raw in (("color", "rgb8", 3, rgb), ("depth", "32FC1", 4, depth)):
            image = Image()
            image.header = self.info.header
            image.width, image.height = WIDTH, HEIGHT
            image.encoding = encoding
            image.is_bigendian = 0
            image.step = WIDTH * pixel_bytes
            image.data = raw
            images, infos = self.cameras[name]
            infos.publish(self.info)
            images.publish(image)

    def destroy_node(self):
        self.sock.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = PosePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
