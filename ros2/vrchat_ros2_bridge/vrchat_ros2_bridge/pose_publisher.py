"""Experimental, observation-only ROS 2 endpoint for the desktop shader reader."""

from array import array
import math
import socket
import xml.etree.ElementTree as ET

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField

from vrchat_ros2_plugins.observation import Assembler, HEIGHT, MAX_SIZE, RGB_BYTES, WIDTH, newer
from vrchat_ros2_plugins.cloud import DepthScan, front_covered, xyzrgb
from vrchat_ros2_plugins.height_scan import HeightScan
from vrchat_ros2_plugins.model import camera_from_urdf, scan_height


def camera_info(scale=1, model=None):
    info = CameraInfo()
    info.width, info.height = WIDTH * scale, HEIGHT * scale
    if model:
        info.width, info.height = model.width, model.height
        f = model.width / (2 * math.tan(model.hfov / 2))
    else:
        f = info.height / (2 * math.tan(math.radians(30)))
    cx, cy = (info.width - 1) / 2, (info.height - 1) / 2
    info.distortion_model = "plumb_bob"
    info.d = [0.0] * 5
    info.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]
    info.header.frame_id = "vrchat_camera_optical_frame"
    return info


def point_cloud(info, rgb, depth):
    msg = PointCloud2()
    msg.header = info.header
    msg.width, msg.height = info.width, info.height
    msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", "rgb"))]
    msg.point_step = 16
    msg.row_step = info.width * msg.point_step
    data, msg.is_dense = xyzrgb(rgb, depth, info.width, info.height, info.k)
    msg.data = array('B', data)
    return msg


class PosePublisher(Node):
    def __init__(self):
        super().__init__("pose_publisher")
        host = self.declare_parameter("listen_host", "127.0.0.1").value
        port = self.declare_parameter("listen_port", 9010).value
        xml = self.declare_parameter("robot_description", "").value
        self.model = camera_from_urdf(xml) if xml else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.last = None
        self.world_pub = self.create_publisher(PoseStamped, "world/pose", qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, "vrchat/pose", qos_profile_sensor_data)
        self.assembler = Assembler()
        self.enable_camera = self.declare_parameter("enable_camera", True).value
        bounds = scan_height(self.declare_parameter("depth_scan_height", "").value,
                             self.enable_camera and self.model)
        self.create_timer(0.01, self.poll)
        if not self.enable_camera:
            return
        self.info = camera_info(model=self.model)
        if self.model:
            self.projection = (HeightScan(self.model, ET.fromstring(xml), bounds)
                               if bounds else DepthScan(self.model))
            self.depth_scan = self.create_publisher(LaserScan, "vrchat/camera/depth/scan", 1)
        self.cloud_pub = self.create_publisher(PointCloud2, "vrchat/camera/points", qos_profile_sensor_data)
        self.front_pub = self.create_publisher(PointCloud2, "vrchat/camera/front_points",
                                               qos_profile_sensor_data)
        self.cameras = {}
        for name in ("color", "depth"):
            prefix = "vrchat/camera/" + name + "/"
            self.cameras[name] = (
                self.create_publisher(Image, prefix + "image_raw", qos_profile_sensor_data),
                self.create_publisher(CameraInfo, prefix + "camera_info", qos_profile_sensor_data))

    def poll(self):
        # Emit at most the newest complete sample per poll, with the ROS receive time.
        latest = None
        for _ in range(16):
            try:
                data = self.sock.recv(MAX_SIZE + 1)
            except BlockingIOError:
                break
            pair = self.assembler.feed(data)
            if pair and newer(pair[0].network_ms, self.last):
                self.last = pair[0].network_ms
                latest = pair
        if latest is None:
            return
        sample, rgb, depth = latest
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "world"
        pos, rot = pose.pose.position, pose.pose.orientation
        pos.x, pos.y, pos.z = sample.pose.x, sample.pose.y, sample.height
        rot.z, rot.w = math.sin(sample.pose.yaw / 2), math.cos(sample.pose.yaw / 2)
        self.pose_pub.publish(pose)
        self.world_pub.publish(pose)
        if not self.enable_camera or not rgb:
            return
        scale = 2 if len(rgb) == 4 * RGB_BYTES else 1
        if self.info.width != WIDTH * scale:
            if self.model:
                self.get_logger().warning("RGB-D resolution differs from robot_description. Skipping images.",
                                          throttle_duration_sec=2.0)
                return
            self.info = camera_info(scale)
        self.info.header.stamp = pose.header.stamp
        for name, encoding, pixel_bytes, raw in (("color", "rgb8", 3, rgb), ("depth", "32FC1", 4, depth)):
            image = Image()
            image.header = self.info.header
            image.width, image.height = self.info.width, self.info.height
            image.encoding = encoding
            image.is_bigendian = 0
            image.step = image.width * pixel_bytes
            image.data = array('B', raw)
            images, infos = self.cameras[name]
            infos.publish(self.info)
            images.publish(image)
        if self.model and self.depth_scan.get_subscription_count():
            projection = self.projection
            scan = LaserScan()
            scan.header.stamp = pose.header.stamp
            scan.header.frame_id = projection.frame
            scan.angle_min, scan.angle_max = -projection.half, projection.half
            scan.angle_increment = projection.step
            scan.range_min, scan.range_max = projection.minimum, projection.maximum
            scan.ranges = projection.ranges(depth)
            self.depth_scan.publish(scan)
        front = (self.model and self.front_pub.get_subscription_count() and
                 front_covered(depth, self.info.width, self.info.height, self.model.near, self.model.far))
        regular = self.cloud_pub.get_subscription_count()
        if regular or front:
            cloud = point_cloud(self.info, rgb, depth)
            if regular:
                self.cloud_pub.publish(cloud)
            if front:
                self.front_pub.publish(cloud)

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
