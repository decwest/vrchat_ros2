"""Send diff_drive_controller odometry to an avatar and relay its local rays."""

import math
import socket
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from vrchat_ros2_bridge.osc import EXTENT, packet, pose_packets, receive
from vrchat_ros2_plugins.velocity import workspace_extent
from vrchat_ros2_plugins import scan


class AvatarLink:
    """Shared UDP transport for legacy odometry input and managed simulation."""

    def open_link(self):
        # Managed simulation shares the controller node and its declared parameter.
        if not self.has_parameter("workspace_extent"):
            self.declare_parameter("workspace_extent", EXTENT)
        self.extent = workspace_extent(self.get_parameter("workspace_extent").value)
        self.split = self.declare_parameter("split_position", False).value
        host = self.declare_parameter("osc_host", "127.0.0.1").value
        port = self.declare_parameter("osc_port", 9000).value
        bind = self.declare_parameter("listen_host", "127.0.0.1").value
        listen = self.declare_parameter("listen_port", 9001).value
        self.compensate_yaw = self.declare_parameter("compensate_yaw", False).value
        self.frame = self.declare_parameter("scan_frame", "laser_link").value
        self.rays = scan.ScanBuffer(
            self.declare_parameter("scan_ttl", 0.25).value,
            self.declare_parameter("scan_min", scan.MIN_RANGE).value,
            self.declare_parameter("scan_max", scan.MAX_RANGE).value)
        self.target = (socket.gethostbyname(host), port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, listen))
        self.sock.setblocking(False)
        self.scan_pub = None
        if self.declare_parameter("enable_scan", True).value:
            # Reliable, volatile, keep only the newest scan. RViz can initially
            # request reliable delivery before it loads the sensor QoS settings.
            self.scan_pub = self.create_publisher(LaserScan, "scan", 1)
        self.locked = False
        self.in_bounds = False
        self.get_logger().info(f"OSC -> {self.target}, listening on {bind}:{listen}")

    def on_pose(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        try:
            packets = pose_packets(pose.position.x, pose.position.y, yaw, compensate=self.compensate_yaw,
                                   extent=self.extent, split=self.split)
            for data in packets:
                self.sock.sendto(data, self.target)
            self.locked = True
            self.in_bounds = True
        except (ValueError, OSError) as exc:
            self.in_bounds = False
            self.rays.clear()
            self.get_logger().warning(f"Pose and scan suspended: {exc}", throttle_duration_sec=2.0)

    def poll(self):
        now = time.monotonic()
        receive(self.sock, self.rays, now)
        self.publish_scan(now)

    def publish_scan(self, now):
        ranges = self.rays.take(now)
        if ranges is None or not self.in_bounds or self.scan_pub is None:
            return
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.angle_min = scan.ANGLE_MIN
        msg.angle_increment = scan.ANGLE_STEP
        msg.angle_max = scan.ANGLE_MIN + (scan.COUNT - 1) * scan.ANGLE_STEP
        msg.range_min = self.rays.minimum
        msg.range_max = self.rays.maximum
        msg.ranges = ranges
        self.scan_pub.publish(msg)

    def close(self):
        try:
            if self.locked:
                self.sock.sendto(packet("Lock", False), self.target)
        finally:
            self.sock.close()
            self.destroy_node()


class Bridge(AvatarLink, Node):
    def __init__(self):
        super().__init__("vrchat_osc_bridge")
        self.open_link()
        if self.scan_pub is not None:
            self.create_timer(.02, self.poll)
        self.create_subscription(Odometry, "diff_drive_controller/odom",
                                 self.on_pose, qos_profile_sensor_data)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        rclpy.try_shutdown()
