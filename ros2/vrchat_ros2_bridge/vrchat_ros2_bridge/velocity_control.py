"""Kinematic odometry for planar avatars."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from vrchat_ros2_bridge.osc import EXTENT
from vrchat_ros2_plugins.velocity import VelocityControl


class Controller(Node):
    def __init__(self):
        super().__init__("velocity_control")
        self.front = self.declare_parameter('front_only', False).value
        drive = self.declare_parameter('drive', 'omni').value
        extent = self.declare_parameter("workspace_extent", EXTENT).value
        limits = json.loads(self.declare_parameter("drive_limits", "{}").value)
        self.control = VelocityControl(time.monotonic(), extent, timeout=.2 if self.front else .5,
                                       drive=drive, limits=limits)
        self.limit_reported = False
        self.pub = self.create_publisher(Odometry, 'odom', 1)
        self.tf = TransformBroadcaster(self)
        self.command_sub = self.create_subscription(TwistStamped, 'cmd_vel', self.command, 1)
        self.create_timer(.02, self.publish_pose)

    def command(self, msg):
        stamp = msg.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec*10**9 - stamp.nanosec) * 1e-9
        v, w = msg.twist.linear, msg.twist.angular
        if msg.header.frame_id not in ('', 'base_link', 'base_footprint') or v.z or w.x or w.y:
            age = math.inf
        if self.front and (not 0 <= v.x <= .25 or v.y or w.z):
            age = math.inf
        if not self.control.command(time.monotonic(), v.x, v.y, w.z, age):
            self.get_logger().warning("Rejected invalid or stale cmd_vel", throttle_duration_sec=1.)

    def publish_pose(self):
        x, y, yaw = self.control.advance(time.monotonic())
        if self.control.workspace_limited and not self.limit_reported:
            self.get_logger().warning(
                f"Translation blocked at +/-{self.control.extent:g} m. Command motion back inside the workspace.")
        self.limit_reported = self.control.workspace_limited
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        pose, twist = odom.pose.pose, odom.twist.twist
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        twist.linear.x, twist.linear.y, twist.angular.z = self.control.velocity
        self.pub.publish(odom)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation = pose.orientation
        self.tf.sendTransform(tf)
        return odom


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
