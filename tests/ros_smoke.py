"""Run inside the isolated ROS test container, with no VRChat client."""

import math
import os
import signal
import socket
import subprocess
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from vrchat_ros2_bridge.osc import PREFIX, messages, packet


def exercise(sock, process):
    node = rclpy.create_node("diffbot_smoke")
    pub = node.create_publisher(TwistStamped, "/cmd_vel", 10)
    observed = set()
    pose = {}

    def on_scan(msg):
        if (msg.header.frame_id == "laser_link" and len(msg.ranges) == 19
                and math.isclose(msg.ranges[9], 2.5)):
            observed.add("laser")

    def on_joints(msg):
        if "left_wheel_joint" in msg.name and "right_wheel_joint" in msg.name:
            if len(msg.position) == 2 and min(msg.position) > 0.1:
                observed.add("wheels")

    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    node.create_subscription(JointState, "/joint_states", on_joints, qos_profile_sensor_data)
    deadline = time.monotonic() + 45
    end_motion = None
    stopped_z = None
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("launch exited early")
        if end_motion is None:
            cmd = TwistStamped()
            cmd.header.stamp = node.get_clock().now().to_msg()
            cmd.twist.linear.x = 0.2
            cmd.twist.angular.z = 0.2
            pub.publish(cmd)
        sock.sendto(packet("R09_Ratio", 0.5), ("127.0.0.1", 19001))
        rclpy.spin_once(node, timeout_sec=0.02)
        fresh_z = False
        try:
            while True:
                update = dict(messages(sock.recv(4096)))
                fresh_z |= PREFIX + "Z" in update
                pose.update(update)
        except BlockingIOError:
            pass
        if (pose.get(PREFIX + "Z", 0) > 0.01 and pose.get(PREFIX + "Yaw", 0) < 0
                and pose.get(PREFIX + "Lock") is True):
            observed.add("pose")
        if len(observed) == 3:
            if end_motion is None:
                end_motion = time.monotonic()
            # Verify that cmd_vel_timeout actually stops the integrated wheels.
            elif fresh_z and time.monotonic() - end_motion > 1.0:
                if stopped_z is None:
                    stopped_z = pose[PREFIX + "Z"]
                elif time.monotonic() - end_motion > 1.5:
                    assert abs(stopped_z - pose[PREFIX + "Z"]) < 0.001, pose
                    print("PASS: wheels, pose, laser, command timeout", pose)
                    return
        time.sleep(0.01)
    raise TimeoutError(f"observed={observed}, pose={pose}")


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = "81"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 19000))
        sock.setblocking(False)
        launch = subprocess.Popen([
            "ros2", "launch", "vrchat_ros2_examples", "diffbot.launch.py",
            "osc_port:=19000", "listen_port:=19001",
        ])
        try:
            rclpy.init()
            exercise(sock, launch)
        finally:
            rclpy.try_shutdown()
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=15)
