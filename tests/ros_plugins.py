"""Exercise the shared profile with loopback OSC and simulated Spout packets."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, CameraInfo

from test_profile import castella
from vrchat_ros2_bridge.osc import packet, messages, PREFIX
from vrchat_ros2_plugins.observation import packets, RGB_BYTES, DEPTH_BYTES
from vrchat_ros2_plugins.pose import Observation, Pose
from vrchat_ros2_plugins.profile import configure, read_profile


def check(path):
    p = read_profile(ET.parse(path).getroot())
    rclpy.init()
    node = rclpy.create_node("check_plugins")
    publisher = node.create_publisher(TwistStamped, p.command, 1)
    odom, scans, images, osc = [], [], [], {}
    node.create_subscription(Odometry, p.odom, odom.append, 1)
    node.create_subscription(LaserScan, p.scan, scans.append, qos_profile_sensor_data)
    if p.camera:
        node.create_subscription(CameraInfo, p.camera + "/depth/camera_info",
                                 images.append, qos_profile_sensor_data)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 19000))
        sock.setblocking(False)
        process = subprocess.Popen(["ros2", "launch", "vrchat_ros2_examples", "robot.launch.py",
                                    "model_file:=" + str(path), "osc_port:=19000",
                                    "listen_port:=19001", "pose_port:=19010"])
        try:
            deadline = time.monotonic() + 35
            tick = 0
            while not (odom and odom[-1].pose.pose.position.x > .01 and scans
                       and (images or not p.camera) and osc.get(PREFIX + "Z", 0.) > 0):
                if time.monotonic() > deadline or process.poll() is not None:
                    raise TimeoutError((len(odom), len(scans), len(images), osc))
                tick += 1
                cmd = TwistStamped()
                cmd.header.stamp = node.get_clock().now().to_msg()
                cmd.twist.linear.x = .1
                cmd.twist.linear.y = .1 if p.drive == "omni" else 0.
                publisher.publish(cmd)
                sock.sendto(packet("R09_Ratio", .5), ("127.0.0.1", 19001))
                if p.camera:
                    obs = Observation(tick, Pose(0., 0., 0.), .1)
                    for data in packets(obs, bytes(4 * RGB_BYTES), bytes(4 * DEPTH_BYTES)):
                        sock.sendto(data, ("127.0.0.1", 19010))
                for _ in range(5):
                    rclpy.spin_once(node, timeout_sec=.004)
                while True:
                    try:
                        osc.update(messages(sock.recv(1024)))
                    except BlockingIOError:
                        break
                time.sleep(.02)
            assert scans[-1].header.frame_id == p.laser and scans[-1].ranges[9] == 2.5
            assert (odom[-1].pose.pose.position.y > 0) == (p.drive == "omni")
            if p.camera:
                assert images[-1].width == 160 and images[-1].height == 120
            print("PASS: ROS/OSC round trip", p)
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = "86"
    with tempfile.TemporaryDirectory() as folder:
        if len(sys.argv) > 1:
            path = Path(sys.argv[1])
        else:
            robot = castella()
            configure(robot, "Demo", lidar="right", rgbd="front")
            path = Path(folder) / "demo.urdf"
            ET.ElementTree(robot).write(path, encoding="utf-8")
        check(path)
