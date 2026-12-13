"""Run inside the isolated ROS test container, with no VRChat client."""

import csv
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from vrchat_ros2_bridge.osc import PREFIX, messages, packet


def exercise(sock, process):
    rclpy.init()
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


def exercise_trial(sock, process):
    # Wait for the first odometry packet before running the user-facing CLI.
    sock.settimeout(45)
    sock.recv(4096)
    sock.settimeout(0.1)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "trial.csv"
        trial = subprocess.Popen([sys.executable, "tools/drive_trial.py",
                                  "--round-trip", "--csv", str(path)])
        try:
            deadline = time.monotonic() + 45
            while trial.poll() is None:
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Trial timed out or launch exited early")
                try:
                    data = sock.recv(4096)
                except socket.timeout:
                    continue
                # A synthetic wall normal to the second straight leg.
                for name, value in messages(data):
                    if name == PREFIX + "X":
                        sock.sendto(packet("R09_Ratio", 0.5 + value), ("127.0.0.1", 19001))
            assert trial.returncode == 0, trial.returncode
        finally:
            if trial.poll() is None:
                trial.terminate()
                trial.wait(timeout=5)

        with path.open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        ends = {row["phase"]: row for row in rows}
        assert list(ends) == ["straight", "turn", "approach", "return"], ends
        assert abs(float(ends["straight"]["x_m"]) - 1.0) < 0.02
        assert abs(float(ends["turn"]["yaw_rad"]) - math.pi / 2) < math.radians(2)
        assert abs(float(ends["approach"]["r09_m"]) - 1.9) < 0.03
        assert abs(float(ends["return"]["r09_m"]) - 2.5) < 0.03
        assert all(math.isnan(float(row["r08_m"])) for row in rows)
        print("PASS: drive trial, round trip, scan CSV")


def run(test, domain):
    os.environ["ROS_DOMAIN_ID"] = domain
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 19000))
        sock.setblocking(False)
        launch = subprocess.Popen([
            "ros2", "launch", "vrchat_ros2_examples", "diffbot.launch.py",
            "osc_port:=19000", "listen_port:=19001",
            "compensate_yaw:=true" if test is exercise_trial else "compensate_yaw:=false",
        ])
        try:
            test(sock, launch)
        finally:
            if rclpy.ok():
                rclpy.try_shutdown()
            launch.send_signal(signal.SIGINT)
            launch.wait(timeout=15)


if __name__ == "__main__":
    run(exercise, "81")
    run(exercise_trial, "82")
