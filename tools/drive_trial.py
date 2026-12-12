"""Run a repeatable motion and record LaserScan updates on a fresh virtual diffbot."""

import argparse
import csv
import math
import time
from contextlib import nullcontext

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from vrchat_ros2_plugins.scan import COUNT


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class Trial:
    def __init__(self, node, stream):
        self.node = node
        self.pub = node.create_publisher(TwistStamped, "/cmd_vel", 10)
        node.create_subscription(Odometry, "/diff_drive_controller/odom",
                                 self.on_pose, qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.odom_ns = None
        self.pose = None
        self.phase = "ready"
        self.scans = 0
        self.beams = set()
        self.front = []
        self.writer = csv.writer(stream) if stream else None
        if self.writer:
            self.writer.writerow(["phase", "scan_ns", "odom_ns", "x_m", "y_m", "yaw_rad",
                                  *(f"r{i:02d}_m" for i in range(COUNT))])

    def on_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.pose = (p.x, p.y, yaw)
        self.odom_ns = stamp_ns(msg.header)

    def on_scan(self, msg):
        if (self.pose is None or self.phase == "ready" or
                msg.header.frame_id != "laser_link" or len(msg.ranges) != COUNT):
            return
        self.scans += 1
        self.beams.update(i for i, r in enumerate(msg.ranges) if not math.isnan(r))
        center = msg.ranges[COUNT // 2]
        if math.isfinite(center):
            self.front.append(center)
        if self.writer:
            self.writer.writerow([self.phase, stamp_ns(msg.header), self.odom_ns,
                                  *self.pose, *msg.ranges])

    def send(self, forward=0.0, turn=0.0):
        cmd = TwistStamped()
        cmd.header.stamp = self.node.get_clock().now().to_msg()
        cmd.twist.linear.x = forward
        cmd.twist.angular.z = turn
        self.pub.publish(cmd)

    def next_pose(self, timeout=0.4):
        previous = self.odom_ns
        deadline = time.monotonic() + timeout
        while self.odom_ns == previous:
            if time.monotonic() >= deadline:
                raise TimeoutError("No new /diff_drive_controller/odom")
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if not all(map(math.isfinite, self.pose)):
            raise ValueError("Invalid odometry")

    def move(self, phase, axis, target, speed):
        self.phase = phase
        self.front.clear()
        print(f"Starting {phase}", flush=True)
        turning = axis == 2
        tolerance = math.radians(0.3) if turning else 0.003
        direction = 1 if self.pose[axis] < target else -1
        deadline = time.monotonic() + abs(target - self.pose[axis]) / speed + 3
        while (remaining := direction * (target - self.pose[axis])) > tolerance:
            if time.monotonic() > deadline:
                raise TimeoutError(f"{phase} did not finish")
            velocity = direction * min(speed, 5 * remaining)
            if turning:
                self.send(turn=velocity)
            else:
                self.send(forward=velocity)
            self.next_pose()

        # Stop explicitly and collect the last change-driven rays before the next leg.
        self.send()
        until = time.monotonic() + 0.5
        while time.monotonic() < until:
            self.next_pose()
        x, y, yaw = self.pose
        front = (f"{self.front[0]:.3f} -> {self.front[-1]:.3f} m"
                 if self.front else "no finite sample")
        print(f"{phase}: odom=({x:.3f}, {y:.3f}) m, yaw={math.degrees(yaw):.2f} deg, "
              f"front={front}", flush=True)
        if abs(target - self.pose[axis]) > (math.radians(2) if turning else 0.02):
            raise RuntimeError(f"{phase} stopped outside odometry tolerance")

    def run(self, round_trip):
        deadline = time.monotonic() + 10
        while self.pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise TimeoutError("No /cmd_vel subscriber")
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.next_pose(timeout=5)
        if max(map(abs, self.pose)) > 0.01:
            raise RuntimeError("Expected a fresh diffbot at the origin. Restart the launch.")
        try:
            self.move("straight", 0, 1.0, 0.2)
            self.move("turn", 2, math.pi / 2, math.pi / 4)
            if round_trip:
                self.move("approach", 1, 0.6, 0.2)
                self.move("return", 1, 0.0, 0.2)
        finally:
            if rclpy.ok():
                self.send()
        print(f"LaserScan: {self.scans} messages, {len(self.beams)}/{COUNT} beams observed")
        if not self.scans:
            print("No scan updates. VRChat feedback is unconfirmed.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--round-trip", action="store_true",
                        help="after turning, move another 0.6 m forward and back")
    parser.add_argument("--csv", help="new file for scans and latest odometry")
    args = parser.parse_args()
    output = open(args.csv, "x", newline="") if args.csv else nullcontext()
    with output as stream:
        rclpy.init()
        node = rclpy.create_node("diffbot_trial")
        try:
            Trial(node, stream).run(args.round_trip)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
