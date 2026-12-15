"""Finite straight approach for the Castella front_monitor profile only."""
import math
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from vrchat_ros2_plugins.pose import Pose


def main():
    rclpy.init()
    node = rclpy.create_node('front_trial')
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    latest = {}
    counts = {'scan': 0, 'cloud': 0}

    def cloud(msg):
        # Optical right/down/forward -> base left/up/forward for the fixed D555 mount.
        points = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 4)
        x, y, z = points[:, :3].T
        corridor = z[(abs(x) <= .35) & (.8114-y >= .12) & (.8114-y <= 1.05) & np.isfinite(z)]
        latest['distance'] = float(np.partition(corridor, 2)[2])+.31 if len(corridor) >= 3 else math.nan
        latest['cloud'] = time.monotonic()
        counts['cloud'] += 1

    def pose(msg):
        p = msg.pose
        q = p.orientation
        latest['pose'] = Pose(p.position.x, p.position.y, 2*math.atan2(q.z, q.w))
        latest['observed'] = time.monotonic()

    def odom(msg):
        latest['x'] = msg.pose.pose.position.x
        latest['speed'] = msg.twist.twist.linear.x
        latest['odom'] = time.monotonic()

    def scan(_):
        counts['scan'] += 1

    def monitored(msg):
        latest['filtered'] = msg.twist.linear.x

    for cls, topic, callback in [(PointCloud2, 'vrchat/camera/front_points', cloud),
                                 (PoseStamped, 'vrchat/pose', pose), (Odometry, 'odom', odom),
                                 (LaserScan, 'scan', scan), (TwistStamped, 'monitored_cmd_vel', monitored)]:
        node.create_subscription(cls, topic, callback, qos_profile_sensor_data)

    def send(speed):
        msg = TwistStamped()
        msg.header.frame_id = 'base_footprint'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = speed
        pub.publish(msg)
        until = time.monotonic()+.05
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)

    try:
        end = time.monotonic()+3
        while time.monotonic() < end:
            send(0.)
        if 'filtered' not in latest or any(time.monotonic()-latest.get(k, -1) > .2
                                            for k in ('cloud', 'odom', 'observed')):
            raise RuntimeError('Need active monitor, fresh depth, pose and odometry')
        initial = latest['pose']
        start = last_motion = time.monotonic()
        previous, last_print = None, start
        print('seconds odom_x shader_x monitored_v odom_v obstacle_x cloud_age scans')
        while time.monotonic()-start < 20:
            now = time.monotonic()
            speed = latest['speed']
            observed = latest['pose'].relative_to(initial).x
            if speed != previous or now-last_print > .5:
                print(f"{now-start:.2f} {latest['x']:.3f} {observed:.3f} {latest['filtered']:.3f} "
                      f"{speed:.3f} {latest['distance']:.3f} {now-latest['cloud']:.3f} {counts['scan']}",
                      flush=True)
                previous, last_print = speed, now
            if speed > 0:
                last_motion = now
            if (latest['x'] >= 2.5 or now-last_motion > 1.2 or
                    max(now-latest[k] for k in ('cloud', 'observed', 'odom')) > .6):
                break
            send(.2)
        for _ in range(10):
            send(0.)
        observed = latest['pose'].relative_to(initial).x
        print('Final', counts, 'x', latest['x'], 'last_observed', observed,
              'pose_age', time.monotonic()-latest['observed'])
    finally:
        send(0.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
