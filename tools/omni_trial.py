"""Short Castella trial in an empty area. Print numerical observations only."""
import math
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from vrchat_ros2_plugins.pose import Pose


def planar(p):
    q = p.orientation
    return Pose(p.position.x, p.position.y,
                math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))


def main():
    rclpy.init()
    node = rclpy.create_node('omni_trial')
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    latest = {}
    scans = 0

    def record(key, p):
        latest[key] = time.monotonic(), planar(p)

    def scan(_):
        nonlocal scans
        scans += 1

    node.create_subscription(Odometry, 'odom', lambda m: record('odom', m.pose.pose), qos_profile_sensor_data)
    node.create_subscription(PoseStamped, 'vrchat/pose', lambda m: record('shader', m.pose), qos_profile_sensor_data)
    node.create_subscription(LaserScan, 'scan', scan, qos_profile_sensor_data)

    def send(x=0., y=0., w=0.):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = x, y, w
        pub.publish(msg)

    def drive(seconds, *command):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(*command)
            tick = min(end, time.monotonic() + .05)
            while time.monotonic() < tick:
                rclpy.spin_once(node, timeout_sec=max(0., tick-time.monotonic()))

    def snapshot():
        if any(k not in latest or time.monotonic()-latest[k][0] > .35 for k in ('odom', 'shader')):
            raise RuntimeError("Missing fresh odometry or observed pose")
        return [latest[k][1] for k in ('odom', 'shader')]

    try:
        drive(2.)
        start = snapshot()
        print('stage odom(x,y,deg) shader(x,y,deg) error(mm,deg) scans')
        for name, x, y, w in [('left', 0., .25, 0.), ('forward', .25, 0., 0.),
                              ('reverse', -.25, 0., 0.), ('right', 0., -.25, 0.),
                              ('turn', 0., 0., math.pi/6), ('stop', 0., 0., 0.)]:
            drive(1.5, x, y, w)
            drive(.6)
            a, b = [p.relative_to(s) for p, s in zip(snapshot(), start)]
            error = b.relative_to(a)
            print(name, *(f'{p.x:.4f} {p.y:.4f} {math.degrees(p.yaw):.3f}' for p in (a, b)),
                  f'{1000*math.hypot(error.x, error.y):.2f} {math.degrees(error.yaw):.3f}', scans)
    finally:
        send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
