"""Bounded, sensor-free two-client visual trial. Odom is local, never remote feedback."""
import argparse
import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data

# Body velocities in m/s and rad/s. Each motion is followed by a visible hold.
ROUTES = {
    'motion': [('forward', 2., .25, 0., 0.), ('reverse', 2., -.25, 0., 0.),
               ('left', 2., 0., .25, 0.), ('right', 2., 0., -.25, 0.),
               ('turn_left', 2., 0., 0., math.pi/4),
               ('turn_right', 2., 0., 0., -math.pi/4)],
    'pass': [('pass', 8., .25, 0., 0.), ('return', 8., -.25, 0., 0.)],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", choices=ROUTES)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("sync_trial")
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    latest = None

    def receive(msg):
        nonlocal latest
        p = msg.pose.pose
        latest = (time.monotonic(), p.position.x, p.position.y,
                  2*math.atan2(p.orientation.z, p.orientation.w))

    node.create_subscription(Odometry, 'odom', receive, qos_profile_sensor_data)

    def send(x=0., y=0., w=0.):
        m = TwistStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = x, y, w
        pub.publish(m)

    def check():
        age = math.inf if latest is None else time.monotonic() - latest[0]
        subscribers = pub.get_subscription_count()
        if age > .25 or subscribers != 1:
            raise RuntimeError(f"Need fresh odometry and a single cmd_vel subscriber: "
                               f"odom_age={age:.3f}s, subscribers={subscribers}")
        if node.count_publishers("cmd_vel") != 1:
            raise RuntimeError("Stop other cmd_vel publishers")
        if max(abs(latest[1]), abs(latest[2])) > 2.2:
            raise RuntimeError("Outside trial area")

    def drive(duration, *v):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            check()
            send(*v)
            tick = min(end, time.monotonic()+.05)
            while time.monotonic() < tick:
                rclpy.spin_once(node, timeout_sec=.005)

    try:
        end = time.monotonic()+5
        while time.monotonic() < end and (not latest or not pub.get_subscription_count()):
            rclpy.spin_once(node, timeout_sec=.05)
        check()
        if math.hypot(latest[1], latest[2]) > .05 or abs(latest[3]) > math.radians(3):
            raise RuntimeError("Start near zero. Stop and relaunch sync.launch.py at the mark")
        print("Starting in 3 seconds. No obstacle detection.", flush=True)
        drive(3.)
        for label, duration, *v in ROUTES[args.route]:
            print(label, flush=True)
            drive(duration, *v)
            drive(3. if args.route == 'pass' else 2.)
            _, x, y, yaw = latest
            print(f"hold odom x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}", flush=True)
    finally:
        if rclpy.ok():
            send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
