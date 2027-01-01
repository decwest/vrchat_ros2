"""Compare Jetty wheel odometry with the Hybrid body integrator on loopback."""
import argparse
from copy import deepcopy
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from vrchat_ros2_plugins.profile import configure, read_profile


def prepare(limits):
    diff = limits == 'DiffDrive'
    filename = 'diff_drive.sdf' if diff else 'mecanum_drive.sdf'
    source = next(Path('/opt/ros').glob('*/opt/gz_sim_vendor/share/gz/gz-sim/worlds/' + filename))
    world = ET.parse(source)
    # Omit remote visual meshes. Keep the original physical wheel joints.
    for link in world.iter('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    system = world.find(f".//plugin[@name='gz::sim::systems::{limits or 'MecanumDrive'}']")
    if limits:
        for child in list(system):
            if child.tag.startswith(('min_', 'max_')) or child.tag == 'odom_publish_frequency':
                system.remove(child)
        for key, value in dict(odom_publish_frequency=50, min_velocity=-.15, max_velocity=.20,
                               min_acceleration=-.30, max_acceleration=.40,
                               min_angular_velocity=-.30, max_angular_velocity=.40,
                               min_angular_acceleration=-.60, max_angular_acceleration=.80).items():
            ET.SubElement(system, key).text = str(value)
    for key, value in [('topic', '/cart/drive'), ('odom_topic', '/cart/odom'),
                       ('frame_id', 'odom'), ('child_frame_id', 'base_footprint')]:
        ET.SubElement(system, key).text = value
    world.write('/tmp/cart.sdf')
    # Exercise the exact same plugin declaration on a minimal ROS base.
    robot = ET.fromstring('<robot name="cart"><link name="base_footprint"/></robot>')
    ET.SubElement(robot, 'gazebo').append(deepcopy(system))
    configure(robot, 'Cart')
    profile = read_profile(robot)
    assert (profile.drive, profile.command, profile.odom) == ('differential' if diff else 'omni', '/cart/drive', '/cart/odom')
    ET.ElementTree(robot).write('/tmp/cart.urdf')


def relative(a, b):
    x, y, yaw = a[:3]
    dx, dy = b[0]-x, b[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx*c+dy*s, dy*c-dx*s, math.remainder(b[2]-yaw, math.tau))


def compare(node, limits):
    jetty = node.create_publisher(Twist, '/jetty/drive', 1)
    hybrid = node.create_publisher(TwistStamped, '/cart/drive', 1)
    last = {}
    history = {'jetty': [], 'cart': []}

    def observe(key, msg):
        assert (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_footprint')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp
        last[key] = (p.x, p.y, 2*math.atan2(q.z, q.w), stamp.sec+stamp.nanosec*1e-9)

        twist = msg.twist.twist
        history[key].append((last[key][3], twist.linear.x, twist.linear.y, twist.angular.z))

    for key in ('jetty', 'cart'):
        node.create_subscription(Odometry, '/' + key + '/odom',
                                 lambda msg, k=key: observe(k, msg), qos_profile_sensor_data)

    deadline = time.monotonic()+25
    while len(last) < 2 or not all(pub.get_subscription_count() for pub in (jetty, hybrid)):
        rclpy.spin_once(node, timeout_sec=.05)
        if time.monotonic() > deadline:
            raise TimeoutError(last)

    def command(vx, vy, wz):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        hybrid.publish(msg)
        jetty.publish(msg.twist)

    def wait(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)

    wait(.6)
    if limits:
        test_limits(limits, command, wait, history)
        return
    for name, vx, vy, wz in [('left', 0., .15, 0.), ('right', 0., -.15, 0.),
                             ('combined', .15, .10, .30)]:
        before = last.copy()
        start = time.monotonic()
        try:
            while time.monotonic()-start < 2.:
                command(vx, vy, wz)
                wait(.025)
        finally:
            command(0., 0., 0.)
        wait(.6)
        for key in ('jetty', 'cart'):
            measured = relative(before[key], last[key])
            print(name, key, 'x, y, yaw (m, m, rad):', measured, flush=True)
            assert last[key][3] > before[key][3]
            angle = 2*wz
            c = math.sin(angle)/wz if wz else 2.
            s = (1-math.cos(angle))/wz if wz else 0.
            goal = (c*vx-s*vy, s*vx+c*vy, angle)
            assert math.dist(measured[:2], goal[:2]) < .03 and abs(measured[2]-angle) < .05, goal


def test_limits(drive, command, wait, history):
    # Run each axis through a positive plateau, reversal and braking to zero.
    axes = (1, 3) if drive == 'DiffDrive' else (1, 2, 3)
    for axis in axes:
        scale = 2 if axis == 3 else 1
        for rows in history.values():
            rows.clear()
        try:
            for target, duration in ((.5, 1.), (-.5, 1.65), (0., 1.)):
                speeds = [0., 0., 0.]
                speeds[axis-1] = target * scale
                start = time.monotonic()
                while time.monotonic()-start < duration:
                    command(*speeds)
                    wait(.025)
        finally:
            command(0., 0., 0.)
        for key, rows in history.items():
            samples = [(row[0]-rows[0][0], row[axis]/scale) for row in rows]
            values = [v for _, v in samples]
            # Ignore the ends of each ramp where Jetty filters wheel velocities.
            slopes = []
            for lo, hi in ((.08, .17), (.15, -.10), (-.10, -.03)):
                begin = next(i for i, (_, v) in enumerate(samples) if v > .18) if hi < lo else 0
                if hi < 0 and lo < 0:
                    begin = next(i for i, (_, v) in enumerate(samples) if v < -.14)
                direction = 1 if hi > lo else -1
                t0, v0 = next((t, v) for t, v in samples[begin:] if direction*(v-lo) >= 0)
                t1, v1 = next((t, v) for t, v in samples[begin:] if direction*(v-hi) >= 0)
                slopes.append((v1-v0)/(t1-t0))
            print(drive, key, 'xyw'[axis-1], 'min/max, rise/reverse/brake',
                  [round(v*scale, 4) for v in (min(values), max(values), *slopes)], flush=True)
            assert abs(min(values)+.15) < .01 and abs(max(values)-.2) < .01
            assert abs(values[-1]) < .005
            assert all(abs(a-b) < .04 for a, b in zip(slopes, [.4, -.3, .4])), slopes


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--prepare', action='store_true')
    parser.add_argument('--limits', choices=['DiffDrive', 'MecanumDrive'])
    args = parser.parse_args()
    if args.prepare:
        prepare(args.limits)
    else:
        rclpy.init()
        node = rclpy.create_node('mecanum_comparison')
        try:
            compare(node, args.limits)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
