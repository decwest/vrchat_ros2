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


def prepare():
    source = next(Path('/opt/ros').glob('*/opt/gz_sim_vendor/share/gz/gz-sim/worlds/mecanum_drive.sdf'))
    world = ET.parse(source)
    # Omit remote visual meshes. Keep the original four physical wheel joints.
    for link in world.iter('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    system = world.find(".//plugin[@name='gz::sim::systems::MecanumDrive']")
    for key, value in [('topic', '/cart/drive'), ('odom_topic', '/cart/odom'),
                       ('frame_id', 'odom'), ('child_frame_id', 'base_footprint')]:
        ET.SubElement(system, key).text = value
    world.write('/tmp/cart.sdf')
    # Exercise the exact same plugin declaration on a minimal ROS base.
    robot = ET.fromstring('<robot name="cart"><link name="base_footprint"/></robot>')
    ET.SubElement(robot, 'gazebo').append(deepcopy(system))
    configure(robot, 'Cart')
    profile = read_profile(robot)
    assert (profile.drive, profile.command, profile.odom) == ('omni', '/cart/drive', '/cart/odom')
    ET.ElementTree(robot).write('/tmp/cart.urdf')


def relative(a, b):
    x, y, yaw = a[:3]
    dx, dy = b[0]-x, b[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return (dx*c+dy*s, dy*c-dx*s, math.remainder(b[2]-yaw, math.tau))


def compare(node):
    jetty = node.create_publisher(Twist, '/jetty/drive', 1)
    hybrid = node.create_publisher(TwistStamped, '/cart/drive', 1)
    last = {}

    def observe(key, msg):
        assert (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_footprint')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp
        last[key] = (p.x, p.y, 2*math.atan2(q.z, q.w), stamp.sec+stamp.nanosec*1e-9)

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


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--prepare', action='store_true')
    if parser.parse_args().prepare:
        prepare()
    else:
        rclpy.init()
        node = rclpy.create_node('mecanum_comparison')
        try:
            compare(node)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
