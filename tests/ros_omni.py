"""Verify holonomic odometry, TF, OSC and deadman stop without avatar assets."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from tf2_msgs.msg import TFMessage
from vrchat_ros2_bridge.osc import messages, PREFIX


def check(differential=False):
    rclpy.init()
    node = rclpy.create_node('omni_check')
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    odom, frames, osc = [], [], {}
    node.create_subscription(Odometry, 'odom', odom.append, 5)
    node.create_subscription(TFMessage, 'tf', frames.append, 5)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 19000))
        sock.setblocking(False)

        def poll():
            rclpy.spin_once(node, timeout_sec=.02)
            while True:
                try:
                    osc.update(messages(sock.recv(1024)))
                except BlockingIOError:
                    break

        deadline = time.monotonic()+30
        while not (odom and frames and pub.get_subscription_count() and osc.get(PREFIX+'Lock')):
            if time.monotonic() > deadline:
                raise TimeoutError((len(odom), len(frames), osc))
            poll()
        if differential:
            end = time.monotonic()+.4
            while time.monotonic() < end:
                m = TwistStamped()
                m.header.stamp = node.get_clock().now().to_msg()
                m.twist.linear.y = .4
                pub.publish(m)
                poll()
            assert all(msg.pose.pose.position.y == 0 for msg in odom)
        end = time.monotonic()+.5
        while time.monotonic() < end:
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            m.twist.linear.x, m.twist.linear.y = .2, 0. if differential else .4
            pub.publish(m)
            poll()
        end = time.monotonic()+1.
        while time.monotonic() < end:
            poll()
        p = odom[-1].pose.pose.position
        expected_y = 0 if differential else 2*p.x
        assert .14 < p.x < .26 and abs(p.y-expected_y) < 1e-6, p
        assert odom[-1].twist.twist.linear.y == 0.
        tf = frames[-1].transforms[0]
        assert tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_footprint'
        assert abs(tf.transform.translation.y-p.y) < 1e-6
        assert abs(osc[PREFIX+'X'] + p.y/5) < 1e-6
        assert abs(osc[PREFIX+'Z'] - p.x/5) < 1e-6
        print("PASS:", "differential" if differential else "omni", "watchdog, TF and OSC")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    os.environ['ROS_DOMAIN_ID'] = '84'
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'fixture.urdf'
        tree = ET.parse('samples/diffbot.urdf')
        root = tree.getroot()
        ET.SubElement(root, 'link', name='base_footprint')
        joint = ET.SubElement(root, 'joint', name='base_mount', type='fixed')
        ET.SubElement(joint, 'parent', link='base_footprint')
        ET.SubElement(joint, 'child', link='base_link')
        tree.write(path)
        process = subprocess.Popen(['ros2', 'launch', 'vrchat_ros2_examples',
                                    'castella.launch.py', 'model_file:=' + str(path),
                                    'osc_port:=19000', 'listen_port:=19001'])
        try:
            check()
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
    os.environ['ROS_DOMAIN_ID'] = '85'
    process = subprocess.Popen(['ros2', 'launch', 'vrchat_ros2_examples', 'sync.launch.py',
                                'drive:=differential', 'osc_port:=19000'])
    try:
        check(differential=True)
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=20)
