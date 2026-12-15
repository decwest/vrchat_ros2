"""Exercise the Lyrical Nav2 monitor on synthetic depth, isolated from VRChat."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from vrchat_ros2_plugins.observation import packets
from vrchat_ros2_plugins.pose import Observation, Pose


def fixture():
    links = ["base_footprint", "base_link", "laser_link", "realsense_2_link", "vrchat_camera_optical_frame"]
    xml = '<robot name="test">' + ''.join(f'<link name="{link}"/>' for link in links)
    for child in links[1:]:
        optical = child == links[-1]
        parent = links[-2] if optical else links[0]
        xyz = '0.31 0 0.8114' if child == links[-2] else '0 0 0'
        rpy = '-1.570796327 0 -1.570796327' if optical else '0 0 0'
        xml += f"""<joint name="{child}_joint" type="fixed"><parent link="{parent}"/>
          <child link="{child}"/><origin xyz="{xyz}" rpy="{rpy}"/></joint>"""
    return xml + """<gazebo reference="realsense_2_link"><sensor name="front" type="rgbd_camera">
      <camera><horizontal_fov>1.518</horizontal_fov><image><width>160</width><height>120</height></image>
      <clip><near>0.4</near><far>8</far></clip></camera></sensor></gazebo></robot>"""


def check():
    rclpy.init()
    node = rclpy.create_node("front_check")
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    odom, filtered = [], []
    node.create_subscription(Odometry, 'odom', odom.append, 1)
    node.create_subscription(TwistStamped, 'monitored_cmd_vel', filtered.append, 1)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        tick = 0

        def stage(z, expected, seconds=1., lateral=False):
            nonlocal tick
            odom.clear()
            filtered.clear()
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                tick += 1
                if z is not None:
                    sample = Observation(tick, Pose(0., 0., 0.), 0.)
                    data = np.full((120, 160), z, dtype='<f4').tobytes()
                    for block in packets(sample, bytes(160*120*3), data):
                        sock.sendto(block, ('127.0.0.1', 9010))
                m = TwistStamped()
                m.header.stamp = node.get_clock().now().to_msg()
                m.header.frame_id = 'base_footprint'
                m.twist.linear.x = .2
                if lateral:
                    m.twist.linear.y = .1
                pub.publish(m)
                until = time.monotonic()+.05
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.005)
            print(z, 'lateral', lateral, 'odom', len(odom), 'filtered', len(filtered),
                  'vx', odom[-1].twist.twist.linear.x if odom else None, flush=True)
            assert len(odom) >= 5
            for o in odom[-5:]:
                assert math.isclose(o.twist.twist.linear.x, expected, abs_tol=1e-5)
                assert o.twist.twist.linear.y == 0.
            if expected:
                assert filtered

        stage(None, 0., 4.)
        stage(2., .2, 2.)
        stage(.9, .08)
        stage(.55, 0.)
        stage(2., .2)
        stage(math.nan, 0.)
        stage(2., .2)
        stage(None, 0.)
        stage(2., 0., lateral=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    os.environ['ROS_DOMAIN_ID'] = '85'
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'fixture.urdf'
        path.write_text(fixture())
        process = subprocess.Popen(['ros2', 'launch', 'vrchat_ros2_examples', 'castella.launch.py',
                                    'model_file:=' + str(path), 'front_monitor:=true',
                                    'osc_port:=19000', 'listen_port:=19001'])
        try:
            check()
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
