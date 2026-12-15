"""Verify calibrated RGB-D and static TF with the alternate diffbot profile."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage
from vrchat_ros2_plugins.observation import DEPTH_BYTES, RGB_BYTES, packets, pack
from vrchat_ros2_plugins.pose import Observation, Pose


def check():
    rclpy.init()
    node = rclpy.create_node('model_check')
    frames, images = {}, []

    def receive_tf(message):
        frames.update((tf.child_frame_id, tf) for tf in message.transforms)

    node.create_subscription(TFMessage, '/tf_static', receive_tf,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(CameraInfo, '/vrchat/camera/depth/camera_info',
                             images.append, qos_profile_sensor_data)
    end = time.monotonic() + 30
    tick = 0
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            while not images or 'vrchat_camera_optical_frame' not in frames:
                if time.monotonic() > end:
                    raise TimeoutError((len(images), list(frames)))
                tick += 1
                obs = Observation(tick, Pose(0, 0, 0), .08)
                for data in packets(obs, bytes(4 * RGB_BYTES), bytes(4 * DEPTH_BYTES)):
                    sock.sendto(data, ('127.0.0.1', 9010))
                    rclpy.spin_once(node, timeout_sec=.01)
            info = images[-1]
            assert (info.width, info.height) == (160, 120)
            assert abs(info.k[0] - 80 / math.tan(1.518 / 2)) < 1e-5
            assert (info.k[2], info.k[5]) == (79.5, 59.5)
            assert frames[info.header.frame_id].header.frame_id == 'camera_link'
            mount = frames['camera_link']
            assert mount.header.frame_id == 'laser_link'
            t = mount.transform.translation
            assert (t.x, t.y, t.z) == (.04, .02, .1)
            assert abs(mount.transform.rotation.z - math.sin(.15)) < 1e-6
            # Low-resolution packets must not inherit the configured calibration.
            for i in range(12):
                sock.sendto(pack(obs._replace(network_ms=tick+i+1), bytes(RGB_BYTES),
                                 bytes(DEPTH_BYTES)), ('127.0.0.1', 9010))
                rclpy.spin_once(node, timeout_sec=.025)
            assert all(m.width == 160 for m in images)
            print(f"PASS: camera mount and calibration f={info.k[0]:.5f}, rejected mismatched input")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    os.environ['ROS_DOMAIN_ID'] = '83'
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'alternate.urdf'
        subprocess.run(['xacro', 'ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro',
                        'camera_width:=160', 'camera_hfov:=1.518', 'camera_near:=0.4',
                        'camera_far:=7.8', 'camera_xyz:=0.04 0.02 0.1', 'camera_rpy:=0 0 0.3',
                        '-o', str(path)], check=True)
        process = subprocess.Popen(['ros2', 'launch', 'vrchat_ros2_examples',
                                    'diffbot.launch.py', 'model_file:=' + str(path),
                                    'observations:=true', 'osc_port:=19000', 'listen_port:=19001'])
        try:
            check()
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=20)
