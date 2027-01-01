"""Normalize the Jetty Diffbot fixture's native RGB-D and model pose data."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2, PointField


def optical_cloud(msg):
    # Jetty 10.7 sends forward/left/up XYZ even with an optical frame label.
    # Preserve the packed RGB bytes, invalid samples, row order and timestamps.
    layout = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
    if (msg.is_bigendian or msg.point_step != 16 or msg.row_step != 16 * msg.width or
            layout != [(k, i * 4, PointField.FLOAT32, 1) for i, k in enumerate(('x', 'y', 'z', 'rgb'))]):
        raise ValueError("Unexpected Jetty XYZRGB layout")
    points = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 4)
    points[:, :3] = points[:, [1, 2, 0]] * [-1., -1., 1.]
    return msg


def calibration(msg):
    # Pixel centers on this symmetric Gazebo camera are at u+0.5, v+0.5.
    # ROS consumers index the same centers at integer coordinates.
    for size, k, p in ((msg.width, 2, 2), (msg.height, 5, 6)):
        for matrix, index in ((msg.k, k), (msg.p, p)):
            if math.isclose(matrix[index], size / 2):
                matrix[index] -= .5
            elif not math.isclose(matrix[index], (size - 1) / 2):
                raise ValueError("Expected a centered Diffbot camera")
    return msg


def main():
    rclpy.init()
    node = rclpy.create_node('jetty_diffbot_adapter')
    qos = qos_profile_sensor_data
    points = node.create_publisher(PointCloud2, '/camera/points', qos)
    infos = [node.create_publisher(CameraInfo, f'/camera/{stream}/camera_info', qos)
             for stream in ('color', 'depth')]
    world = node.create_publisher(PoseStamped, '/world/pose', qos)

    def pose(msg):
        # The fixture's world is named bench and its axes already follow ROS.
        if msg.header.frame_id != 'bench':
            raise ValueError(f"Unexpected Gazebo parent {msg.header.frame_id}")
        msg.header.frame_id = 'world'
        world.publish(msg)

    def info(msg):
        calibration(msg)
        for pub in infos:
            pub.publish(msg)

    node.create_subscription(PoseStamped, '/_jetty/pose', pose, qos)
    node.create_subscription(CameraInfo, '/_jetty/info', info, qos)
    node.create_subscription(PointCloud2, '/_jetty/points', lambda m: points.publish(optical_cloud(m)), qos)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
