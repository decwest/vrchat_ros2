"""Build isolated Jetty fixtures from the prepared catalog models."""
import math
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import xacro
from vrchat_ros2_plugins.height_scan import mount_transform
from vrchat_ros2_plugins.model import camera_from_urdf
from vrchat_ros2_plugins.profile import read_profile


def add(parent, tag, **fields):
    child = ET.SubElement(parent, tag)
    for key, value in fields.items():
        ET.SubElement(child, key).text = str(value)
    return child


def sensor(link, robot, frame, kind, topic, label):
    xyz, r = mount_transform(robot, frame)
    rpy = math.atan2(r[2, 1], r[2, 2]), math.asin(-r[2, 0]), math.atan2(r[1, 0], r[0, 0])
    s = add(link, 'sensor', pose=' '.join(map(str, (*xyz, *rpy))), topic=topic,
            gz_frame_id=label, update_rate=20, always_on=1)
    s.attrib.update(name=frame, type=kind)
    return s


def pr2(robot, profile):
    # Fixed transport posture, no wheel dynamics. Keep the calibrated mounts.
    sdf = ET.Element('sdf', version='1.10')
    model = ET.SubElement(sdf, 'model', name='pr2')
    link = add(model, 'link', gravity=0)
    link.set('name', 'base_footprint')
    laser = sensor(link, robot, profile.laser, 'gpu_lidar', '/scan', profile.laser)
    lidar = add(laser, 'lidar')
    add(add(lidar, 'scan'), 'horizontal', samples=19, resolution=1,
        min_angle=-math.pi/2, max_angle=math.pi/2)
    add(lidar, 'range', min=profile.scan_min, max=profile.scan_max, resolution=.01)
    camera = camera_from_urdf(ET.tostring(robot))
    rgbd = sensor(link, robot, camera.mount, 'rgbd_camera', '/camera', 'vrchat_camera_optical_frame')
    rgbd.append(robot.find('gazebo/sensor[@type="rgbd_camera"]/camera'))
    add(model, 'plugin', topic='/bench_cmd').attrib.update(
        filename='gz-sim-velocity-control-system', name='gz::sim::systems::VelocityControl')
    add(model, 'plugin', odom_frame='odom', robot_base_frame='base_footprint',
        odom_topic='/odom', odom_publish_frequency=50).attrib.update(
        filename='gz-sim-odometry-publisher-system', name='gz::sim::systems::OdometryPublisher')
    return sdf, model


def burger(robot):
    shutil.copyfile('samples/burger.urdf.xacro', '/tmp/burger.xacro')
    shutil.copyfile('/original.urdf', '/tmp/turtlebot3_burger.urdf')
    raw = ET.fromstring(xacro.process_file('/tmp/burger.xacro').toxml())
    for frame in ('base_link', 'base_scan'):
        for a, b in zip(mount_transform(raw, frame), mount_transform(robot, frame)):
            if abs(a-b).max() > 1e-7:
                raise ValueError(f'Burger mount mismatch: {frame}')
    for link in raw.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    raw.find('gazebo/plugin/topic').text = '/bench_cmd'
    return raw, add(raw, 'gazebo')


if __name__ == '__main__':
    robot = ET.parse('/model.urdf').getroot()
    p = read_profile(robot)
    name = sys.argv[1]
    if name == 'pr2' and p.drive == 'omni' and p.camera and p.laser == 'base_laser_link':
        root, plugins = pr2(robot, p)
    elif name == 'burger' and p.drive == 'differential' and p.laser == 'base_scan':
        root, plugins = burger(robot)
    else:
        raise ValueError('Expected PR2 --lidar --rgbd or Burger --lidar')
    add(plugins, 'plugin', publish_model_pose=1, publish_link_pose=0, publish_sensor_pose=0,
        publish_collision_pose=0, publish_visual_pose=0, update_frequency=30).attrib.update(
        filename='gz-sim-pose-publisher-system', name='gz::sim::systems::PosePublisher')
    ET.ElementTree(root).write('/tmp/bench.' + ('sdf' if name == 'pr2' else 'urdf'))
    Path('/tmp/robot.urdf').write_bytes(ET.tostring(robot))
