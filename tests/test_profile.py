"""Gazebo declarations and VRChat selection must agree before Unity import."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.model import camera_from_urdf
from vrchat_ros2_plugins.profile import configure, read_profile


def castella():
    return ET.fromstring("""<robot name="demo">
      <link name="base_footprint"/>
      <gazebo>
        <plugin name="gz::sim::systems::VelocityControl"><topic>/demo/cmd_vel</topic></plugin>
        <plugin name="gz::sim::systems::OdometryPublisher"><odom_topic>/demo/odom</odom_topic></plugin>
      </gazebo>
      <gazebo reference="base_footprint">
        <sensor name="left" type="gpu_lidar"><topic>/left/scan</topic></sensor>
        <sensor name="right" type="lidar"><topic>/right/scan</topic></sensor>
        <sensor name="front" type="rgbd_camera"><topic>/front</topic>
          <camera><horizontal_fov>1.518</horizontal_fov>
            <image><width>896</width><height>504</height></image>
            <clip><near>0.4</near><far>9</far></clip>
          </camera>
        </sensor>
      </gazebo>
    </robot>""")


class Profiles(unittest.TestCase):
    def test_selection(self):
        robot = castella()
        configure(robot, "Demo", lidar="right", rgbd="front")
        profile = read_profile(robot)
        self.assertEqual(profile.drive, "omni")
        self.assertEqual((profile.command, profile.odom), ("/demo/cmd_vel", "/demo/odom"))
        self.assertEqual((profile.laser, profile.scan), ("base_footprint", "/right/scan"))
        self.assertTrue(profile.pose)
        self.assertEqual(profile.camera, "/front")
        self.assertEqual(camera_from_urdf(ET.tostring(robot)),
                         ("base_footprint", 160, 120, 1.518, .4, 8.))
        self.assertEqual(len(robot.findall("gazebo/sensor")), 1)
        self.assertFalse(robot.findall("gazebo/plugin"))

    def test_classic_ray_and_explicit_rgb_depth(self):
        robot = castella()
        ray = robot.find("gazebo/sensor")
        ray.set("type", "ray")
        ray.remove(ray.find("topic"))
        ET.SubElement(ray, "pose").text = "0 0 0 0.0 0 0"
        plugin = ET.SubElement(ray, "plugin", filename="libgazebo_ros_laser.so")
        ET.SubElement(plugin, "topicName").text = "base_scan"
        camera = robot.find("gazebo/sensor[@name='front']")
        camera.set("type", "camera")
        camera.remove(camera.find("topic"))
        configure(robot, "PR2", lidar="left", rgbd="front")
        p = read_profile(robot)
        self.assertEqual((p.scan, p.camera, p.pose), ("base_scan", "vrchat/camera", True))
        self.assertEqual(camera_from_urdf(ET.tostring(robot)).width, 160)
        self.assertFalse(robot.findall(".//plugin"))

    def test_reject_nonidentity_mount(self):
        for pose in ("0 0 1 0 0 0", "0 0 0 0 nan 0", "0 0 0"):
            robot = castella()
            ET.SubElement(robot.find("gazebo/sensor"), "pose").text = pose
            with self.assertRaises(ValueError):
                configure(robot, "Demo", lidar="left")

    def test_optional(self):
        robot = castella()
        configure(robot, "NoSensors")
        p = read_profile(robot)
        self.assertFalse(p.laser or p.pose or p.camera)
        robot = castella()
        ET.SubElement(robot.find("gazebo"), "plugin", name="gz::sim::systems::PosePublisher")
        configure(robot, "Pose")
        self.assertTrue(read_profile(robot).pose)
        self.assertFalse(read_profile(robot).camera)

    def test_reject(self):
        for kwargs in (dict(drive="differential"), dict(lidar="unknown"), dict(rgbd="left")):
            with self.assertRaises(ValueError):
                configure(castella(), "Demo", **kwargs)
        for name in ("DiffDrive", "VelocityControl"):
            robot = castella()
            ET.SubElement(robot.find("gazebo"), "plugin", name="gz::sim::systems::" + name)
            with self.assertRaises(ValueError):
                configure(robot, "Demo")
        for path, value in (("plugin/topic", "a:=b"), ("sensor/topic", "/demo/odom"),
                            ("sensor/camera/clip/near", "8.5")):
            robot = castella()
            robot.find("gazebo/" + path).text = value
            with self.assertRaises(ValueError):
                configure(robot, "Demo", lidar="left", rgbd="front")
        for path in ("pose", "lidar/scan/vertical/samples", "ray/scan/vertical/samples"):
            robot = castella()
            e = robot.find("gazebo/sensor")
            for key in path.split("/"):
                e = ET.SubElement(e, key)
            e.text = "16"
            with self.assertRaises(ValueError):
                configure(robot, "Demo", lidar="left")

    def test_shared_burger_xacro(self):
        import xacro
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "burger.urdf.xacro"
            dest.write_bytes((ROOT / "samples" / dest.name).read_bytes())
            (dest.parent / "turtlebot3_burger.urdf").write_text(
                '<robot name="burger"><link name="base_footprint"/><link name="base_scan"/></robot>')
            robot = ET.fromstring(xacro.process_file(str(dest)).toxml())
            self.assertEqual(robot.findtext("gazebo/plugin/left_joint"), "wheel_left_joint")
            self.assertAlmostEqual(float(robot.findtext(
                "gazebo/sensor/lidar/scan/horizontal/min_angle")), -1.57079633)
            configure(robot, "Burger", lidar="lds")
            profile = read_profile(robot)
            self.assertEqual(profile.drive, "differential")
            self.assertEqual((profile.command, profile.odom), ("/cmd_vel", "/odom"))
            self.assertEqual(profile.laser, "base_scan")
