"""Gazebo declarations and VRChat selection must agree before Unity import."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.model import camera_from_urdf
from vrchat_ros2_plugins.profile import configure, read_profile
from vrchat_ros2_plugins.scan import ScanBuffer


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
    def test_sensor_defaults(self):
        robot = castella()
        robot.append(ET.fromstring("""<vrchat_sensors lidar="left" rgbd="front" scan_ttl="0.5">
          <depth_scan min_height="-0.1" max_height="0.5"/></vrchat_sensors>"""))
        robot.find("gazebo/sensor").append(ET.fromstring(
            "<lidar><range><min>0.1</min><max>30</max></range></lidar>"))
        configure(robot, "Demo")
        p = read_profile(robot)
        self.assertIsNone(robot.find("vrchat_sensors"))
        self.assertEqual((p.scan, p.camera, p.depth_scan_height), ("/left/scan", "/front", "-0.1,0.5"))
        self.assertEqual((p.scan_min, p.scan_max, p.scan_ttl), (.1, 5., .5))

    def test_filtered_classic_range(self):
        robot = castella()
        sensor = robot.find("gazebo/sensor")
        sensor.set("type", "ray")
        sensor.append(ET.fromstring("<ray><range><min>0</min><max>2.5</max></range></ray>"))
        configure(robot, "Demo", lidar="left")
        p = read_profile(robot)
        self.assertEqual((p.scan_min, p.scan_max), (.02, 2.5))
        rays = ScanBuffer(p.scan_ttl, p.scan_min, p.scan_max)
        for i, ratio in enumerate([.001, .5, .6, 1.]):
            rays.update(f"/avatar/parameters/VRCROS_R{i:02}_Ratio", ratio, 0.)
        self.assertTrue(math.isnan(rays.snapshot(0)[0]))
        self.assertEqual(rays.snapshot(0)[1:4], [2.5, float("inf"), float("inf")])

    def test_invalid_sensor_settings(self):
        for xml in ('<vrchat_sensors/><vrchat_sensors/>', '<vrchat_sensors ttl="1"/>',
                    '<vrchat_sensors lidar="left"/>', '<vrchat_sensors scan_ttl="nan"/>',
                    '<vrchat_sensors><depth_scan min_height="0" max_height="1"/></vrchat_sensors>',
                    '<vrchat_sensors rgbd="front"><depth_scan min_height="0"/></vrchat_sensors>',
                    '<vrchat_sensors rgbd="front"><depth_scan min_height="1" max_height="0"/></vrchat_sensors>'):
            robot = castella()
            robot.extend(ET.fromstring(f"<robot>{xml}</robot>"))
            with self.subTest(xml=xml), self.assertRaises(ValueError):
                configure(robot, "Demo", lidar="right")
        for low, high in (("0", "nan"), ("5", "6"), ("0", ".01"), ("2", "1")):
            robot = castella()
            robot.find("gazebo/sensor").append(ET.fromstring(
                f"<lidar><range><min>{low}</min><max>{high}</max></range></lidar>"))
            with self.assertRaises(ValueError):
                configure(robot, "Demo", lidar="left")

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
            self.assertIsNone(robot.find("vrchat_sensors"))
            selected = ET.fromstring(xacro.process_file(str(dest), mappings={"vrchat_lidar": "true"}).toxml())
            self.assertEqual(ET.tostring(selected.find("gazebo/sensor")), ET.tostring(robot.find("gazebo/sensor")))
            robot = selected
            configure(robot, "Burger")
            profile = read_profile(robot)
            self.assertEqual(profile.drive, "differential")
            self.assertEqual((profile.command, profile.odom), ("/cmd_vel", "/odom"))
            self.assertEqual(profile.laser, "base_scan")
