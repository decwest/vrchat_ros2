"""Hybrid conversion is independent of a running simulator."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro"
sys.path.insert(0, str(ROOT / "tools"))
from prepare_robot import prepare
from vrchat_ros2_plugins.compatibility import Report
from vrchat_ros2_plugins.profile import OPTICAL, configure, read_profile


def camera():
    return ET.fromstring(f"""
    <robot name="test">
      <link name="base_footprint"/><link name="{OPTICAL}"/>
      <joint name="existing" type="fixed">
        <parent link="base_footprint"/><child link="{OPTICAL}"/>
        <origin rpy="-1.570796 0 -1.570796"/>
      </joint>
      <gazebo reference="base_footprint">
        <sensor name="front" type="camera">
          <camera><horizontal_fov>1</horizontal_fov>
          <image><width>640</width><height>480</height></image>
          <clip><near>0.01</near><far>12</far></clip></camera>
          <update_rate>10</update_rate>
        </sensor>
        <sensor name="imu" type="imu"/>
      </gazebo>
    </robot>""")


class ConversionTest(unittest.TestCase):
    def test_mecanum_topics(self):
        for prefix in ("gz::sim::systems", "ignition::gazebo::systems"):
            with self.subTest(prefix=prefix):
                robot = camera()
                robot.append(ET.fromstring(f"""<gazebo><plugin name="{prefix}::MecanumDrive">
                  <topic>/cart/drive</topic><odom_topic>cart/odom</odom_topic>
                  <wheelbase>0.42</wheelbase><front_left_joint>fl</front_left_joint>
                  <max_linear_velocity>0.5</max_linear_velocity>
                </plugin></gazebo>"""))
                report = Report()
                configure(robot, "Cart", report=report)
                p = read_profile(robot)
                self.assertEqual((p.drive, p.command, p.odom), ("omni", "/cart/drive", "cart/odom"))
                status = {r["field"]: r["status"] for r in report.entries}
                self.assertEqual(status["MecanumDrive"], "ADAPTED")
                for key in ("topic", "odom_topic"):
                    self.assertEqual(status["MecanumDrive." + key], "SUPPORTED")
                for key in ("wheelbase", "front_left_joint", "max_linear_velocity"):
                    self.assertEqual(status["MecanumDrive." + key], "IGNORED")

    def test_mecanum_defaults(self):
        robot = camera()
        ET.SubElement(robot.find("gazebo"), "plugin", name="gz::sim::systems::MecanumDrive")
        configure(robot, "Cart")
        p = read_profile(robot)
        self.assertEqual((p.drive, p.command, p.odom), ("omni", "cmd_vel", "odom"))

    def test_mecanum_conflicts(self):
        for conflict in ("MecanumDrive", "VelocityControl", "DiffDrive", "OdometryPublisher",
                         "differential", "duplicate", "empty"):
            with self.subTest(conflict=conflict), self.assertRaises(ValueError):
                robot = camera()
                g = robot.find("gazebo")
                plugin = ET.SubElement(g, "plugin", name="gz::sim::systems::MecanumDrive")
                ET.SubElement(plugin, "odom_topic").text = "/cart/odom"
                if conflict == "duplicate":
                    ET.SubElement(plugin, "odom_topic").text = "/cart/odom"
                elif conflict == "empty":
                    ET.SubElement(plugin, "topic").text = " "
                elif conflict != "differential":
                    other = ET.SubElement(g, "plugin", name="gz::sim::systems::" + conflict)
                    ET.SubElement(other, "odom_topic").text = "/other/odom"
                configure(robot, "Cart", drive="differential" if conflict == "differential" else None)

    def test_existing_frame_and_diagnostics(self):
        robot = camera()
        robot.append(ET.fromstring("""<gazebo><plugin name="gz::sim::systems::DiffDrive">
          <topic>/drive</topic><wheel_radius>0.05</wheel_radius></plugin></gazebo>"""))
        report = Report()
        configure(robot, "Test", rgbd="front", report=report)
        result = {r["field"]: r["status"] for r in report.entries}
        self.assertEqual(result[OPTICAL], "SUPPORTED")
        self.assertEqual(result["DiffDrive.topic"], "SUPPORTED")
        for field in ("imu", "front.update_rate", "DiffDrive.wheel_radius"):
            self.assertEqual(result[field], "IGNORED")
        for field in ("front.resolution", "front.clip", "front.type"):
            self.assertEqual(result[field], "ADAPTED")
        self.assertEqual(len(robot.findall("joint")), 1)
        self.assertEqual(robot.find("joint").get("name"), "existing")
        self.assertEqual(robot.findtext("gazebo/sensor/camera/image/width"), "160")

    def test_conflicting_optical_frame(self):
        for path, key, value in (("joint", "type", "continuous"),
                                 ("joint/parent", "link", "other"),
                                 ("joint/origin", "xyz", "0.1 0 0"),
                                 ("joint/origin", "rpy", "0 0 0"),
                                 ("joint/origin", "rpy", "nan 0 nan")):
            with self.subTest(key=key, value=value):
                robot = camera()
                robot.find(path).set(key, value)
                with self.assertRaisesRegex(ValueError, "optical"):
                    configure(robot, "Test", "omni", rgbd="front")

    def test_unknown_controller_needs_choice(self):
        for declaration in ('<gazebo><plugin name="custom"/></gazebo>', '<ros2_control/>'):
            robot = camera()
            robot.append(ET.fromstring(declaration))
            with self.assertRaisesRegex(ValueError, "--drive"):
                configure(robot, "Test")
            configure(robot, "Test", "omni")
            self.assertEqual(robot.find("vrchat").get("drive"), "omni")

    def test_duplicate_topic(self):
        robot = camera()
        robot.append(ET.fromstring("""<gazebo><plugin name="gz::sim::systems::DiffDrive">
          <topic>/a</topic><topic>/b</topic></plugin></gazebo>"""))
        with self.assertRaisesRegex(ValueError, "Duplicate topic"):
            configure(robot, "Test")

    @unittest.skipUnless(importlib.util.find_spec("xacro") and importlib.util.find_spec("numpy"),
                         "needs xacro and numpy")
    def test_diffbot_backends(self):
        import numpy as np
        from mesh_reduction import STL
        source = SOURCE.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            models = []
            for backend in ("gazebo", "vrchat"):
                path = prepare(SOURCE, Path(tmp) / backend, "diffbot", "Demo", "differential",
                               expand=True, rgbd="front", xacro_arg=["backend:=" + backend])
                models.append(path.read_bytes())
                package = path.parent.parent
                info = json.loads((package / "compatibility.json").read_text())
                self.assertTrue(info["profile"]["pose"])
                self.assertIn("ros2_control", [r["field"] for r in info["entries"]
                                                if r["status"] == "IGNORED"])
                robot = ET.parse(path)
                self.assertIsNone(robot.find("ros2_control"))
                self.assertEqual(len(robot.findall(f"link[@name='{OPTICAL}']")), 1)
                meshes = robot.findall("link/visual/geometry/mesh")
                self.assertEqual(len(meshes), 4)
                for mesh in meshes:
                    file = package / mesh.get("filename").split("/", 3)[3]
                    data = np.fromfile(file, dtype=STL, offset=84)
                    self.assertTrue(np.all((data["normal"] * data["v"][:, 0]).sum(axis=1) > 0))
                self.assertTrue(np.allclose(np.max(data["v"], axis=(0, 1)), [.03, .03, .04]))
            self.assertEqual(models[0], models[1])
        self.assertEqual(source, SOURCE.read_bytes())

    @unittest.skipUnless(importlib.util.find_spec("xacro"), "needs xacro")
    def test_jetty_comparison(self):
        from prepare_robot import read_robot
        from vrchat_ros2_plugins.profile import read_profile
        args = {"comparison": "true", "camera_xyz": "0.06 0 0.04",
                "controllers_file": "/tmp/controllers.yaml"}
        models = [read_robot(SOURCE, True, dict(args, backend=b))
                  for b in ("gazebo", "vrchat")]
        gz, vr = models
        self.assertEqual(gz.findtext("gazebo/plugin/parameters"), "/tmp/controllers.yaml")
        self.assertIsNone(vr.find("gazebo/plugin"))
        mount = gz.find("joint[@name='vrchat_base_mount']")
        self.assertEqual(mount.find("parent").get("link"), "base_footprint")
        self.assertEqual(mount.find("child").get("link"), "base_link")
        self.assertEqual(mount.find("origin").get("xyz"), "0 0 0.08")
        for path in ("gazebo/sensor", "joint", "ros2_control/joint"):
            self.assertEqual([ET.tostring(e) for e in gz.findall(path)],
                             [ET.tostring(e) for e in vr.findall(path)])
        configure(vr, "Diffbot", "differential", lidar="laser", rgbd="front")
        p = read_profile(vr)
        self.assertEqual((p.laser, p.scan, p.camera), ("laser_link", "/scan", "/camera"))

    def test_check_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "demo/urdf/test.urdf"
            src.parent.mkdir(parents=True)
            src.write_text('<robot name="test"><link name="base_link"><visual><geometry>'
                           '<mesh filename="package://demo/panel.dae"/></geometry>'
                           '<material name="panel"/></visual></link><ros2_control/></robot>')
            (src.parent.parent / "panel.dae").write_text('<mesh><triangles count="2"/></mesh>')
            args = [sys.executable, str(ROOT / "tools/prepare_robot.py"), str(src),
                    "--check", "--name", "test", "--menu", "Demo"]
            bad = subprocess.run(args, capture_output=True, text=True)
            self.assertNotEqual(bad.returncode, 0)
            self.assertIn("[REJECTED]", bad.stderr)
            good = subprocess.run(args + ["--drive", "omni"], capture_output=True, text=True)
            self.assertEqual(good.returncode, 0, good.stderr)
            self.assertIn("[IGNORED] ros2_control", good.stdout)
            self.assertFalse(list(Path(tmp).rglob("compatibility.json")))
