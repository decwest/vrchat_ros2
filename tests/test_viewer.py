"""Test RViz configuration without a display."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_profile import castella
from vrchat_ros2_plugins.profile import configure, read_profile
from vrchat_ros2_plugins.viewer import configuration, resolve_visuals


class Viewer(unittest.TestCase):
    def test_profile_topics_and_scope(self):
        robot = castella()
        configure(robot, "Demo", lidar="right", rgbd="front")
        config = configuration(read_profile(robot), True, "/lab/session")
        self.assertEqual(config["Panels"][0]["Service Namespace"], "/lab/session")
        vm = config["Visualization Manager"]
        self.assertEqual(vm["Global Options"]["Fixed Frame"], "world")
        topics = [d["Topic"] for d in vm["Displays"] if "Topic" in d]
        self.assertEqual([t["Value"] for t in topics],
                         ["/right/scan", "/front/depth/scan", "/front/points"])
        self.assertTrue(all(t["Reliability Policy"] == "Best Effort" for t in topics))

    def test_sensor_free(self):
        robot = ET.fromstring('<robot><link name="base_footprint"/><vrchat drive="omni"/></robot>')
        config = configuration(read_profile(robot))
        self.assertEqual(config["Visualization Manager"]["Global Options"]["Fixed Frame"], "odom")
        self.assertEqual(config["Panels"][0]["Class"], "rviz_common/Displays")
        self.assertEqual([d["Name"] for d in config["Visualization Manager"]["Displays"]],
                         ["Floor", "Robot"])

    def test_prepared_mesh(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder) / "demo"
            model = root / "urdf" / "robot.urdf"
            model.parent.mkdir(parents=True)
            mesh = root / "wheel.stl"
            mesh.touch()
            robot = ET.fromstring('<robot><link><visual><geometry><mesh/></geometry></visual></link></robot>')
            node = robot.find(".//mesh")
            node.set("filename", "package://demo/wheel.stl")
            resolve_visuals(robot, model)
            self.assertEqual(node.get("filename"), mesh.resolve().as_uri())
            node.set("filename", "package://demo/../outside.stl")
            (root.parent / "outside.stl").touch()
            with self.assertRaises(ValueError):
                resolve_visuals(robot, model)
