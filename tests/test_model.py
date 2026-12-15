"""Shared sensor settings on the exported sample and invalid variants."""
from pathlib import Path
import math
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.model import camera_from_urdf


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.robot = ET.parse(ROOT / "samples/diffbot.urdf").getroot()

    def test_sample(self):
        c = camera_from_urdf(ET.tostring(self.robot))
        self.assertEqual((c.mount, c.width, c.height), ("camera_link", 80, 60))
        self.assertAlmostEqual(c.width / (2 * math.tan(c.hfov/2)), 51.961524, places=5)
        self.assertEqual((c.near, c.far), (.05, 8))

    def test_bad_profile(self):
        for path, value in (("image/width", "160"), ("clip/far", "9"),
                            ("clip/near", "0"), ("horizontal_fov", "nan")):
            entry = self.robot.find('gazebo/sensor/camera/' + path)
            old, entry.text = entry.text, value
            with self.assertRaises(ValueError):
                camera_from_urdf(ET.tostring(self.robot))
            entry.text = old
        self.robot.find('gazebo').set('reference', 'absent')
        with self.assertRaises(ValueError):
            camera_from_urdf(ET.tostring(self.robot))
