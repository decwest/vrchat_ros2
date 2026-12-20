import sys
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from prepare_robot import allocate, asset_path, prepare, read_robot


class RobotPreparationTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.pkg = Path(tmp.name) / "demo"
        self.file = self.pkg / "urdf" / "source.urdf"
        self.file.parent.mkdir(parents=True)
        self.output = Path(tmp.name) / "out"
        self.file.write_text("""<robot name="demo">
          <link name="base_footprint"/>
          <link name="body"><visual>
            <geometry><mesh filename="package://demo/panel.dae"/></geometry>
            <material name="panel"><texture filename="package://demo/a.png"/></material>
          </visual><collision/><inertial/></link>
          <joint name="wheel" type="continuous"><parent link="base_footprint"/>
            <child link="body"/><origin xyz="0 0 1"/></joint>
          <gazebo/><ros2_control/>
        </robot>""")
        (self.pkg / "panel.dae").write_text('<mesh><triangles count="2"/></mesh>')
        (self.pkg / "a.png").write_bytes(b"test")

    def test_profile(self):
        result = prepare(self.file, self.output, "test", "Test", "differential")
        doc = ET.parse(result)
        self.assertEqual(doc.find("vrchat").attrib, {"drive": "differential", "menu": "Test"})
        self.assertEqual(doc.find("joint/origin").get("xyz"), "0 0 1")
        self.assertFalse(doc.findall(".//collision") + doc.findall(".//inertial") +
                         doc.findall("gazebo") + doc.findall("ros2_control"))
        self.assertEqual((result.parent.parent / "a.png").read_bytes(), b"test")
        with self.assertRaises(ValueError):
            prepare(self.file, self.output, "test", "Test", "omni")

    def test_local_xacro(self):
        wrapper = self.file.with_name("demo.urdf.xacro")
        wrapper.write_text("""<robot xmlns:xacro="http://ros.org/wiki/xacro" name="demo">
            <xacro:include filename="$(find demo)/urdf/source.urdf"/>
            <xacro:arg name="drive_topic" default="cmd_vel"/>
            <gazebo><plugin name="gz::sim::systems::VelocityControl">
              <topic>$(arg drive_topic)</topic>
            </plugin></gazebo>
        </robot>""")
        path = prepare(wrapper, self.output, "demo", "Demo", expand=True,
                       xacro_arg=["drive_topic:=/test/cmd_vel"])
        profile = ET.parse(path).find("vrchat")
        self.assertEqual(profile.get("command"), "/test/cmd_vel")
        self.assertEqual(profile.get("drive"), "omni")

    def test_paths(self):
        for uri in ("../bad", "package://demo/../bad", "package://other/a.png",
                    "package://demo/C:/bad", "package://demo//bad"):
            with self.assertRaises(ValueError):
                asset_path(self.pkg, uri)

    def test_cycle_and_budget(self):
        with self.assertRaises(ValueError):
            prepare(self.file, self.output, "test", "Test", "omni", budget=1)
        self.assertFalse((self.output / "demo").exists())
        self.file.write_text(self.file.read_text().replace('parent link="base_footprint"',
                                                           'parent link="body"'))
        with self.assertRaises(ValueError):
            read_robot(self.file, False)

    def test_instances(self):
        counts = {"wheel": 400, "frame": 3000, "trim": 4}
        uses = {"wheel": 4, "frame": 1, "trim": 2}
        targets = allocate(counts, uses, 900)
        self.assertEqual(targets["trim"], 4)
        self.assertLessEqual(sum(uses[k]*n for k, n in targets.items()), 900)
        with self.assertRaises(ValueError):
            allocate(counts, uses, 64)
