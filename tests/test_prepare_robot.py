import math
import sys
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from prepare_robot import allocate, asset_path, prepare, read_robot
from fixed_pose import bake_pose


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

    def test_base_link_input(self):
        source = self.file.read_text().replace("base_footprint", "base_link")
        self.file.write_text(source)
        result = prepare(self.file, self.output, "test", "Test", "omni", base_height=0.35)
        doc = ET.parse(result)
        joint = doc.find("joint[@name='vrchat_base_mount']")
        self.assertEqual(joint.get("type"), "fixed")
        self.assertEqual(joint.find("parent").get("link"), "base_footprint")
        self.assertEqual(joint.find("child").get("link"), "base_link")
        self.assertEqual(joint.find("origin").get("xyz"), "0 0 0.35")
        self.assertEqual(doc.find("joint[@name='wheel']/parent").get("link"), "base_link")
        self.assertEqual(self.file.read_text(), source)

    def test_generated_joint_name_and_offset(self):
        s = self.file.read_text().replace("base_footprint", "base_link")
        self.file.write_text(s.replace("wheel", "vrchat_base_mount"))
        for height in (None, -0.1):
            doc = read_robot(self.file, False, base_height=height)
            self.assertEqual(len({j.get("name") for j in doc.findall("joint")}), 2)
            mount = doc.find("joint[@type='fixed']")
            self.assertEqual(float(mount.find("origin").get("xyz").split()[2]), height or 0)
        for h in (float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                read_robot(self.file, False, base_height=h)

    def test_ambiguous_roots(self):
        with self.assertRaisesRegex(ValueError, "requires a base_link root"):
            read_robot(self.file, False, base_height=0.2)
        s = self.file.read_text().replace("base_footprint", "base_link")
        for bad in (s.replace("body", "base_footprint"),
                    s.replace("</robot>", '<link name="other"/></robot>'),
                    s.replace("base_link", "other")):
            self.file.write_text(bad)
            with self.assertRaises(ValueError):
                read_robot(self.file, False)

    def test_fixed_configuration(self):
        path = prepare(self.file, self.output, "test", "Test", "omni", joint=["wheel:=0.4"])
        wheel = ET.parse(path).find("joint")
        self.assertEqual(wheel.get("type"), "fixed")
        self.assertEqual(wheel.find("origin").get("xyz"), "0 0 1")
        self.assertAlmostEqual(float(wheel.find("origin").get("rpy").split()[0]), 0.4)

    def test_local_axes_and_mimic(self):
        robot = ET.fromstring("""<robot>
          <joint name="slide" type="prismatic"><origin xyz="1 2 3" rpy="0 0 1.57079632679"/>
            <axis xyz="2 0 0"/><limit lower="0" upper="1"/></joint>
          <joint name="copy" type="revolute"><mimic joint="hinge" multiplier="-1" offset="0.2"/></joint>
          <joint name="hinge" type="revolute"><origin rpy="0 0 0.6"/><axis xyz="0 1 0"/></joint>
          <joint name="rest" type="continuous"/>
        </robot>""")
        bake_pose(robot, ["slide:=0.25", f"hinge:={math.pi/2}"])
        slide, copy, hinge, rest = robot.findall("joint")
        self.assertTrue(all(j.get("type") == "fixed" for j in robot))
        self.assertFalse(list(robot.iter("mimic")) + list(robot.iter("axis")) + list(robot.iter("limit")))
        self.assertIsNone(rest.find("origin"))
        for node, field, expected in ((slide, "xyz", (1, 2.25, 3)),
                                      (copy, "rpy", (0.2-math.pi/2, 0, 0)),
                                      (hinge, "rpy", (0, math.pi/2, 0.6))):
            for actual, wanted in zip(node.find("origin").get(field).split(), expected):
                self.assertAlmostEqual(float(actual), wanted)

    def test_invalid_posture(self):
        for assignments in (["a:=1.1"], ["a:=nan"], ["x:=1"], ["a:=0", "a:=0"], ["b:=0"]):
            robot = ET.fromstring("""<robot>
              <joint name="a" type="revolute"><limit lower="0" upper="1"/></joint>
              <joint name="b" type="continuous"><mimic joint="a"/></joint></robot>""")
            with self.assertRaises(ValueError):
                bake_pose(robot, assignments)
        robot[0].append(ET.Element("mimic", joint="b"))
        with self.assertRaisesRegex(ValueError, "mimic chain"):
            bake_pose(robot, [])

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

    def test_repair_missing_stl_normals_without_decimation(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("mesh conversion requires numpy")
        from mesh_reduction import STL, simplify
        faces = np.zeros(2, dtype=STL)
        faces["v"][:] = [[0, 0, 0], [2, 0, 0], [0, 1, 0]]
        faces["normal"][1] = [0, 0, -1]
        source, dest = self.pkg / "test.stl", self.pkg / "output.stl"
        source.write_bytes(bytes(80) + (2).to_bytes(4, "little") + faces.tobytes())
        self.assertEqual(simplify(source, dest, 2, 1), (2, 2, 0))
        output = np.fromfile(dest, dtype=STL, offset=84)
        np.testing.assert_array_equal(output["v"], faces["v"])
        np.testing.assert_array_equal(output["normal"], [[0, 0, 1], [0, 0, -1]])

    def test_instances(self):
        counts = {"wheel": 400, "frame": 3000, "trim": 4}
        uses = {"wheel": 4, "frame": 1, "trim": 2}
        targets = allocate(counts, uses, 900)
        self.assertEqual(targets["trim"], 4)
        self.assertLessEqual(sum(uses[k]*n for k, n in targets.items()), 900)
        with self.assertRaises(ValueError):
            allocate(counts, uses, 64)
