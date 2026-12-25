"""Static COLLADA import through the public preparation entry point."""
from importlib.util import find_spec
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from prepare_robot import prepare


@unittest.skipUnless(find_spec("collada"), "optional pycollada")
class DiffuseTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.file = self.root / "test/urdf/input.urdf"
        self.file.parent.mkdir(parents=True)
        visual = """<visual><origin xyz="1 2 3"/>
          <geometry><mesh filename="package://test/model.dae" scale="2 2 2"/></geometry>
          </visual>"""
        self.file.write_text(f'<robot name="test"><link name="base_link">{visual*2}</link></robot>')
        self.dae = self.root / "test/model.dae"
        self.dae.write_text("""<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
          <asset><unit name="cm" meter="0.01"/><up_axis>Y_UP</up_axis></asset>
          <library_effects>
            <effect id="red"><profile_COMMON><technique sid="common"><lambert>
              <diffuse><color>1 0 0 1</color></diffuse><transparency><float>0</float></transparency></lambert></technique></profile_COMMON></effect>
            <effect id="blue"><profile_COMMON><technique sid="common"><lambert>
              <diffuse><color>0 0 1 1</color></diffuse><transparency><float>0</float></transparency></lambert></technique></profile_COMMON></effect>
          </library_effects>
          <library_materials>
            <material id="a"><instance_effect url="#red"/></material>
            <material id="b"><instance_effect url="#blue"/></material>
          </library_materials>
          <library_geometries><geometry id="square"><mesh>
            <source id="pos"><float_array id="arr" count="12">0 0 0 100 0 0 0 100 0 100 100 0</float_array>
            <technique_common><accessor source="#arr" count="4" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor></technique_common></source>
            <vertices id="v"><input semantic="POSITION" source="#pos"/></vertices>
            <triangles count="1" material="first"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
            <triangles count="1" material="second"><input semantic="VERTEX" source="#v" offset="0"/><p>2 1 3</p></triangles>
          </mesh></geometry></library_geometries>
          <library_visual_scenes><visual_scene id="s"><node id="n"><translate>100 0 0</translate>
            <instance_geometry url="#square"><bind_material><technique_common>
              <instance_material symbol="first" target="#b"/><instance_material symbol="second" target="#a"/>
            </technique_common></bind_material></instance_geometry>
          </node></visual_scene></library_visual_scenes>
          <scene><instance_visual_scene url="#s"/></scene></COLLADA>""")

    def build(self, budget=4, **options):
        return prepare(self.file, self.root / "out", "demo", "Demo", "omni", budget=budget, **options)

    def test_bindings_and_instances(self):
        import numpy as np
        from mesh_reduction import STL
        path = self.build()
        robot = ET.parse(path)
        colors = {m.get("name"): tuple(map(float, m.find("color").get("rgba").split()))
                  for m in robot.findall("material")}
        visuals = robot.findall("link/visual")
        self.assertEqual([colors[v.find("material").get("name")] for v in visuals],
                         [(0, 0, 1, 1), (1, 0, 0, 1)] * 2)
        self.assertEqual(len(list(path.parent.parent.rglob("*.stl"))), 2)
        mesh = visuals[0].find("geometry/mesh")
        self.assertEqual(mesh.get("scale"), "2 2 2")
        self.assertEqual(visuals[1].find("origin").get("xyz"), "1 2 3")
        first = path.parent.parent / mesh.get("filename").split("/", 3)[3]
        faces = np.fromfile(first, dtype=STL, offset=84)
        np.testing.assert_allclose(faces["v"][0], [[1, 0, 0], [2, 0, 0], [1, 0, 1]])

    def first_triangle(self, path, index=0):
        import numpy as np
        from mesh_reduction import STL
        mesh = ET.parse(path).findall("link/visual/geometry/mesh")[index]
        stl = path.parents[1] / mesh.get("filename").split("/", 3)[3]
        return np.fromfile(stl, dtype=STL, offset=84)["v"][0]

    def test_urdf_handles_axis_once(self):
        import numpy as np
        self.file.write_text(self.file.read_text().replace(
            '<origin xyz=', '<origin rpy="1.57079632679 0 0" xyz='))
        source = self.dae.read_bytes()
        path = self.build(dae_axis="urdf")
        self.assertEqual(self.dae.read_bytes(), source)
        self.assertEqual(ET.parse(path).find("link/visual/origin").get("rpy"), "1.57079632679 0 0")
        np.testing.assert_allclose(self.first_triangle(path), [[1, 0, 0], [2, 0, 0], [1, 1, 0]])

    def test_mixed_mesh_frames(self):
        import numpy as np
        (self.dae.parent / "other.dae").write_bytes(self.dae.read_bytes())
        self.file.write_text(self.file.read_text().replace("model.dae", "other.dae", 1))
        path = self.build(dae_axis_override=["package://test/other.dae=urdf"])
        np.testing.assert_allclose(self.first_triangle(path, 0)[2], [1, 1, 0])
        np.testing.assert_allclose(self.first_triangle(path, 2)[2], [1, 0, 1])

    def test_x_up(self):
        import numpy as np
        self.dae.write_text(self.dae.read_text().replace("Y_UP", "X_UP"))
        np.testing.assert_allclose(self.first_triangle(self.build()), [[0, 0, 1], [0, 0, 2], [0, 1, 1]])

    def test_z_up(self):
        import numpy as np
        self.dae.write_text(self.dae.read_text().replace("Y_UP", "Z_UP"))
        np.testing.assert_allclose(self.first_triangle(self.build()), [[1, 0, 0], [2, 0, 0], [1, 1, 0]])

    def test_bad_axis_options(self):
        item = "package://test/model.dae=urdf"
        for options in [dict(dae_axis="bad"), dict(dae_axis_override=[item, item]),
                        dict(dae_axis_override=[item + "bad"]),
                        dict(dae_axis_override=["package://test/missing.dae=asset"])]:
            with self.subTest(options=options), self.assertRaisesRegex(ValueError, "dae-axis"):
                self.build(**options)
        self.assertFalse((self.root / "out/test").exists())

    def test_repeated_parts_count_towards_budget(self):
        with self.assertRaisesRegex(ValueError, "budget"):
            self.build(3)
        self.assertFalse((self.root / "out/test").exists())

    def test_missing_binding(self):
        self.dae.write_text(self.dae.read_text().replace('symbol="first"', 'symbol="other"'))
        with self.assertRaisesRegex(ValueError, "binding"):
            self.build()

    def test_reject_partial_alpha(self):
        self.dae.write_text(self.dae.read_text().replace('1 0 0 1</color>', '1 0 0 0.5</color>'))
        with self.assertRaisesRegex(ValueError, "opaque"):
            self.build()

    def test_shared_color(self):
        self.dae.write_text(self.dae.read_text().replace('target="#a"', 'target="#b"'))
        robot = ET.parse(self.build())
        self.assertEqual(len(robot.findall("material")), 1)
        self.assertEqual(len(robot.findall("link/visual")), 2)
