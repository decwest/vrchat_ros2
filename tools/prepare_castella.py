"""Create an independent, visual-only Castella package for VRChat."""
import argparse
from pathlib import Path
import shutil
import struct
import xml.etree.ElementTree as ET

import pymeshlab
import numpy as np

# Keep more detail on the exposed frame, wheels and forward sensors.
TARGETS = {"base_link": 9000, "front_link_1": 4800, "realsense_1_link_2": 1500,
           "hesai_link_1": 1600, "top_board": 300, "skirt": 1200,
           "display": 2700, "lidar_cover": 900}
STL = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def bounds(v):
    v = v.reshape(-1, 3)
    return np.stack([v.min(axis=0), v.max(axis=0)])


def simplify(source, dest):
    with source.open("rb") as f:
        f.seek(80)
        count, = struct.unpack("<I", f.read(4))
        if not count or source.stat().st_size != 84 + count * 50:
            raise ValueError(f"Expected binary STL: {source}")
        original = np.fromfile(f, dtype=STL)["v"]
    if not np.isfinite(original).all():
        raise ValueError(f"Invalid coordinates: {source}")
    target = TARGETS.get(source.stem, 800)
    if count <= target:
        shutil.copyfile(source, dest)
        return count, count, 0.
    vertices, indices = np.unique(original.reshape(-1, 3), axis=0, return_inverse=True)
    meshes = pymeshlab.MeshSet()
    meshes.add_mesh(pymeshlab.Mesh(vertices.astype('f8'), indices.reshape(-1, 3).astype('i4')))
    meshes.meshing_decimation_quadric_edge_collapse(
        targetfacenum=target, qualitythr=0.1, optimalplacement=False)
    mesh = meshes.current_mesh()
    triangles = mesh.vertex_matrix()[mesh.face_matrix()]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normals, axis=1)
    valid = length > 1e-9
    result = np.zeros(valid.sum(), dtype=STL)
    result["v"] = triangles[valid]
    result["normal"] = normals[valid] / length[valid, None]
    if not len(result) or not np.isfinite(result["v"]).all():
        raise ValueError(f"Invalid reduction: {source}")
    error = np.abs(bounds(original) - bounds(result["v"])).max()
    if error > 3.0:
        raise ValueError(f"Bounds changed by more than 3 mm: {source}")
    with dest.open("xb") as f:
        f.write(struct.pack("<80sI", b"VRChat visual mesh", len(result)))
        result.tofile(f)
    return count, len(result), float(error)


def prepare(source, output):
    package = "ytlab_castella_modules"
    robot = ET.parse(source / "urdf/urdf.urdf").getroot()
    links = {link.get("name") for link in robot.findall("link")}
    if not {"base_footprint", "base_link", "realsense_2_link"} <= links:
        raise ValueError("Expected Castella URDF")
    dest = output / package
    if dest.resolve().is_relative_to(source.resolve()):
        raise ValueError("Output must be outside the source package")
    dest.mkdir(parents=True, exist_ok=False)
    before = after = 0
    for link in robot.findall("link"):
        for unused in link.findall("collision") + link.findall("inertial"):
            link.remove(unused)
    for item in robot.findall(".//visual/geometry/mesh") + robot.findall(".//visual/material/texture"):
        uri = item.get("filename")
        prefix = f"package://{package}/"
        if not uri.startswith(prefix):
            raise ValueError(uri)
        relative = Path(uri[len(prefix):])
        src = (source / relative).resolve()
        dst = (dest / relative).resolve()
        if not src.is_relative_to(source.resolve()) or not dst.is_relative_to(dest.resolve()):
            raise ValueError(uri)
        dst.parent.mkdir(parents=True, exist_ok=True)
        if src.suffix.lower() == ".stl":
            if [float(x) for x in item.get("scale", "").split()] != [.001] * 3:
                raise ValueError("Expected millimetre STL")
            old, new, delta = simplify(src, dst)
            print(f"{src.name}: {old} -> {new}, max bounds change {delta:.3f} mm")
            before += old
            after += new
        else:
            shutil.copyfile(src, dst)
            if src.suffix == ".dae":
                count = sum(int(t.get("count")) for t in ET.parse(src).iterfind(".//{*}triangles"))
                before += count
                after += count
    if after > 30000:
        raise ValueError("Visual budget exceeded (30000 triangles)")
    # A virtual front scan, separate from the physical LRF frames.
    robot.set("name", "castella")
    for name, parent, xyz, rpy in [
            ("laser_link", "base_footprint", "0.40 0 0.20", "0 0 0"),
            ("vrchat_camera_optical_frame", "realsense_2_link", "0 0 0",
             "-1.5707963267948966 0 -1.5707963267948966")]:
        ET.SubElement(robot, "link", name=name)
        joint = ET.SubElement(robot, "joint", name=name + "_mount", type="fixed")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=name)
        ET.SubElement(joint, "origin", xyz=xyz, rpy=rpy)
    robot.append(ET.fromstring("""<gazebo reference="realsense_2_link">
        <sensor name="front" type="rgbd_camera"><camera>
          <horizontal_fov>1.518</horizontal_fov>
          <image><width>160</width><height>120</height></image>
          <clip><near>0.4</near><far>8</far></clip>
        </camera></sensor></gazebo>"""))
    ET.indent(robot)
    ET.ElementTree(robot).write(dest / "urdf/castella.urdf", encoding="utf-8", xml_declaration=True)
    print(f"Visual triangles: {before} -> {after} ({100*(1-after/before):.2f}% reduction)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="source ytlab_castella_modules directory")
    parser.add_argument("output", type=Path, help="parent of the new package")
    args = parser.parse_args()
    prepare(args.source, args.output)
