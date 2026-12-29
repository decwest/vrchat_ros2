"""Prepare the Willow Garage PR2 with a relaxed, symmetric transport pose."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import xacro

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from prepare_robot import prepare

URL = "https://github.com/PR2/pr2_common.git"
REVISION = "9a8e4fbcf66523ca14faf651c23513ee1ac29ccb"
COLORS = {"shell": "0.91 0.93 0.95", "graphite": "0.14 0.17 0.20",
          "silver": "0.53 0.59 0.66", "blue": "0.08 0.38 0.72"}


def posture():
    joints = ["torso_lift_joint:=0.10", "head_tilt_joint:=0.10"]
    for side, sign in (("l", 1), ("r", -1)):
        joints.extend([f"{side}_shoulder_pan_joint:={sign * 0.60}",
                       f"{side}_shoulder_lift_joint:=1.24",
                       f"{side}_upper_arm_roll_joint:={sign * 0.96}",
                       f"{side}_elbow_flex_joint:=-1.36",
                       f"{side}_gripper_l_finger_joint:=0.06"])
    return joints


def color(stem):
    if stem in ("base", "torso_lift", "shoulder_pan", "upper_arm", "forearm", "head_pan"):
        return "shell"
    if stem in ("shoulder_lift", "wrist_flex"):
        return "blue"
    if stem in ("gripper_palm", "l_finger", "caster", "elbow_flex"):
        return "silver"
    return "graphite"


def adapt(package, lidar=False, rgbd=False, height=None, lidar_targets=None, rgbd_targets=None):
    # ROS 1 nested includes cannot use the ament index on a standalone PC.
    for path in package.rglob("*.xacro"):
        text = path.read_text(encoding="utf-8")
        path.write_text(text.replace("$(find pr2_description)", package.as_posix()), encoding="utf-8")
    doc = xacro.process_file(str(package / "robots/pr2.urdf.xacro"))
    robot = ET.fromstring(doc.toxml())
    if lidar or rgbd:
        sensors = ET.SubElement(robot, "vrchat_sensors")
        for key, targets in (("lidar", lidar_targets), ("rgbd", rgbd_targets)):
            if targets:
                ET.SubElement(sensors, "visibility", sensor=key, **{
                    k: str(k in targets).lower() for k in ("world", "self", "others")})
        if lidar:
            sensors.set("lidar", "base_laser")
        if rgbd:
            sensors.set("rgbd", "wide_stereo_l_stereo_camera_sensor")
        if height:
            ET.SubElement(sensors, "depth_scan", min_height=str(height[0]), max_height=str(height[1]))
    for material in robot.findall("material"):
        robot.remove(material)
    for name, rgb in COLORS.items():
        material = ET.Element("material", name=name)
        ET.SubElement(material, "color", rgba=rgb + " 1")
        robot.insert(0, material)
    for link in robot.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                # Omit the rear bellows proxy and two 1 mm accelerometer boxes.
                if visual.find("geometry/box") is None:
                    raise ValueError(f"Unexpected PR2 visual: {link.get('name')}")
                link.remove(visual)
                continue
            # Use upstream STL counterparts instead of textured COLLADA files.
            uri = mesh.get("filename").replace(".dae", ".stl")
            mesh.set("filename", uri)
            for material in visual.findall("material"):
                visual.remove(material)
            ET.SubElement(visual, "material", name=color(Path(uri).stem))
    file = package / "urdf/pr2.urdf"
    ET.ElementTree(robot).write(file, encoding="utf-8")
    return file


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--position-sync", choices=("single", "split"),
                        help="OSC position encoding for remote observers")
    parser.add_argument("--workspace-extent", type=float, metavar="METRES",
                        help="Planar travel per axis from the start (default +/-5 m)")
    parser.add_argument("--lidar", action="store_true", help="Use the base laser")
    parser.add_argument("--pose", action="store_true", help="Include world pose without RGB-D")
    parser.add_argument("--rgbd", action="store_true", help="Render depth at the left wide camera")
    parser.add_argument("--depth-scan-height", type=float, nargs=2, metavar=("MIN", "MAX"),
                        help="Store a default height band in metres for --rgbd")
    for key in ("lidar", "rgbd"):
        parser.add_argument(f"--{key}-targets", nargs="+", choices=("world", "self", "others"),
                            help=f"Avatar build targets for --{key} (default: world)")
    args = parser.parse_args()
    if (args.lidar_targets and not args.lidar) or (args.rgbd_targets and not args.rgbd):
        parser.error("Target selection requires the corresponding --lidar or --rgbd")
    if args.depth_scan_height and not args.rgbd:
        parser.error("--depth-scan-height requires --rgbd")
    with tempfile.TemporaryDirectory() as tmp:
        def git(*args):
            subprocess.run(["git", *args], cwd=tmp, check=True)

        git("init", "-q")
        git("fetch", "--depth=1", URL, REVISION)
        git("checkout", REVISION, "--", "pr2_description")
        package = Path(tmp) / "pr2_description"
        source = adapt(package, args.lidar, args.rgbd, args.depth_scan_height,
                       args.lidar_targets, args.rgbd_targets)
        model = prepare(source, args.output, "pr2", "PR2", "omni", joint=posture(), pose=args.pose,
                        workspace_extent=args.workspace_extent, position_sync=args.position_sync)
        dest = model.parent.parent
        shutil.copyfile(package / "package.xml", dest / "upstream-package.xml")
        (dest / "SOURCE.txt").write_text(
            f"{URL} {REVISION} pr2_description (see upstream-package.xml)\n"
            "VRChat visual derivative: fixed pose, simplified STL counterparts, custom colors, "
            "box proxies omitted. No upstream meshes bundled in vrchat_ros2.\n", encoding="utf-8")


if __name__ == "__main__":
    main()
