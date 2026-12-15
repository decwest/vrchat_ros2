"""Fail if the Windows demo URDF differs from the ROS-generated model."""

import sys
import xml.etree.ElementTree as ET


def normalized(path, backend=None):
    tree = ET.parse(path)
    if backend:
        plugin = tree.find("ros2_control/hardware/plugin")
        if plugin.text != backend:
            raise ValueError(f"Unexpected hardware in {path}")
        plugin.text = "hardware"
    for element in tree.iter():
        element.text = (element.text or "").strip()
        element.tail = ""
    return ET.canonicalize(ET.tostring(tree.getroot(), encoding="unicode"))


if __name__ == "__main__":
    if normalized(sys.argv[1]) != normalized(sys.argv[2]):
        raise SystemExit("Regenerate samples/diffbot.urdf with xacro backend:=vrchat")
    if len(sys.argv) == 4 and normalized(sys.argv[2], "vrchat_ros2_control/VRChatSystem") != normalized(
            sys.argv[3], "gz_ros2_control/GazeboSimSystem"):
        raise SystemExit("Backends must share links, joints and sensor parameters")
