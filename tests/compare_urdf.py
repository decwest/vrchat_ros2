"""Fail if the Windows demo URDF differs from the ROS-generated model."""

import sys
import xml.etree.ElementTree as ET


def normalized(path):
    tree = ET.parse(path)
    for element in tree.iter():
        element.text = (element.text or "").strip()
        element.tail = ""
    return ET.canonicalize(ET.tostring(tree.getroot(), encoding="unicode"))


if __name__ == "__main__":
    if normalized(sys.argv[1]) != normalized(sys.argv[2]):
        raise SystemExit("Regenerate samples/diffbot.urdf with xacro backend:=vrchat")
