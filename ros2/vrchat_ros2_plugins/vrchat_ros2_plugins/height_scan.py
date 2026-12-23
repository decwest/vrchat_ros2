"""Horizontal scans through a height band of a rigid robot's depth image."""
import math
import xml.etree.ElementTree as ET

import numpy as np

FRAME = "vrchat_depth_scan"


def _triple(origin, key):
    values = np.array((origin.get(key, "0 0 0") if origin is not None else "0 0 0").split(),
                      dtype=float)
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError(f"Invalid joint {key}")
    return values


def mount_transform(robot, link):
    """Compose fixed joint origins from mount to base_footprint (URDF ZYX)."""
    parents = {j.find("child").get("link"): j for j in robot.findall("joint")}
    xyz, rotation = np.zeros(3), np.eye(3)
    seen = set()
    while link != "base_footprint":
        joint = parents.get(link)
        if joint is None or link in seen or joint.get("type") != "fixed":
            raise ValueError(f"Expected a fixed camera chain to base_footprint at {link}")
        seen.add(link)
        origin = joint.find("origin")
        r, p, y = _triple(origin, "rpy")
        cr, cp, cy = map(math.cos, (r, p, y))
        sr, sp, sy = map(math.sin, (r, p, y))
        rot = np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                        [-sp, cp*sr, cp*cr]])
        xyz = rot @ xyz + _triple(origin, "xyz")
        rotation = rot @ rotation
        link = joint.find("parent").get("link")
    return xyz, rotation


def add_scan_frame(robot, camera, bounds):
    if any(e.get("name") in (FRAME, FRAME + "_mount") for e in robot):
        raise ValueError(f"Reserved scan frame or joint: {FRAME}")
    xyz, rot = mount_transform(robot, camera.mount)
    yaw = math.atan2(rot[1, 0], rot[0, 0])
    height = bounds[0] / 2 + bounds[1] / 2
    ET.SubElement(robot, "link", name=FRAME)
    joint = ET.SubElement(robot, "joint", name=FRAME + "_mount", type="fixed")
    ET.SubElement(joint, "parent", link="base_footprint")
    ET.SubElement(joint, "child", link=FRAME)
    ET.SubElement(joint, "origin", xyz=f"{xyz[0]} {xyz[1]} {height}", rpy=f"0 0 {yaw}")


class HeightScan:
    frame = FRAME

    def __init__(self, camera, robot, bounds):
        self.camera, self.bounds = camera, bounds
        xyz, rotation = mount_transform(robot, camera.mount)
        _, level = mount_transform(robot, FRAME)
        self.height = xyz[2]
        # Depth is axial. In a ROS camera mount, forward/left/up are X/Y/Z.
        w, h = camera.width, camera.height
        f = w / (2 * math.tan(camera.hfov / 2))
        y, x = np.indices((h, w))
        rays = np.stack([np.ones_like(x), ((w-1)/2-x)/f, ((h-1)/2-y)/f])
        forward, left, self.up = level.T @ rotation @ rays.reshape(3, -1)
        self.scale = np.hypot(forward, left)
        angles = np.arctan2(left, forward)
        self.half = float(np.max(np.abs(angles)))
        # Pitch makes the lower rows of a downward-looking camera span wider
        # angles. Avoid empty bins between adjacent columns of a flat wall.
        spacing = 1 / f
        if forward.min() > 0:
            grid = angles.reshape(h, w)
            spacing = max(spacing, np.abs(np.diff(grid, axis=0)).max(),
                          np.abs(np.diff(grid, axis=1)).max())
        mid = max(1, int(self.half / spacing))
        self.step = self.half / mid
        self.count = 2 * mid + 1
        self.bins = np.rint(angles / self.step).astype(int) + mid
        self.minimum = float(camera.near * self.scale.min())
        self.maximum = float(camera.far * self.scale.max())

    def ranges(self, depth):
        c = self.camera
        z = np.frombuffer(depth, dtype="<f4").reshape(c.width * c.height)
        valid = np.isfinite(z) & (z >= c.near) & (z <= c.far) & (self.scale > 1e-9)
        with np.errstate(invalid="ignore"):
            height = self.height + z * self.up
        valid &= (height >= self.bounds[0]) & (height <= self.bounds[1])
        result = np.full(self.count, np.inf)
        np.minimum.at(result, self.bins[valid], z[valid] * self.scale[valid])
        result[~np.isfinite(result)] = np.nan
        return result.tolist()
