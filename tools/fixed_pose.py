"""Bake a single URDF joint configuration into fixed link transforms."""
import math
import xml.etree.ElementTree as ET


def vector(text):
    v = tuple(map(float, text.split()))
    if len(v) != 3 or not all(map(math.isfinite, v)):
        raise ValueError(f"Invalid vector: {text}")
    return v


def product(a, b):
    return [[sum(x*y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1 - c
    return [[c+x*x*t, x*y*t-z*s, x*z*t+y*s],
            [y*x*t+z*s, c+y*y*t, y*z*t-x*s],
            [z*x*t-y*s, z*y*t+x*s, c+z*z*t]]


def rpy(m):
    horizontal = math.hypot(m[0][0], m[1][0])
    pitch = math.atan2(-m[2][0], horizontal)
    if horizontal < 1e-10:
        return 0., pitch, math.atan2(-m[0][1], m[1][1])
    return math.atan2(m[2][1], m[2][2]), pitch, math.atan2(m[1][0], m[0][0])


def move(joint, value):
    origin = joint.find("origin")
    if origin is None:
        origin = ET.SubElement(joint, "origin")
    roll, pitch, yaw = vector(origin.get("rpy", "0 0 0"))
    matrix = product(product(rotation((0, 0, 1), yaw), rotation((0, 1, 0), pitch)),
                     rotation((1, 0, 0), roll))
    axis = joint.find("axis")
    axis = vector(axis.get("xyz", "") if axis is not None else "1 0 0")
    length = math.hypot(*axis)
    if not length:
        raise ValueError(f"Zero axis on {joint.get('name')}")
    axis = [x/length for x in axis]
    if joint.get("type") == "prismatic":
        xyz = vector(origin.get("xyz", "0 0 0"))
        delta = product(matrix, [[x*value] for x in axis])
        origin.set("xyz", " ".join(str(x+d[0]) for x, d in zip(xyz, delta)))
    else:
        angles = rpy(product(matrix, rotation(axis, value)))
        origin.set("rpy", " ".join(map(str, angles)))


def bake_pose(robot, assignments):
    joints = {j.get("name"): j for j in robot.findall("joint")}
    if None in joints or len(joints) != len(robot.findall("joint")):
        raise ValueError("Missing or duplicate joint names")
    values = {}
    for assignment in assignments:
        name, sep, raw = assignment.partition(":=")
        if not sep or name not in joints or name in values or joints[name].get("type") == "fixed":
            raise ValueError(f"Expected a unique movable joint name:=value, got {assignment}")
        if joints[name].find("mimic") is not None:
            raise ValueError(f"Set the source of mimic joint {name}")
        values[name] = float(raw)

    def resolve(name, seen):
        if name in seen or name not in joints:
            raise ValueError(f"Invalid mimic chain at {name}")
        joint = joints[name]
        kind = joint.get("type")
        if kind not in ("revolute", "continuous", "prismatic"):
            raise ValueError(f"Unsupported movable joint {name}: {kind}")
        mimic = joint.find("mimic")
        value = values.get(name, 0.)
        if mimic is not None:
            source = resolve(mimic.get("joint"), seen | {name})
            value = source * float(mimic.get("multiplier", 1)) + float(mimic.get("offset", 0))
        limit = joint.find("limit")
        if kind != "continuous" and limit is not None:
            if not float(limit.get("lower", 0)) <= value <= float(limit.get("upper", 0)):
                raise ValueError(f"Outside joint limits: {name}={value}")
        if not math.isfinite(value):
            raise ValueError(f"Invalid joint position: {name}")
        return value

    positions = {n: resolve(n, set()) for n, j in joints.items() if j.get("type") != "fixed"}
    for name, value in positions.items():
        joint = joints[name]
        if value:
            move(joint, value)
        joint.set("type", "fixed")
        joint[:] = [e for e in joint if e.tag in ("parent", "child", "origin")]
