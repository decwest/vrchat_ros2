"""Describe the effective Hybrid conversion, without exporting plugin parameters."""


from .limits import LIMIT_TAGS


DRIVES = {"DiffDrive": "differential", "VelocityControl": "omni", "MecanumDrive": "omni"}
LIMITED_DRIVES = ("DiffDrive", "MecanumDrive")
ODOM_SYSTEMS = (*LIMITED_DRIVES, "OdometryPublisher")


class Report:
    def __init__(self):
        self.entries = []

    def add(self, status, field, detail):
        self.entries.append(dict(status=status, field=field, detail=detail))
        print(f"[{status}] {field}: {detail}")

    def ignored(self, field, node, reason):
        if node.tag in ("wheel_radius", "wheel_separation", "wheelbase", "update_rate", "samples", "resolution"):
            reason = f"{(node.text or '').strip()} ({reason})"
        self.add("IGNORED", field, reason)

    def plugins(self, robot, systems):
        for control in robot.findall("ros2_control"):
            plugin = control.findtext("hardware/plugin") or "unspecified hardware"
            self.add("IGNORED", "ros2_control",
                     f"{plugin}, {len(control.findall('joint'))} joints. Hybrid uses body velocity only")
        for node in robot.findall("gazebo/plugin"):
            if node not in systems.values():
                self.add("IGNORED", "plugin", node.get("name") or node.get("filename") or "unnamed")
        for name, node in systems.items():
            self.add("ADAPTED", name, "Hybrid implementation, no Gazebo library loaded")
            for child in node:
                key = name + "." + child.tag
                if ((name in LIMITED_DRIVES and child.tag in LIMIT_TAGS) or
                        (child.tag == "topic" and name in DRIVES) or
                        (child.tag == "odom_topic" and name in ODOM_SYSTEMS)):
                    self.add("SUPPORTED", key, (child.text or "").strip())
                else:
                    self.ignored(key, child, "not used by the planar body controller")

    def sensor(self, node, kind, mount, topic, used_topic):
        name = node.get("name")
        self.add("SUPPORTED", name + ".mount", mount)
        if used_topic is not None:
            self.add("SUPPORTED", name + ".topic", topic)
        if kind == "lidar":
            self.add("ADAPTED", name + ".scan", "19 rays over 180 degrees, OSC changes only")
        else:
            self.add("ADAPTED", name + ".type", node.get("type") + " -> RGB-D via Spout")
            self.add("SUPPORTED", name + ".horizontal_fov", node.findtext("camera/horizontal_fov"))
        handled = {used_topic, node.find("pose")}
        paths = ("camera/horizontal_fov", "camera/image/width", "camera/image/height",
                 "camera/clip/near", "camera/clip/far") if kind == "rgbd" else (
                     "lidar/range/min", "lidar/range/max", "ray/range/min", "ray/range/max")
        handled.update(node.find(key) for key in paths)

        def visit(element, prefix):
            for child in element:
                key = prefix + "." + child.tag
                if len(child):
                    visit(child, key)
                elif child not in handled:
                    why = "delivery depends on the avatar and transport" if child.tag == "update_rate" else "backend specific"
                    self.ignored(key, child, why)

        visit(node, name)
