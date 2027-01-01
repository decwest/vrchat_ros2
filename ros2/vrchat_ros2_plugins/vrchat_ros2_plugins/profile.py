"""Translate a subset of Gazebo Sim declarations into a rigid avatar profile."""
from dataclasses import dataclass, field
import math
import re
import xml.etree.ElementTree as ET

from .compatibility import DRIVES, LIMITED_DRIVES, ODOM_SYSTEMS, Report
from .limits import LIMIT_TAGS, read_limits, resolve_limits
from .velocity import DEFAULT_EXTENT, workspace_extent
from .model import camera_from_urdf, scan_height
from .scan import MAX_RANGE, MIN_RANGE, validate_scan


OPTICAL = "vrchat_camera_optical_frame"
TARGETS = ("world", "self", "others")
CAMERA_TOPICS = ("color/image_raw", "depth/image_raw", "color/camera_info",
                 "depth/camera_info", "points", "front_points", "depth/scan")


@dataclass(frozen=True)
class Profile:
    drive: str
    command: str
    odom: str
    laser: str
    scan: str
    pose: bool
    camera: str
    scan_min: float = MIN_RANGE
    scan_max: float = MAX_RANGE
    scan_ttl: float = 0.25
    depth_scan_height: str = ""
    lidar_targets: str = "world"
    rgbd_targets: str = "world"
    workspace_extent: float = DEFAULT_EXTENT
    split_position: bool = False
    desktop_pose: bool = False
    limits: dict = field(default_factory=dict, hash=False)


def _targets(p, key, enabled):
    value = p.get(key, "world")
    names = value.split(",")
    if ((key in p.attrib and not enabled) or len(set(names)) != len(names)
            or not set(names).issubset(TARGETS)):
        raise ValueError(f"Invalid {key} or missing sensor: {value!r}")
    return value


def read_profile(robot):
    """Read the prepared URDF, including the original sensor-free Hybrid format."""
    p = robot.find("vrchat")
    if p is None or p.get("drive") not in DRIVES.values() or len(robot.findall("vrchat")) != 1:
        raise ValueError("Expected one prepared Hybrid profile from prepare_robot.py")
    links = {link.get("name") for link in robot.findall("link")}
    laser = p.get("laser", "")
    if "base_footprint" not in links or (laser and laser not in links):
        raise ValueError("Unknown base or laser mount")
    camera = p.get("camera", "")
    transport = p.get("pose")
    if transport not in (None, "spout", "desktop"):
        raise ValueError("Unknown pose transport")
    pose = transport is not None
    if camera:
        if transport != "spout" or OPTICAL not in links:
            raise ValueError("Expected Spout and an optical frame")
        camera_from_urdf(ET.tostring(robot))
    command, odom, scan = p.get("command", "cmd_vel"), p.get("odom", "odom"), p.get("scan", "scan")
    topics = [command, odom] + ([scan] if laser else []) + ([camera] if camera else [])
    for topic in topics:
        if not re.fullmatch(r"/?[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*", topic) or "__" in topic:
            raise ValueError(f"Unsupported ROS topic: {topic!r}")
    active = [command, odom, "tf", "tf_static", "robot_description"]
    if laser:
        active.append(scan)
    if pose:
        active.extend(("vrchat/pose", "world/pose"))
    if camera:
        active.extend(camera + "/" + suffix for suffix in CAMERA_TOPICS)
    if len({s.lstrip("/") for s in active}) != len(active):
        raise ValueError("Duplicate robot topics")
    if not laser and {"scan_min", "scan_max", "scan_ttl"}.intersection(p.attrib):
        raise ValueError("Scan settings require a lidar")
    minimum = float(p.get("scan_min", MIN_RANGE))
    maximum = float(p.get("scan_max", MAX_RANGE))
    ttl = float(p.get("scan_ttl", 0.25))
    validate_scan(ttl, minimum, maximum)
    height = p.get("depth_scan_height", "")
    scan_height(height, camera)
    mode = p.get("position_sync", "single")
    if mode not in ("single", "split"):
        raise ValueError("Expected single or split position_sync")
    return Profile(p.get("drive"), command, odom, laser, scan, pose, camera,
                   minimum, maximum, ttl, height, _targets(p, "lidar_targets", laser),
                   _targets(p, "rgbd_targets", camera),
                   workspace_extent(p.get("workspace_extent", DEFAULT_EXTENT)), mode == "split",
                   transport == "desktop", resolve_limits({k: p.get(k) for k in LIMIT_TAGS if k in p.attrib}))


def _visibility(config, p, lidar, rgbd):
    enabled = {key for key, name in (("lidar", lidar), ("rgbd", rgbd)) if name}
    rules = {}
    for rule in config.findall("visibility"):
        scope = rule.get("sensor")
        attrs = set(rule.attrib) - {"sensor"}
        if (not enabled or (scope is not None and scope not in enabled) or scope in rules
                or not attrs or not attrs.issubset(TARGETS) or len(rule) or (rule.text or "").strip()):
            raise ValueError("Invalid or duplicate visibility rule, or missing sensor")
        flags = {k: rule.get(k, "true" if k == "world" else "false").lower() for k in TARGETS}
        if not set(flags.values()).issubset({"true", "false", "1", "0"}):
            raise ValueError("Expected boolean visibility flags")
        rules[scope] = ",".join(k for k in TARGETS if flags[k] in ("true", "1"))
        if not rules[scope]:
            raise ValueError("Select at least one visibility target")
    for key in ("lidar", "rgbd"):
        if key in enabled and (key in rules or None in rules):
            p.set(key + "_targets", rules.get(key, rules.get(None)))


def _selection(robot, p, lidar, rgbd):
    """Resolve source-only references without copying Gazebo calibration."""
    configs = robot.findall("vrchat_sensors")
    if not configs:
        return lidar, rgbd
    config = configs[0]
    if (len(configs) != 1 or set(config.attrib) - {"lidar", "rgbd", "scan_ttl"}
            or len(config.findall("depth_scan")) > 1
            or any(child.tag not in ("depth_scan", "visibility") for child in config)
            or any(not value.strip() for value in config.attrib.values())):
        raise ValueError("Invalid or duplicate vrchat_sensors")
    for key, selected in (("lidar", lidar), ("rgbd", rgbd)):
        if selected and key in config.attrib and selected != config.get(key):
            raise ValueError(f"--{key} conflicts with vrchat_sensors")
    if "scan_ttl" in config.attrib:
        p.set("scan_ttl", config.get("scan_ttl"))
    band = config.find("depth_scan")
    if band is not None:
        if len(band) or set(band.attrib) != {"min_height", "max_height"}:
            raise ValueError("depth_scan requires min_height and max_height")
        p.set("depth_scan_height", f"{band.get('min_height')},{band.get('max_height')}")
    lidar, rgbd = lidar or config.get("lidar"), rgbd or config.get("rgbd")
    _visibility(config, p, lidar, rgbd)
    return lidar, rgbd


def _range(sensor):
    ranges = sensor.findall("lidar/range") + sensor.findall("ray/range")
    if not ranges:
        return MIN_RANGE, MAX_RANGE
    if len(ranges) != 1 or any(len(ranges[0].findall(k)) != 1 for k in ("min", "max")):
        raise ValueError("Expected one lidar range with min and max")
    low, high = (float(ranges[0].findtext(k)) for k in ("min", "max"))
    if not 0 <= low < high < float("inf") or low >= MAX_RANGE or high <= MIN_RANGE:
        raise ValueError("Invalid lidar range or no overlap with VRCRaycast")
    return max(low, MIN_RANGE), min(high, MAX_RANGE)


def _sensor(robot, name, kinds):
    found = [(g.get("reference"), s) for g in robot.findall("gazebo")
             for s in g.findall("sensor") if s.get("name") == name and s.get("type") in kinds]
    if len(found) != 1:
        raise ValueError(f"Expected one {kinds} sensor named {name!r}")
    link, sensor = found[0]
    poses = sensor.findall("pose")
    # Gazebo Classic often writes an explicit identity pose on a link-mounted sensor.
    if poses and (len(poses) != 1 or poses[0].attrib or len(poses[0]) or
                  list(map(float, (poses[0].text or "").split())) != [0.] * 6):
        raise ValueError(f"Mount {name} via a URDF link, without a sensor offset")
    if link not in {e.get("name") for e in robot.findall("link")}:
        raise ValueError(f"Unknown mount for {name}")
    return link, sensor


def _optical_frame(robot, link, report):
    frames = robot.findall(f"link[@name='{OPTICAL}']")
    mounts = [j for j in robot.findall("joint") if j.find("child") is not None
              and j.find("child").get("link") == OPTICAL]
    if frames or mounts:
        if len(frames) != 1 or len(mounts) != 1 or link == OPTICAL:
            raise ValueError("Expected one optical frame with one mounting joint")
        joint = mounts[0]
        if (joint.get("type") != "fixed" or len(joint.findall("parent")) != 1
                or joint.find("parent").get("link") != link or len(joint.findall("origin")) != 1):
            raise ValueError(f"Expected a fixed optical frame on {link}")
        origin = joint.find("origin")
        xyz = tuple(map(float, origin.get("xyz", "0 0 0").split()))
        rpy = tuple(map(float, origin.get("rpy", "0 0 0").split()))
        if (len(xyz) != 3 or len(rpy) != 3 or not all(map(math.isfinite, xyz + rpy))
                or any(abs(v) > 1e-8 for v in xyz)
                or any(abs(math.remainder(v - expected, math.tau)) > 1e-6
                       for v, expected in zip(rpy, (-math.pi / 2, 0., -math.pi / 2)))):
            raise ValueError("Conflicting optical transform: expected zero offset and RPY -pi/2 0 -pi/2")
        report.add("SUPPORTED", OPTICAL, f"reused fixed frame on {link}")
        return
    if robot.find(f"joint[@name='{OPTICAL}_mount']") is not None:
        raise ValueError("Reserved VRChat optical joint already exists")
    ET.SubElement(robot, "link", name=OPTICAL)
    joint = ET.SubElement(robot, "joint", name=OPTICAL + "_mount", type="fixed")
    ET.SubElement(joint, "parent", link=link)
    ET.SubElement(joint, "child", link=OPTICAL)
    ET.SubElement(joint, "origin", xyz="0 0 0", rpy="-1.5707963267948966 0 -1.5707963267948966")
    report.add("ADAPTED", OPTICAL, f"generated fixed frame on {link}")


def _camera(robot, link, sensor, report):
    _optical_frame(robot, link, report)
    g = ET.SubElement(robot, "gazebo", reference=link)
    dest = ET.SubElement(g, "sensor", name=sensor.get("name"), type="rgbd_camera")
    camera = ET.SubElement(dest, "camera")
    ET.SubElement(camera, "horizontal_fov").text = sensor.findtext("camera/horizontal_fov")
    original = tuple(sensor.findtext("camera/image/" + k) for k in ("width", "height"))
    size = original if original == ("80", "60") else ("160", "120")
    image = ET.SubElement(camera, "image")
    for key, value in zip(("width", "height"), size):
        ET.SubElement(image, key).text = value
    near = float(sensor.findtext("camera/clip/near", "nan"))
    far = float(sensor.findtext("camera/clip/far", "nan"))
    if not 0 < near < far < float("inf"):
        raise ValueError("Invalid RGB-D clipping planes")
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = str(max(near, .05))
    ET.SubElement(clip, "far").text = str(min(far, 8.))
    name = sensor.get("name")
    report.add("SUPPORTED" if original == size else "ADAPTED", name + ".resolution",
               f"{original} -> {size}")
    report.add("SUPPORTED" if near >= .05 and far <= 8 else "ADAPTED", name + ".clip",
               f"{near}..{far} -> {clip.findtext('near')}..{clip.findtext('far')} m")


def configure(robot, menu, drive=None, lidar=None, rgbd=None, pose=False, extent=None, position_sync=None, report=None):
    """Replace simulator extensions on an in-memory copy, before mesh simplification."""
    report = report or Report()
    systems = {}
    for plugin in robot.findall("gazebo/plugin"):
        name = plugin.get("name", "")
        system = name.split("::")[-1]
        if (name not in ("gz::sim::systems::" + system, "ignition::gazebo::systems::" + system)
                or system not in (*DRIVES, "OdometryPublisher", "PosePublisher")):
            continue
        if system in systems:
            raise ValueError(f"Duplicate {system}")
        systems[system] = plugin
    motion = [key for key in systems if key in DRIVES]
    if len(motion) > 1:
        raise ValueError("Select one Gazebo motion system in Xacro")
    limits = read_limits(systems[motion[0]]) if motion and motion[0] in LIMITED_DRIVES else {}
    report.plugins(robot, systems)
    inferred = DRIVES[motion[0]] if motion else None
    if inferred and drive and inferred != drive:
        raise ValueError("--drive conflicts with Gazebo motion system")
    if not inferred and not drive:
        if robot.findall("ros2_control") or len(robot.findall("gazebo/plugin")) != len(systems):
            raise ValueError("Cannot infer Hybrid motion from controller plugins. "
                             "Specify --drive differential or --drive omni")
        report.add("ADAPTED", "drive", "no drive declared, using differential")
    if robot.find("vrchat") is not None:
        raise ValueError("Use the original URDF, not a prepared profile")
    p = ET.SubElement(robot, "vrchat", menu=menu, drive=drive or inferred or "differential")
    if inferred or drive:
        report.add("SUPPORTED", "drive", p.get("drive"))
    workspaces = robot.findall("vrchat_workspace")
    if workspaces:
        item = workspaces[0]
        if (len(workspaces) != 1 or "extent" not in item.attrib
                or set(item.attrib) - {"extent", "position_sync"} or len(item)
                or (item.text or "").strip()):
            raise ValueError("Expected one vrchat_workspace with an extent attribute")
        source = workspace_extent(item.get("extent"))
        if extent is not None and workspace_extent(extent) != source:
            raise ValueError("--workspace-extent conflicts with vrchat_workspace")
        extent = source
        if "position_sync" in item.attrib:
            if position_sync is not None and position_sync != item.get("position_sync"):
                raise ValueError("--position-sync conflicts with vrchat_workspace")
            position_sync = item.get("position_sync")
    if position_sync is not None:
        if position_sync not in ("single", "split"):
            raise ValueError("Expected single or split position_sync")
        p.set("position_sync", position_sync)
    if extent is not None:
        p.set("workspace_extent", str(workspace_extent(extent)))
    lidar, rgbd = _selection(robot, p, lidar, rgbd)

    def topic(key, element, field):
        if len(element.findall(field)) > 1:
            raise ValueError(f"Duplicate {field}")
        value = element.findtext(field)
        if value is not None:
            value = value.strip()
            if not value:
                raise ValueError(f"Empty {field}")
            if key in p.attrib and p.get(key) != value:
                raise ValueError(f"Conflicting {field}")
            p.set(key, value)

    if motion:
        topic("command", systems[motion[0]], "topic")
        if limits:
            for key, value in limits.items():
                p.set(key, str(value))
            report.add("ADAPTED", "drive.limits",
                       "Signed body limits per axis, Hybrid watchdog and input bounds remain active")
    for system in ODOM_SYSTEMS:
        if system in systems:
            topic("odom", systems[system], "odom_topic")
    selected = set()
    if lidar:
        mount, sensor = _sensor(robot, lidar, ("lidar", "gpu_lidar", "ray"))
        if any(int(sensor.findtext(tag + "/scan/vertical/samples", "1")) != 1
               for tag in ("lidar", "ray")):
            raise ValueError("Only planar lidar is supported")
        p.set("laser", mount)
        topic("scan", sensor, "topic")
        if sensor.get("type") == "ray" and "scan" not in p.attrib:
            topic("scan", sensor, "plugin[@filename='libgazebo_ros_laser.so']/topicName")
        minimum, maximum = _range(sensor)
        p.set("scan_min", str(minimum))
        p.set("scan_max", str(maximum))
        selected.add(sensor)
        source = sensor.find("topic")
        if source is None and sensor.get("type") == "ray":
            source = sensor.find("plugin[@filename='libgazebo_ros_laser.so']/topicName")
        report.sensor(sensor, "lidar", mount, p.get("scan", "scan"), source)
        limits = sensor.findall("lidar/range") + sensor.findall("ray/range")
        if limits:
            requested = tuple(float(limits[0].findtext(k)) for k in ("min", "max"))
            status = "SUPPORTED" if requested == (minimum, maximum) else "ADAPTED"
            report.add(status, lidar + ".range", f"{requested} -> {minimum}..{maximum} m")
        else:
            report.add("ADAPTED", lidar + ".range", f"default {minimum}..{maximum} m")
    if pose or rgbd or "PosePublisher" in systems:
        p.set("pose", "spout" if rgbd else "desktop")
    if rgbd:
        mount, sensor = _sensor(robot, rgbd, ("rgbd_camera", "camera"))
        if sensor.get("type") == "camera":
            print(f"{rgbd}: synthesizing depth from Unity at the selected RGB camera")
        topic("camera", sensor, "topic")
        if "camera" not in p.attrib:
            p.set("camera", "vrchat/camera")
        selected.add(sensor)
        report.sensor(sensor, "rgbd", mount, p.get("camera"), sensor.find("topic"))
    for other in robot.findall("gazebo/sensor"):
        if other not in selected:
            report.add("IGNORED", other.get("name") or "sensor", "not selected or unsupported")
    for node in list(robot):
        if node.tag not in ("link", "joint", "material", "vrchat"):
            robot.remove(node)
    if rgbd:
        _camera(robot, mount, sensor, report)
    print(read_profile(robot))
