"""Launch the systems selected in the same prepared URDF used by Unity."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from vrchat_ros2_plugins.profile import CAMERA_TOPICS, read_profile
from vrchat_ros2_plugins.model import camera_from_urdf, scan_height
from vrchat_ros2_plugins.viewer import resolve_visuals


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    robot = ET.parse(Path(arg("model_file"))).getroot()
    p = read_profile(robot)
    if arg("resolve_visuals") == "true":
        resolve_visuals(robot, arg("model_file"))
    # Unity batches the visual tree at zero joint positions. Match that tree in TF.
    for joint in robot.findall("joint"):
        joint.set("type", "fixed")
        for element in list(joint):
            if element.tag not in ("origin", "parent", "child"):
                joint.remove(element)
    height = arg("depth_scan_height") or p.depth_scan_height
    bounds = None if height == "center" else scan_height(height, p.camera)
    if bounds:
        from vrchat_ros2_plugins.height_scan import add_scan_frame
        add_scan_frame(robot, camera_from_urdf(ET.tostring(robot)), bounds)
    xml = ParameterValue(ET.tostring(robot, encoding="unicode"), value_type=str)
    bridge = "vrchat_ros2_bridge"
    managed = arg("managed") == "true"
    motion = [("cmd_vel", p.command), ("odom", p.odom)]
    controller = {"drive": p.drive, "workspace_extent": p.workspace_extent,
                  "drive_limits": ParameterValue(json.dumps(p.limits), value_type=str)}
    link = {"split_position": p.split_position,
            "workspace_extent": p.workspace_extent, "osc_host": arg("osc_host"), "osc_port": int(arg("osc_port")),
            "listen_host": arg("listen_host"), "compensate_yaw": True,
            "listen_port": int(arg("listen_port")) if p.laser or managed else 0,
            "enable_scan": bool(p.laser), "scan_frame": p.laser or "laser_link",
            "scan_min": p.scan_min, "scan_max": p.scan_max, "scan_ttl": p.scan_ttl}
    required = {"on_exit": [Shutdown(reason="Required simulation process exited")]} if managed else {}
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", **required,
             parameters=[{"robot_description": xml}]),
    ]
    if managed:
        remaps = motion + [("scan", p.scan)]
        if p.camera:
            remaps.append(("vrchat/camera/depth/image_raw", p.camera + "/depth/image_raw"))
        nodes.append(Node(package=bridge, executable="simulation", name="vrchat_simulation",
                          output="screen", **required,
                          parameters=[link, controller, {"require_pose": p.pose,
                                             "entity_name": ParameterValue(robot.get("name") or "robot", value_type=str),
                                             "service_namespace": ParameterValue(arg("service_namespace"), value_type=str),
                                             "require_camera": bool(p.camera)}], remappings=remaps))
    else:
        nodes.extend([
            Node(package=bridge, executable="velocity_control",
                 parameters=[controller], remappings=motion),
            Node(package=bridge, executable="osc_bridge", parameters=[link],
                 remappings=[("diff_drive_controller/odom", p.odom), ("scan", p.scan)]),
        ])
    if p.pose:
        params = {"listen_host": arg("listen_host"), "listen_port": int(arg("pose_port")),
                  "enable_camera": bool(p.camera)}
        remaps = []
        if p.camera:
            params["robot_description"] = xml
            if bounds:
                params["depth_scan_height"] = ParameterValue(height, value_type=str)
            for suffix in CAMERA_TOPICS:
                remaps.append(("vrchat/camera/" + suffix, p.camera + "/" + suffix))
        nodes.append(Node(package=bridge, executable="pose_publisher", **required,
                          parameters=[params], remappings=remaps))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("depth_scan_height", default_value="",
                              description="Empty inherits URDF, center uses central rows, or min,max metres above base_footprint"),
        DeclareLaunchArgument("resolve_visuals", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("managed", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("service_namespace", default_value="/vrchat"),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("pose_port", default_value="9010"),
        OpaqueFunction(function=setup),
    ])
