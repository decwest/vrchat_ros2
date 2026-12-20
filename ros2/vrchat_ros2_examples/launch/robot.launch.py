"""Launch the systems selected in the same prepared URDF used by Unity."""
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from vrchat_ros2_plugins.profile import CAMERA_TOPICS, read_profile


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    robot = ET.parse(Path(arg("model_file"))).getroot()
    p = read_profile(robot)
    # Unity batches the visual tree at zero joint positions. Match that tree in TF.
    for joint in robot.findall("joint"):
        joint.set("type", "fixed")
        for element in list(joint):
            if element.tag not in ("origin", "parent", "child"):
                joint.remove(element)
    xml = ParameterValue(ET.tostring(robot, encoding="unicode"), value_type=str)
    bridge = "vrchat_ros2_bridge"
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": xml}]),
        Node(package=bridge, executable="velocity_control", parameters=[{"drive": p.drive}],
             remappings=[("cmd_vel", p.command), ("odom", p.odom)]),
        Node(package=bridge, executable="osc_bridge",
             remappings=[("diff_drive_controller/odom", p.odom), ("scan", p.scan)],
             parameters=[{"osc_host": arg("osc_host"), "osc_port": int(arg("osc_port")),
                          "listen_host": arg("listen_host"), "compensate_yaw": True,
                          "listen_port": int(arg("listen_port")) if p.laser else 0,
                          "enable_scan": bool(p.laser), "scan_frame": p.laser or "laser_link"}]),
    ]
    if p.pose:
        params = {"listen_host": arg("listen_host"), "listen_port": int(arg("pose_port")),
                  "enable_camera": bool(p.camera)}
        remaps = []
        if p.camera:
            params["robot_description"] = xml
            for suffix in CAMERA_TOPICS:
                remaps.append(("vrchat/camera/" + suffix, p.camera + "/" + suffix))
        nodes.append(Node(package=bridge, executable="pose_publisher",
                          parameters=[params], remappings=remaps))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("pose_port", default_value="9010"),
        OpaqueFunction(function=setup),
    ])
