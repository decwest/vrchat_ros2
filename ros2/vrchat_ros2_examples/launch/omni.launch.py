"""Run a legacy omnidirectional profile with fixed sensor frames."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from vrchat_ros2_plugins.model import camera_from_urdf


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    xml = Path(arg("model_file")).read_text(encoding="utf-8")
    links = {link.get("name") for link in ET.fromstring(xml).findall("link")}
    if not {"base_footprint", "base_link", "laser_link", "vrchat_camera_optical_frame"} <= links:
        raise ValueError("Expected base_footprint, base_link, laser_link and vrchat_camera_optical_frame")
    camera = camera_from_urdf(xml)
    front = arg("front_monitor") == "true"
    if front and camera.mount != "realsense_2_link":
        raise ValueError("Front monitor requires a camera mounted on realsense_2_link")
    model = {"robot_description": ParameterValue(xml, value_type=str)}
    bridge = "vrchat_ros2_bridge"
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[model]),
        Node(package=bridge, executable="velocity_control",
             parameters=[{"front_only": front}],
             remappings=[("cmd_vel", "monitored_cmd_vel")] if front else []),
        Node(package=bridge, executable="osc_bridge",
             remappings=[("diff_drive_controller/odom", "odom")],
             parameters=[{"osc_host": arg("osc_host"), "osc_port": int(arg("osc_port")),
                          "listen_host": arg("listen_host"), "listen_port": int(arg("listen_port")),
                          "compensate_yaw": ParameterValue(LaunchConfiguration("compensate_yaw"),
                                                           value_type=bool)}]),
        Node(package=bridge, executable="pose_publisher",
             parameters=[model, {"listen_host": arg("listen_host")}]),
    ]
    if front:
        config = Path(get_package_share_directory("vrchat_ros2_examples")) / "config/front_monitor.yaml"
        nodes.extend([
            Node(package="nav2_collision_monitor", executable="collision_monitor",
                 name="collision_monitor", parameters=[str(config)]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="monitor_manager",
                 parameters=[{"autostart": True, "node_names": ["collision_monitor"]}]),
        ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("front_monitor", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("compensate_yaw", default_value="true"),
        OpaqueFunction(function=setup),
    ])
