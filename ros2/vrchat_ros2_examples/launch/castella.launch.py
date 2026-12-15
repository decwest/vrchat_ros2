"""Run the prepared Castella model without Gazebo or wheel joints."""
from pathlib import Path
import xml.etree.ElementTree as ET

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
        raise ValueError("Use the output of prepare_castella.py")
    camera_from_urdf(xml)
    model = {"robot_description": ParameterValue(xml, value_type=str)}
    bridge = "vrchat_ros2_bridge"
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[model]),
        Node(package=bridge, executable="velocity_control"),
        Node(package=bridge, executable="osc_bridge",
             remappings=[("diff_drive_controller/odom", "odom")],
             parameters=[{"osc_host": arg("osc_host"), "osc_port": int(arg("osc_port")),
                          "listen_host": arg("listen_host"), "listen_port": int(arg("listen_port")),
                          "compensate_yaw": ParameterValue(LaunchConfiguration("compensate_yaw"),
                                                           value_type=bool)}]),
        Node(package=bridge, executable="pose_publisher",
             parameters=[model, {"listen_host": arg("listen_host")}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file"),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("compensate_yaw", default_value="true"),
        OpaqueFunction(function=setup),
    ])
