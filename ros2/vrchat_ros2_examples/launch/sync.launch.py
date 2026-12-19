"""Sensor-free mesh robot session. Keep running between observer trials."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("drive", default_value="omni", choices=["omni", "differential"]),
        Node(package="vrchat_ros2_bridge", executable="velocity_control",
             parameters=[{"drive": LaunchConfiguration("drive")}]),
        Node(package="vrchat_ros2_bridge", executable="osc_bridge",
             remappings=[("diff_drive_controller/odom", "odom")],
             parameters=[{"osc_host": LaunchConfiguration("osc_host"),
                          "osc_port": ParameterValue(LaunchConfiguration("osc_port"), value_type=int),
                          "listen_host": "0.0.0.0", "listen_port": 0, "compensate_yaw": True}]),
    ])
