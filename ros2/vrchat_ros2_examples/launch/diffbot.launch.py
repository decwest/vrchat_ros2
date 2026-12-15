import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    bridge_args = {
        "osc_host": ("127.0.0.1", str),
        "osc_port": ("9000", int),
        "listen_host": ("127.0.0.1", str),
        "listen_port": ("9001", int),
        "scan_ttl": ("0.25", float),
        "compensate_yaw": ("false", bool),
    }
    actions = [DeclareLaunchArgument(name, default_value=default)
               for name, (default, _) in bridge_args.items()]
    actions.extend([
        DeclareLaunchArgument("model_file", default_value="", description="Expanded diffbot URDF"),
        DeclareLaunchArgument("observations", default_value="false", description="Start calibrated PosePublisher"),
        OpaqueFunction(function=setup, args=[bridge_args]),
    ])
    return LaunchDescription(actions)


def setup(context, bridge_args):
    path = LaunchConfiguration("model_file").perform(context)
    share = Path(get_package_share_directory("vrchat_ros2_examples"))
    config = str(share / "config/controllers.yaml")
    if path:
        model = Path(path).read_text(encoding="utf-8")
    else:
        model = xacro.process_file(str(share / "urdf/diffbot.urdf.xacro"),
                                   mappings={"backend": "vrchat"}).toxml()
    humble = os.environ.get("ROS_DISTRO") == "humble"
    model = ParameterValue(model, value_type=str)
    actions = [
        Node(package="vrchat_ros2_bridge", executable="pose_publisher", output="screen",
             condition=IfCondition(LaunchConfiguration("observations")),
             parameters=[{"robot_description": model,
                          "listen_host": ParameterValue(LaunchConfiguration("listen_host"), value_type=str)}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": model}]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[config], output="screen",
             remappings=[("~/robot_description", "/robot_description"),
                         ("/diff_drive_controller/cmd_vel", "/cmd_vel")] if humble else []),
        Node(package="vrchat_ros2_bridge", executable="osc_bridge", output="screen",
             parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                          for name, (_, kind) in bridge_args.items()}]),
    ]
    for controller in ("joint_state_broadcaster", "diff_drive_controller"):
        args = [controller]
        if not humble:
            args.extend(["--param-file", config])
            if controller == "diff_drive_controller":
                args.extend(["--controller-ros-args", "-r ~/cmd_vel:=/cmd_vel"])
        actions.append(Node(package="controller_manager", executable="spawner",
                            arguments=args, output="screen"))
    return actions
