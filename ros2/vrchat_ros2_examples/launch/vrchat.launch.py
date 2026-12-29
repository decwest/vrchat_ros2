"""Launch a managed Hybrid session. A Windows host owns sensor capture and the VRChat UI."""
import json
import os
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, Shutdown)
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from vrchat_ros2_plugins.lifecycle import service_prefix
from vrchat_ros2_plugins.profile import read_profile
from vrchat_ros2_plugins.viewer import configuration


def rviz_environment():
    # On Lyrical a DDS worker can still be running as RViz unloads plugins.
    # Keep the distribution's Fast DDS RMW loaded for this process only.
    library = Path("/opt/ros/lyrical/lib/librmw_fastrtps_cpp.so")
    if (sys.platform != "linux" or os.getenv("ROS_DISTRO") != "lyrical"
            or os.getenv("LD_PRELOAD") or not library.is_file()):
        return {}
    from rclpy.utilities import get_rmw_implementation_identifier
    if get_rmw_implementation_identifier() != "rmw_fastrtps_cpp":
        return {}
    return {"LD_PRELOAD": str(library)}


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory("vrchat_ros2_examples"))
    path = Path(arg("model_file")).expanduser().resolve(strict=True)
    profile = read_profile(ET.parse(path).getroot())
    prefix = service_prefix(arg("service_namespace"))
    pose_port = int(arg("pose_port"))
    actions = [LogInfo(msg=f"Hybrid {profile.drive}, cmd={profile.command}, "
                           f"workspace=+/-{profile.workspace_extent:g} m, services={prefix}, PAUSED")]
    if profile.pose:
        if sys.platform == "win32":
            actions.append(ExecuteProcess(
                cmd=[sys.executable, "-u", str(share / "tools/shader_stream.py"),
                     "--urdf", str(path), "--publish", str(pose_port),
                     *([] if profile.desktop_pose else ["--spout", arg("spout")])],
                output="screen", on_exit=[Shutdown(reason="Sensor reader exited")]))
        else:
            actions.append(LogInfo(msg=f"Expecting Windows shader stream on UDP {pose_port}"))
    # Force the managed path even when a parent launch file declares managed=false.
    args = {key: arg(key) for key in ("osc_host", "osc_port", "listen_host", "listen_port", "pose_port")}
    args.update(model_file=str(path), service_namespace=prefix.rstrip("/"), managed="true")
    args["depth_scan_height"] = arg("depth_scan_height")
    panel = arg("rviz_panel") == "true"
    if panel or arg("rviz") == "true":
        get_package_share_directory("rviz2")
        if panel:
            get_package_share_directory("q_simulation_interfaces")
            actions.append(LogInfo(msg=f"Verify all panel services use {prefix} before control"))
        args["resolve_visuals"] = "true"
        # JSON is a YAML subset. Keep user-supplied topics as data.
        with tempfile.NamedTemporaryFile(mode="w", suffix=".rviz", delete=False) as file:
            json.dump(configuration(profile, panel, prefix.rstrip("/")), file)
        config = Path(file.name)

        def cleanup(context):
            config.unlink(missing_ok=True)

        actions.extend([
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            Node(package="rviz2", executable="rviz2", arguments=["-d", str(config)],
                 additional_env=rviz_environment(), output="screen"),
        ])
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/robot.launch.py")), launch_arguments=args.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file", description="Prepared Hybrid URDF used for Unity"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz_panel", default_value="false", choices=["true", "false"],
                              description="Open RViz with the optional simulation interfaces panel"),
        DeclareLaunchArgument("service_namespace", default_value="/vrchat"),
        DeclareLaunchArgument("depth_scan_height", default_value="",
                              description="Empty inherits URDF, center uses central rows, or min,max metres above base_footprint"),
        DeclareLaunchArgument("spout", default_value="VRCSender1", description="Native Windows sender"),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("pose_port", default_value="9010"),
        OpaqueFunction(function=setup),
    ])
