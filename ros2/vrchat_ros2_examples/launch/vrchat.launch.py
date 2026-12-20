"""Launch a managed Hybrid session. A Windows host owns Spout and the VRChat UI."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from vrchat_ros2_plugins.lifecycle import service_prefix
from vrchat_ros2_plugins.profile import read_profile


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory("vrchat_ros2_examples"))
    path = Path(arg("model_file")).expanduser().resolve(strict=True)
    profile = read_profile(ET.parse(path).getroot())
    prefix = service_prefix(arg("service_namespace"))
    pose_port = int(arg("pose_port"))
    actions = [LogInfo(msg=f"Hybrid {profile.drive}, cmd={profile.command}, services={prefix}, PAUSED")]
    if profile.pose:
        if sys.platform == "win32":
            actions.append(ExecuteProcess(
                cmd=[sys.executable, "-u", str(share / "tools/shader_stream.py"),
                     "--urdf", str(path), "--spout", arg("spout"), "--publish", str(pose_port)],
                output="screen", on_exit=[Shutdown(reason="Spout reader exited")]))
        else:
            actions.append(LogInfo(msg=f"Expecting Windows shader stream on UDP {pose_port}"))
    # Force the managed path even when a parent launch file declares managed=false.
    args = {key: arg(key) for key in ("osc_host", "osc_port", "listen_host", "listen_port", "pose_port")}
    args.update(model_file=str(path), service_namespace=prefix.rstrip("/"), managed="true")
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/robot.launch.py")), launch_arguments=args.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model_file", description="Prepared Hybrid URDF used for Unity"),
        DeclareLaunchArgument("service_namespace", default_value="/vrchat"),
        DeclareLaunchArgument("spout", default_value="VRCSender1", description="Native Windows sender"),
        DeclareLaunchArgument("osc_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("osc_port", default_value="9000"),
        DeclareLaunchArgument("listen_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("listen_port", default_value="9001"),
        DeclareLaunchArgument("pose_port", default_value="9010"),
        OpaqueFunction(function=setup),
    ])
