"""Start one Windows + Docker Desktop session. Ctrl+C releases the robot."""
import argparse
from pathlib import Path
import signal
import socket
import subprocess
import sys
import xml.etree.ElementTree as ET

from scan_relay import relay

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS.parent / "ros2/vrchat_ros2_plugins"))
from vrchat_ros2_plugins.lifecycle import service_prefix
from vrchat_ros2_plugins.profile import read_profile
from vrchat_ros2_plugins.model import scan_height


def commands(model, profile, image, name, namespace, spout, *, rviz=False, panel=False,
             depth_scan_height=None):
    """Use a fixed in-container path and pass all user values as individual arguments."""
    if depth_scan_height is not None:
        height = "center" if depth_scan_height == "center" else ",".join(map(str, depth_scan_height))
        if height != "center":
            scan_height(height, profile.camera)
    if not image or image.startswith("-"):
        raise ValueError("Specify a local Docker image")
    flags = ["--init", "--stop-signal", "SIGINT", "--name", name,
             "-p", "127.0.0.1:19001:9001/udp"]
    docker = ["docker"]
    target = "/model.urdf"
    if rviz or panel:
        if model.parent.name != "urdf":
            raise ValueError("RViz expects a prepared PACKAGE/urdf/FILE.urdf")
        package = model.parent.parent
        if not package.name or package == package.parent:
            raise ValueError("Expected a prepared package directory")
        source = package.as_posix()
        if sys.platform == "win32":
            docker = ["wsl.exe", "--exec", "docker"]
            source = subprocess.check_output(
                ["wsl.exe", "--exec", "wslpath", "-a", source], text=True).strip()
        dest = "/models/" + package.name
        target = dest + "/urdf/" + model.name
        flags.extend(["-v", f"{source}:{dest}:ro", "-e", "DISPLAY=:0",
                      "-e", "LIBGL_ALWAYS_SOFTWARE=1",
                      "--mount", "type=bind,source=/mnt/wslg/.X11-unix,target=/tmp/.X11-unix,readonly"])
    else:
        flags.extend(["-v", f"{model}:{target}:ro"])
    reader = None
    if profile.pose:
        if not profile.desktop_pose and not spout.strip():
            raise ValueError("Select a Spout sender")
        flags.extend(["-p", "127.0.0.1:9010:9010/udp"])
        reader = [sys.executable, "-u", str(TOOLS / "shader_stream.py"), "--urdf", str(model),
                  "--publish", "9010"]
        if not profile.desktop_pose:
            reader.extend(["--spout", spout])
    launch = ["ros2", "launch", "vrchat_ros2_examples", "vrchat.launch.py",
              "model_file:=" + target, "osc_host:=host.docker.internal", "listen_host:=0.0.0.0",
              "service_namespace:=" + service_prefix(namespace).rstrip("/")]
    if depth_scan_height is not None:
        launch.append("depth_scan_height:=" + height)
    if rviz or panel:
        launch.append("rviz_panel:=true" if panel else "rviz:=true")
    create = [*docker, "create", "--pull=never", *flags, image, "bash", "-c",
              'source /ws/install/setup.bash && exec "$@"', "bringup", *launch]
    return create, reader


def run(args):
    model = args.model.resolve(strict=True)
    profile = read_profile(ET.parse(model).getroot())
    image = args.image or ("vrchat-ros2:panel" if args.rviz_panel else
                           "vrchat-ros2:rviz" if args.rviz else "vrchat-ros2:desktop")
    create, reader = commands(model, profile, image, args.name, args.namespace, args.spout,
                              rviz=args.rviz, panel=args.rviz_panel,
                              depth_scan_height=args.depth_scan_height)
    sender = args.spout if reader and not profile.desktop_pose else "off"
    print(f"{model.name} ({profile.drive}), OSC relay 9001 -> 19001, "
          f"workspace +/-{profile.workspace_extent:g} m per axis, "
          f"position sync: {'split' if profile.split_position else 'single'}, Spout: {sender}", flush=True)
    if profile.desktop_pose:
        print("Pose: VRChat desktop, 64x16 at (8, 8). Keep the top left visible.", flush=True)
    if args.dry_run:
        if profile.laser:
            print(f"{profile.scan}: {profile.scan_min}..{profile.scan_max} m, TTL {profile.scan_ttl} s")
            print(f"LiDAR targets (avatar build): {profile.lidar_targets}")
        if profile.camera:
            height = args.depth_scan_height or profile.depth_scan_height or "center"
            print(f"{profile.camera}/depth/scan: {height}")
            print(f"RGB-D targets (avatar build): {profile.rgbd_targets}")
        for cmd in (reader, create):
            if cmd:
                print(subprocess.list2cmdline(cmd))
        return 0
    if reader and sys.platform != "win32":
        raise RuntimeError("Run bringup.py in Windows Python for sensor capture")
    if profile.desktop_pose:
        import mss
    elif reader:
        import SpoutGL
        if profile.camera:
            import numpy
        with SpoutGL.SpoutReceiver() as receiver:
            if args.spout not in receiver.getSenderList():
                print(f"Waiting for {args.spout}. Enable Spout Stream in VRChat.", flush=True)

    # Bind before requesting control. A second session must never steal the first one's container.
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, socket.socket(
            socket.AF_INET, socket.SOCK_DGRAM) as tx:
        try:
            rx.bind(("127.0.0.1", 9001))
        except OSError as exc:
            raise RuntimeError("OSC port 9001 is busy. Check Pilot or another relay.") from exc
        cid = subprocess.check_output(create, text=True).strip()
        if len(cid) != 64 or not all(c in "0123456789abcdef" for c in cid):
            raise RuntimeError("Docker did not return a container ID")
        group = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        sensor = container = None
        try:
            if reader:
                sensor = subprocess.Popen(reader, creationflags=group)
            container = subprocess.Popen(["docker", "start", "-a", cid], creationflags=group)

            def running():
                if sensor and sensor.poll() is not None:
                    raise RuntimeError("Sensor reader exited. Stopping simulation.")
                return container.poll() is None

            print(f"Container {args.name}. Wait for PAUSED and ready before play.", flush=True)
            print(f"docker exec {args.name} bash -c 'source install/setup.bash && "
                  f"ros2 run vrchat_ros2_bridge sim status --namespace {service_prefix(args.namespace)[:-1]}'",
                  flush=True)
            relay(rx, tx, True, running)
            return container.returncode
        finally:
            # Give ROS launch time to release the anchor before tearing down the host side.
            try:
                if container and container.poll() is None:
                    subprocess.run(["docker", "stop", "-t", "12", cid], timeout=20,
                                   stdout=subprocess.DEVNULL, check=False)
                    container.wait(timeout=5)
            finally:
                if sensor and sensor.poll() is None:
                    sensor.terminate()
                    sensor.wait(timeout=5)
                subprocess.run(["docker", "rm", cid], stdout=subprocess.DEVNULL,
                               timeout=10, check=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path, help="Prepared Hybrid URDF used in Unity")
    parser.add_argument("--image", help="Override the desktop, rviz or panel image")
    parser.add_argument("--rviz", action="store_true", help="Show the prepared robot through WSLg")
    parser.add_argument("--rviz-panel", action="store_true", help="Also load the experimental control panel")
    parser.add_argument("--name", default="vrchat-ros2")
    parser.add_argument("--namespace", default="/vrchat")
    depth = parser.add_mutually_exclusive_group()
    depth.add_argument("--depth-scan-center", dest="depth_scan_height", action="store_const",
                       const="center", help="Override the URDF height band with the center rows")
    depth.add_argument("--depth-scan-height", type=float, nargs=2, metavar=("MIN", "MAX"),
                        help="Select RGB-D points by height above base_footprint in metres")
    parser.add_argument("--spout", default="VRCSender1")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        return run(args)
    except KeyboardInterrupt:
        return 0
    except (ImportError, RuntimeError, ValueError, ET.ParseError, OSError, subprocess.SubprocessError) as exc:
        parser.exit(1, f"Bringup failed: {exc}\n")


if __name__ == "__main__":
    sys.exit(main())
