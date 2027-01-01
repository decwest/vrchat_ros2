"""Exercise the installed goto client with a rotated world and a loopback OSC peer."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
import rclpy

from vrchat_ros2_bridge.osc import PREFIX, messages, packet
from vrchat_ros2_bridge.simulation import Simulation
from vrchat_ros2_plugins.lifecycle import State

SIM = Path(get_package_prefix("vrchat_ros2_bridge")) / "lib/vrchat_ros2_bridge/sim"


def exercise(node, peer, output, mode, goal):
    route = Path("/tmp/patrol.csv")
    if goal is None:
        # The first leg advances in world Y, the second returns to the start.
        second = 16. if mode == "invalid" else 10.
        route.write_text(f"x,y,yaw\n10,-3.88,1.57\n{second},-4,1.57\n")
        args = [sys.executable, str(SIM), "patrol", "robot", str(route),
                "--laps", "2", "--namespace", "/lab"]
    else:
        args = [sys.executable, str(SIM), "goto", "robot", *map(str, goal), "--namespace", "/lab"]
    values = {}
    start = time.monotonic()
    initial = previous = node.control.pose
    moving = False
    cancelled = False
    reached_first = False
    last = 0
    with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as proc:
        try:
            while proc.poll() is None:
                if time.monotonic() - start > 55:
                    raise TimeoutError((mode, node.control.pose, node.session.issue(time.monotonic())))
                rclpy.spin_once(node, timeout_sec=.004)
                while True:
                    try:
                        data = peer.recv(2048)
                    except BlockingIOError:
                        break
                    for address, value in messages(data):
                        key = address[len(PREFIX):]
                        values[key] = value
                        if key in ("Lock", "OSC"):
                            peer.sendto(packet("External" if key == "OSC" else key, value),
                                        ("127.0.0.1", node.sock.getsockname()[1]))
                current = node.control.pose
                moving |= node.session.state == State.PLAYING
                assert math.dist(current[:2], previous[:2]) < .08, "unexpected pose jump"
                previous = current
                assert not node.session.placement_pending
                progressed = math.dist(current[:2], initial[:2]) > .06
                if mode == "pause":
                    reached_first |= current.x > .11
                    if reached_first and current.x < .07 and not cancelled:
                        node.session.pause(time.monotonic())
                        cancelled = True
                if mode in ("cancel", "interrupt") and progressed and not cancelled:
                    proc.send_signal(signal.SIGINT)
                    cancelled = True
                if not values.get("Lock") or (mode == "drop" and progressed):
                    continue
                if time.monotonic() - last < .03:
                    continue
                last = time.monotonic()
                msg = PoseStamped()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = "world"
                msg.pose.position.x = 10. + values["X"] * 5.
                msg.pose.position.y = -4. + values["Z"] * 5.
                msg.pose.position.z = -.17
                yaw = math.pi / 2 - math.pi * values["Yaw"]
                msg.pose.orientation.z = math.sin(yaw / 2)
                msg.pose.orientation.w = math.cos(yaw / 2)
                output.publish(msg)
        finally:
            if proc.poll() is None:
                proc.kill()
            log = proc.communicate()[0]
    print(mode, log, flush=True)
    assert node.session.state == State.PAUSED and not any(node.control.velocity)
    if mode == "patrol":
        assert moving and proc.returncode == 0
        assert log.count("Arrived") == 4 and "Lap 2/2, waypoint 2/2" in log
        assert math.dist(node.control.pose[:2], initial[:2]) <= .005
    elif mode == "pause":
        assert cancelled and proc.returncode and "waypoint 2/2" in log
        assert log.count("Arrived") == 1 and "Lap 2/2" not in log
    elif mode == "interrupt":
        assert cancelled and proc.returncode and "cancelled" in log
        assert "waypoint 2/2" not in log and "Arrived" not in log
    elif mode in ("outside", "invalid"):
        assert proc.returncode and not moving and "Outside" in log
    elif mode == "reach":
        assert moving and proc.returncode == 0 and "Arrived" in log
        x, y, yaw = node.control.pose
        assert math.hypot(10.-y-goal[0], -4.+x-goal[1]) <= .005
        assert abs(math.remainder(math.pi/2+yaw-goal[2], math.tau)) <= math.radians(.5)
    else:
        assert moving and proc.returncode and "Arrived" not in log
        assert math.dist(node.control.pose[:2], initial[:2]) < .25
        assert ("cancelled" if mode == "cancel" else "stale") in log


if __name__ == "__main__":
    drive = sys.argv[1]
    os.environ["ROS_DOMAIN_ID"] = "85"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("127.0.0.1", 0))
        peer.setblocking(False)
        rclpy.init(args=["--ros-args", "-r", "cmd_vel:=/demo/velocity",
                         "-p", "service_namespace:=/lab", "-p", "drive:=" + drive,
                         "-p", "require_pose:=true", "-p", "listen_port:=0",
                         "-p", f"osc_port:={peer.getsockname()[1]}"])
        node = Simulation()
        output = node.create_publisher(PoseStamped, "vrchat/pose", 1)
        try:
            exercise(node, peer, output, "outside", (16., -4., 0.))
            exercise(node, peer, output, "invalid", None)
            exercise(node, peer, output, "patrol", None)
            if drive == "omni":
                exercise(node, peer, output, "pause", None)
            exercise(node, peer, output, "reach", (9.85, -3.7, 2.3))
            if drive == "omni":
                exercise(node, peer, output, "cancel", (10., -3., 0.))
                exercise(node, peer, output, "drop", (10., -3., 0.))
            if drive == "differential":
                exercise(node, peer, output, "interrupt", None)
            print("PASS", drive)
        finally:
            node.close()
            rclpy.try_shutdown()
