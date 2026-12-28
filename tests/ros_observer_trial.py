"""Run the interactive observer trial against a loopback Split avatar (no VRChat)."""
import csv
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from vrchat_ros2_bridge.osc import PREFIX, messages, packet
from vrchat_ros2_bridge.simulation import Simulation
from vrchat_ros2_plugins.lifecycle import State


def exercise(node, peer, folder, route, drop=False):
    path = folder / (route + ("-drop" if drop else "") + ".csv")
    cmd = [sys.executable, "tools/observer_trial.py", route, "--output", str(path)]
    if route == "long":
        cmd.extend(["--distance", "10"])
    values = {}
    output = node.create_publisher(PoseStamped, "vrchat/pose", 1)
    start = time.monotonic()
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, text=True) as proc:
        try:
            back = "back\n" if route == "long" else ""
            proc.stdin.write("go\nok\n" + back + "go\nunknown\n")
            proc.stdin.flush()
            while proc.poll() is None:
                assert time.monotonic() - start < 55, "trial timed out"
                rclpy.spin_once(node, timeout_sec=.004)
                while True:
                    try:
                        data = peer.recv(2048)
                    except BlockingIOError:
                        break
                    for addr, value in messages(data):
                        key = addr[len(PREFIX):]
                        values[key] = value
                        if key in ("OSC", "Lock"):
                            reply = packet("External" if key == "OSC" else key, value)
                            peer.sendto(reply, ("127.0.0.1", node.sock.getsockname()[1]))
                if not values.get("Lock"):
                    continue
                x = 100 * (values["Z"] + values["ZFine"] / 254)
                if drop and x > .3:
                    continue
                msg = PoseStamped()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = "vrchat_world"
                msg.pose.position.x = 10. + x
                msg.pose.orientation.w = 1.
                output.publish(msg)
        finally:
            if proc.poll() is None:
                proc.kill()
            node.destroy_publisher(output)
    with path.open() as f:
        rows = list(csv.DictReader(f))
    assert node.session.state == State.PAUSED
    assert not any(node.control.velocity)
    if drop:
        assert proc.returncode and .3 < node.control.pose.x < 1.0, node.control.pose
        assert rows[-1]["event"] == "abort"
    else:
        assert proc.returncode == 0
        if route == "long":
            assert any(r["event"] == "turnaround" for r in rows)
        assert [r["observer"] for r in rows if r["event"] == "observer"] == ["ok", "unknown"]
        assert abs(float(rows[-1]["shader_x_m"])) < .01
    print("PASS", route, "pose loss" if drop else "round trip")


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = "89"
    with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("127.0.0.1", 0))
        peer.setblocking(False)
        args = ["--ros-args"]
        for setting in ("workspace_extent:=100.0", "split_position:=true", "require_pose:=true",
                        "listen_port:=0", "osc_host:=127.0.0.1", f"osc_port:={peer.getsockname()[1]}"):
            args.extend(["-p", setting])
        rclpy.init(args=args)
        node = Simulation()
        try:
            exercise(node, peer, Path(folder), "short")
            exercise(node, peer, Path(folder), "long")
            exercise(node, peer, Path(folder), "long", drop=True)
        finally:
            node.close()
            rclpy.try_shutdown()
