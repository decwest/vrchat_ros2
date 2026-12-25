"""Exercise real ROS services against an in-process Hybrid OSC and Spout peer."""
import argparse
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import LaserScan
from simulation_interfaces.msg import Result, SimulatorFeatures
from simulation_interfaces.srv import (
    GetSimulationState, GetSimulatorFeatures, ResetSimulation, SetSimulationState)

from test_profile import castella
from vrchat_ros2_bridge.osc import messages, packet, PREFIX
from vrchat_ros2_plugins.observation import packets, RGB_BYTES, DEPTH_BYTES
from vrchat_ros2_plugins.pose import Observation, Pose
from vrchat_ros2_plugins.profile import configure

WORKSPACE = 100.0


def exercise(sock, viewer=None):
    n = rclpy.create_node("lifecycle_test")
    cmd = n.create_publisher(TwistStamped, "/demo/cmd_vel", 1)
    odom, reports = [], []
    depth_scans = []
    lasers = []
    n.create_subscription(LaserScan, "/right/scan", lasers.append, 1)
    n.create_subscription(LaserScan, "/front/depth/scan", depth_scans.append, 1)
    n.create_subscription(Odometry, "/demo/odom", lambda m: odom.append(m.pose.pose.position.x), 1)
    n.create_subscription(DiagnosticArray, "/diagnostics", lambda m: reports.extend(m.status), 1)
    state = n.create_client(GetSimulationState, "/vrchat/get_simulation_state")
    change = n.create_client(SetSimulationState, "/vrchat/set_simulation_state")
    reset = n.create_client(ResetSimulation, "/vrchat/reset_simulation")
    features = n.create_client(GetSimulatorFeatures, "/vrchat/get_simulator_features")
    enabled = frozen = False
    stream = True
    values = {}
    tick = 0
    depth = struct.pack("<f", 2.) * DEPTH_BYTES  # 160 x 120 float32 pixels
    rgb = bytes(4 * RGB_BYTES)

    def echo(key, value):
        sock.sendto(packet(key, value), ("127.0.0.1", 19001))

    def pump():
        nonlocal tick
        while True:
            try:
                data = sock.recv(1024)
            except BlockingIOError:
                break
            for address, value in messages(data):
                key = address[len(PREFIX):]
                values[key] = value
                if enabled and key in ("OSC", "Lock"):
                    echo("External" if key == "OSC" else key, value)
        if enabled and values.get("Lock") and stream:
            tick += 1
            x = 0. if frozen else values["Z"] * WORKSPACE
            sample = Observation(tick, Pose(10. + x, 3., 0.), .1)
            for data in packets(sample, rgb, depth):
                sock.sendto(data, ("127.0.0.1", 19010))
        for _ in range(4):
            rclpy.spin_once(n, timeout_sec=.003)
        time.sleep(.015)

    def until(test, seconds=5):
        end = time.monotonic() + seconds
        while not test():
            if time.monotonic() > end:
                raise TimeoutError((values, odom[-2:], reports[-1:]))
            pump()

    def call(client, req, expected=Result.RESULT_OK):
        future = client.call_async(req)
        until(future.done)
        r = future.result()
        if hasattr(r, "result"):
            assert r.result.result == expected, r
        return r

    def set_state(target, expected=Result.RESULT_OK):
        req = SetSimulationState.Request()
        req.state.state = target
        call(change, req, expected)

    def get():
        return call(state, GetSimulationState.Request()).state.state

    def drive(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = TwistStamped()
            msg.header.stamp = n.get_clock().now().to_msg()
            msg.twist.linear.x = .45
            cmd.publish(msg)
            pump()

    def ready():
        return reports and any(v.key == "ready" and v.value == "True" for v in reports[-1].values)

    until(lambda: all(c.service_is_ready() for c in (state, change, reset, features))
          and odom and cmd.get_subscription_count() and values.get("OSC"), 30)
    if viewer:
        for topic in ("/front/points", "/front/depth/scan", "/right/scan"):
            until(lambda: any(info.node_name == "rviz" for info in
                              n.get_subscriptions_info_by_topic(topic)), 30)
        if viewer == "rviz_panel":
            expected = {c.srv_name for c in (state, change, reset, features)}
            until(lambda: expected.issubset({
                name for name, _ in n.get_client_names_and_types_by_node("rviz", "/")}), 20)
    assert get() == 2
    assert not any(name.startswith("/gzserver/") for name, _ in n.get_service_names_and_types())
    f = call(features, GetSimulatorFeatures.Request()).features.features
    assert SimulatorFeatures.SIMULATION_RESET_STATE in f
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    drive(.25)
    assert odom[-1] == 0
    enabled = True
    stream = False
    until(lambda: values.get("Lock"))
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    stream = True
    until(ready)
    until(lambda: bool(depth_scans))
    scan = depth_scans[-1]
    assert scan.header.frame_id == "vrchat_depth_scan"
    assert 1.99 < scan.ranges[len(scan.ranges)//2] < 2.01

    def scan_status():
        return {v.key: v.value for v in reports[-1].values}

    assert scan_status()["scan_state"] == "waiting"
    assert float(scan_status()["workspace_extent_m"]) == WORKSPACE
    assert scan_status()["workspace_limited"] == "False"
    assert float(scan_status()["scan_ttl_s"]) == .35
    echo("R09_Ratio", .5)
    until(lambda: bool(lasers))
    assert (lasers[-1].range_min, lasers[-1].range_max, lasers[-1].ranges[9]) == (.125, 3., 2.5)
    until(lambda: scan_status()["scan_state"] == "stale")
    assert scan_status()["scan_unknown"] == "19" and ready()
    set_state(1)
    drive(.55)
    set_state(2)
    drive(.2)
    held = odom[-1]
    assert held > .1 and values["Lock"]
    drive(.3)
    assert odom[-1] == held
    set_state(1)
    for _ in range(10):
        pump()
    assert odom[-1] == held
    stream = False
    until(lambda: reports[-1].message == "missing Spout pose")
    assert get() == 2
    stream = True
    until(ready)
    assert get() == 2
    call(reset, ResetSimulation.Request(scope=1), Result.RESULT_FEATURE_UNSUPPORTED)
    call(reset, ResetSimulation.Request())
    until(lambda: odom[-1] == 0. and values["Z"] == 0.)
    reports.clear()
    until(ready)
    frozen = True
    set_state(1)
    drive(1.5)
    assert get() == 2 and .15 < odom[-1] < .63, odom[-1]
    assert any("differs" in d.message for d in reports)
    set_state(0)
    until(lambda: not values["Lock"] and not values["OSC"] and odom[-1] == 0.)
    assert get() == 0
    set_state(2)
    reports.clear()
    until(ready)
    set_state(1)
    echo("External", False)
    until(lambda: not values["Lock"])
    assert get() == 0
    set_state(2)
    reports.clear()
    until(ready)
    set_state(1)
    sock.sendto(b"/avatar/change\0\0,T\0\0", ("127.0.0.1", 19001))
    until(lambda: not values["Lock"])
    assert get() == 0
    print("PASS: prepare, play, pause, reset, tracking, Spout loss, stop and re-arm")
    n.destroy_node()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", choices=("rviz", "rviz_panel"),
                        help="Optional GUI regression test, requires a display")
    viewer = parser.parse_args().viewer
    os.environ["ROS_DOMAIN_ID"] = "88"
    with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        path = Path(folder) / "demo.urdf"
        robot = castella()
        robot.append(ET.fromstring("""<vrchat_sensors lidar="right" rgbd="front" scan_ttl="0.35">
            <depth_scan min_height="0.20" max_height="0.40"/></vrchat_sensors>"""))
        robot.find("gazebo/sensor[@name='right']").append(ET.fromstring(
            "<lidar><range><min>0.125</min><max>3</max></range></lidar>"))
        configure(robot, "Demo", extent=WORKSPACE)
        ET.ElementTree(robot).write(path)
        sock.bind(("127.0.0.1", 19000))
        sock.setblocking(False)
        rclpy.init()
        launch = ["ros2", "launch", "vrchat_ros2_examples", "vrchat.launch.py",
                  "model_file:=" + str(path), "osc_port:=19000",
                  "listen_port:=19001", "pose_port:=19010"]
        if viewer:
            launch.append(viewer + ":=true")
        with tempfile.TemporaryFile(mode="w+", encoding="utf-8") as log:
            proc = subprocess.Popen(launch, stdout=log if viewer else None, stderr=subprocess.STDOUT)
            try:
                exercise(sock, viewer)
            finally:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=20)
                rclpy.try_shutdown()
                if viewer:
                    log.seek(0)
                    output = log.read()
                    print(output)
            if viewer:
                # ros2 launch may return zero even if a non-required RViz process crashed.
                assert any("[rviz2-" in line and "process has finished cleanly" in line
                           for line in output.splitlines()), "RViz did not exit cleanly"
                print("PASS: RViz subscriptions and shutdown", viewer)
