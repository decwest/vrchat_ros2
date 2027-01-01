"""Exercise real ROS services against an in-process Hybrid OSC and Spout peer."""
import argparse
import math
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
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from simulation_interfaces.msg import EntityCategory, Result, SimulatorFeatures
from simulation_interfaces.srv import (
    GetEntities, GetEntitiesStates, GetEntityInfo, GetEntityState,
    GetSimulationState, GetSimulatorFeatures, ResetSimulation, SetEntityState, SetSimulationState)

from test_profile import castella
from vrchat_ros2_bridge.simulation import Simulation
from vrchat_ros2_bridge.osc import messages, packet, PREFIX
from vrchat_ros2_plugins.observation import packets, RGB_BYTES, DEPTH_BYTES
from vrchat_ros2_plugins.pose import Observation, Pose
from vrchat_ros2_plugins.profile import configure

WORKSPACE = 100.0


def check_entity_modes():
    # No timer is spun here. Only the launch test below sends loopback OSC.
    node = Simulation()
    try:
        entity = node.entity
        assert SimulatorFeatures.ENTITY_STATE_GETTING not in entity.features()
        assert SimulatorFeatures.ENTITY_STATE_SETTING not in entity.features()
        unsupported = entity.set_state(SetEntityState.Request(entity="robot"), SetEntityState.Response())
        assert unsupported.result.result == Result.RESULT_FEATURE_UNSUPPORTED
        reply = entity.state(GetEntityState.Request(entity="robot"), GetEntityState.Response())
        assert reply.result.result == Result.RESULT_FEATURE_UNSUPPORTED
        for i, angle in enumerate((179, -179, -177)):
            msg = PoseStamped()
            msg.pose.position.x = float(i * i)
            msg.pose.orientation.z = math.sin(math.radians(angle) / 2)
            msg.pose.orientation.w = math.cos(math.radians(angle) / 2)
            entity.update(msg, (i + 1) * 100_000_000)
        assert math.isclose(entity.latest.twist.angular.z, math.radians(20))
        assert math.isclose(entity.latest.acceleration.linear.x, 200.)
        entity.update(msg, 3_000_000_000)
        assert entity.latest.twist.linear.x == entity.latest.twist.angular.z == 0.
        assert entity.latest.acceleration.linear.x == 0.
    finally:
        node.close()


def check_release_boundary():
    # Replay the gap between the last TF and a final camera frame, without
    # sleeping or relying on service scheduling to reproduce the race.
    node = Simulation()
    try:
        node.session.pose_required = True
        node.session.external = True
        node.session.lock_at = time.monotonic()
        last_tf = node.get_clock().now().nanoseconds - 10_000_000
        node.since = last_tf - 100_000_000

        def frame(ns):
            msg = PoseStamped()
            msg.header.frame_id = "world"
            msg.header.stamp = rclpy.time.Time(nanoseconds=ns).to_msg()
            msg.pose.orientation.w = 1.
            return msg

        first = frame(last_tf - 15_000_000)
        node.observe(first)
        odom = Odometry()
        odom.header.stamp = frame(last_tf).header.stamp
        node.publish_world(odom, time.monotonic())
        node.observe(frame(last_tf + 311_052))
        assert node.pending_pose is not None
        req = GetEntityState.Request(entity="robot")
        reply = node.entity.state(req, GetEntityState.Response())
        assert reply.result.result == Result.RESULT_OK
        assert reply.state.header.stamp == first.header.stamp
        node.release(time.monotonic())
        assert node.pending_pose is None
        assert node.entity.state(req, GetEntityState.Response()).result.result == Result.RESULT_INCORRECT_STATE
    finally:
        node.close()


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
    listing = n.create_client(GetEntities, "/vrchat/get_entities")
    batch = n.create_client(GetEntitiesStates, "/vrchat/get_entities_states")
    info = n.create_client(GetEntityInfo, "/vrchat/get_entity_info")
    single = n.create_client(GetEntityState, "/vrchat/get_entity_state")
    setter = n.create_client(SetEntityState, "/vrchat/set_entity_state")
    query = GetEntityState.Request(entity="demo")
    goal = SetEntityState.Request(entity="demo")
    if hasattr(goal, "set_pose"):
        goal.set_pose = True
    goal.state.header.frame_id = "world"
    goal.state.pose.position.x = 10.5
    goal.state.pose.position.y = 4.
    goal.state.pose.position.z = .1
    goal.state.pose.orientation.w = 1.
    buffer = Buffer()
    listener = TransformListener(buffer, n)
    origin = 10.
    delayed = None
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
            if delayed is not None:
                x = delayed
            # Anchor heading is +90 degrees. Use multiples of 45 degrees so
            # the avatar yaw compensation leaves the selected angle unchanged.
            y = -values["X"] * WORKSPACE
            yaw = math.pi / 2 - values["Yaw"] * math.pi
            sample = Observation(tick, Pose(origin - y, 3. + x, yaw), .1)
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

    until(lambda: all(c.service_is_ready() for c in (state, change, reset, features, listing, batch, info, single, setter))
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
    assert SimulatorFeatures.ENTITY_STATE_GETTING in f
    assert SimulatorFeatures.ENTITY_STATE_SETTING in f
    call(setter, goal, Result.RESULT_INCORRECT_STATE)
    assert call(listing, GetEntities.Request()).entities == ["demo"]
    names = GetEntities.Request()
    names.filters.filter = "de.*"
    assert call(listing, names).entities == ["demo"]
    names.filters.filter = "["
    call(listing, names, Result.RESULT_OPERATION_FAILED)
    names.filters.filter = ""
    names.filters.categories = [EntityCategory(category=EntityCategory.CATEGORY_HUMAN)]
    assert not call(listing, names).entities
    names.filters.tags.tags = ["unsupported"]
    call(listing, names, Result.RESULT_FEATURE_UNSUPPORTED)
    robot = call(info, GetEntityInfo.Request(entity="demo")).info
    assert robot.category.category == EntityCategory.CATEGORY_ROBOT
    call(single, GetEntityState.Request(entity="missing"), Result.RESULT_NOT_FOUND)
    call(single, query, Result.RESULT_INCORRECT_STATE)
    assert not buffer.can_transform("world", "odom", rclpy.time.Time())
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    drive(.25)
    assert odom[-1] == 0
    enabled = True
    stream = False
    until(lambda: values.get("Lock"))
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    stream = True
    until(ready)
    def world(frame):
        return buffer.lookup_transform("world", frame, rclpy.time.Time()).transform

    until(lambda: buffer.can_transform("world", "base_footprint", rclpy.time.Time()))
    assert abs(world("odom").translation.z - .1) < 1e-6
    assert abs(world("odom").rotation.z - math.sqrt(.5)) < 1e-6
    result = call(batch, GetEntitiesStates.Request())
    assert result.entities == ["demo"] and len(result.states) == 1
    assert result.states[0].header.frame_id == "world"
    assert result.states[0].header.stamp.sec > 0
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
    call(setter, goal, Result.RESULT_INCORRECT_STATE)
    drive(.55)
    set_state(2)
    drive(.2)
    held = odom[-1]
    assert held > .1 and values["Lock"]
    drive(.3)
    assert odom[-1] == held
    measured = call(single, query).state
    assert measured.header.frame_id == "world"
    assert abs(measured.pose.position.y - (3 + held)) < 1e-5
    assert abs(world("base_footprint").translation.y - measured.pose.position.y) < 1e-5
    assert abs(world("base_footprint").translation.x - origin) < 1e-5
    assert abs(world("odom").translation.y - 3.) < 1e-5
    set_state(1)
    for _ in range(10):
        pump()
    assert odom[-1] == held
    stream = False
    until(lambda: reports[-1].message == "missing world pose")
    assert get() == 2
    call(single, query, Result.RESULT_INCORRECT_STATE)
    call(batch, GetEntitiesStates.Request(), Result.RESULT_INCORRECT_STATE)
    stream = True
    until(ready)
    assert get() == 2
    call(reset, ResetSimulation.Request(scope=1), Result.RESULT_FEATURE_UNSUPPORTED)
    # Newly stamped frames may still show the previous location after a reset.
    delayed = held
    call(reset, ResetSimulation.Request())
    until(lambda: odom[-1] == 0. and values["Z"] == 0.)
    until(lambda: reports[-1].message == "waiting for observed reset origin")
    call(single, query, Result.RESULT_INCORRECT_STATE)
    call(batch, GetEntitiesStates.Request(), Result.RESULT_INCORRECT_STATE)
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    delayed = None
    reports.clear()
    until(ready)
    home = call(single, query).state
    assert abs(home.pose.position.y - 3.) < 1e-5
    assert home.twist.linear.y == home.acceleration.linear.y == 0.
    assert abs(world("odom").translation.y - 3.) < 1e-5
    # Bad requests must leave the original state and anchor intact.
    goal.entity = "unknown"
    call(setter, goal, Result.RESULT_NOT_FOUND)
    goal.entity = "demo"
    goal.state.header.frame_id = "map"
    call(setter, goal, Result.RESULT_FEATURE_UNSUPPORTED)
    goal.state.header.frame_id = "world"
    goal.state.pose.position.z = 0.
    call(setter, goal, SetEntityState.Response.INVALID_POSE)
    goal.state.pose.position.z = .1
    goal.state.pose.position.y = 104.
    call(setter, goal, SetEntityState.Response.INVALID_POSE)
    goal.state.pose.position.y = 4.
    goal.state.pose.orientation.w = 0.
    call(setter, goal, SetEntityState.Response.INVALID_POSE)
    goal.state.pose.orientation.w = 1.
    goal.state.twist.linear.x = 1.
    if hasattr(goal, "set_pose"):
        goal.set_pose = False
        call(setter, goal)  # all flags false: no-op
        goal.set_twist = True
    call(setter, goal, Result.RESULT_FEATURE_UNSUPPORTED)
    assert odom[-1] == 0. and call(single, query).state.pose == home.pose
    if hasattr(goal, "set_pose"):
        goal.set_pose = True
        goal.set_twist = False  # unselected twist is ignored
    else:
        goal.state.twist.linear.x = 0.
    delayed = 0.
    call(setter, goal)
    until(lambda: reports[-1].message == "waiting for observed target pose")
    call(single, query, Result.RESULT_INCORRECT_STATE)
    call(setter, goal, Result.RESULT_INCORRECT_STATE)
    set_state(1, SetSimulationState.Response.STATE_TRANSITION_ERROR)
    delayed = None
    until(ready)
    placed = call(single, query).state
    assert get() == 2 and abs(odom[-1] - 1.) < 1e-5
    assert abs(placed.pose.position.x - 10.5) < 1e-5
    assert abs(placed.pose.position.y - 4.) < 1e-5
    assert abs(placed.pose.orientation.z) < 1e-5
    assert placed.twist.linear.y == placed.acceleration.linear.y == 0.
    assert abs(world("base_footprint").translation.x - 10.5) < 1e-5
    assert abs(world("base_footprint").translation.y - 4.) < 1e-5
    assert abs(world("base_footprint").rotation.z) < 1e-5
    assert abs(world("odom").translation.x - origin) < 1e-5
    # The CLI uses the observed floor height and adapts to both service layouts.
    with subprocess.Popen(["ros2", "run", "vrchat_ros2_bridge", "sim", "place",
                           "demo", "9.75", "3.25", str(-math.pi / 2)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as cli:
        try:
            until(lambda: cli.poll() is not None, 15)
        finally:
            if cli.poll() is None:
                cli.kill()
        output = cli.communicate()[0]
        assert cli.returncode == 0 and "Observed demo in world" in output, output
    measured = call(single, query).state.pose
    assert abs(measured.position.x - 9.75) < 1e-5 and abs(measured.position.y - 3.25) < 1e-5
    assert abs(measured.position.z - .1) < 1e-5
    call(reset, ResetSimulation.Request())
    until(lambda: odom[-1] == 0. and values["Z"] == 0.)
    reports.clear()
    until(ready)
    assert call(single, query).state.pose == home.pose
    print("PASS: SetEntityState validation, rotated world placement, confirmation and reset")
    frozen = True
    set_state(1)
    drive(1.5)
    assert get() == 2 and .15 < odom[-1] < .63, odom[-1]
    assert any("differs" in d.message for d in reports)
    # Hold the last successful reply across release. Its original timestamp must
    # remain resolvable even though no more world TF will be published.
    final = call(single, query).state
    set_state(0)
    until(lambda: not values["Lock"] and not values["OSC"] and odom[-1] == 0.)
    stamp = rclpy.time.Time.from_msg(final.header.stamp)
    until(lambda: buffer.can_transform("world", "base_footprint", stamp))
    assert get() == 0
    call(single, query, Result.RESULT_INCORRECT_STATE)
    origin = -4.
    set_state(2)
    reports.clear()
    until(ready)
    until(lambda: world("odom").translation.x == origin)
    assert call(single, query).state.pose.position.x == origin
    listener.unregister()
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
    print("PASS: prepare, play, pause, reset, tracking, pose loss, entity services, world TF and re-arm")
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
        rclpy.init(args=["--ros-args", "-p", "listen_port:=0", "-p", "osc_port:=19000"])
        check_entity_modes()
        check_release_boundary()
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
