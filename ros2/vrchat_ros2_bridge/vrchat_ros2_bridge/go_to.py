"""Client-side world goal controller for a single managed simulation."""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from simulation_interfaces.msg import Result, SimulationState
from simulation_interfaces.srv import GetEntityState, GetSimulationState, SetSimulationState
from tf2_ros import Buffer, TransformListener

from vrchat_ros2_plugins.go_to import Arrival, SPEED, command
from vrchat_ros2_plugins.lifecycle import workspace_target
from vrchat_ros2_plugins.pose import Pose
from vrchat_ros2_plugins.velocity import STOP


class Rejected(RuntimeError):
    """The server explicitly declined a request."""


def planar(p, q):
    return Pose(p.x, p.y, 2 * math.atan2(q.z, q.w))


def drive_route(node, prefix, name, goals, laps):
    tf = Buffer()
    listener = TransformListener(tf, node)
    reader = node.create_client(GetEntityState, prefix + "get_entity_state")
    control = node.create_client(SetSimulationState, prefix + "set_simulation_state")
    lifecycle = node.create_client(GetSimulationState, prefix + "get_simulation_state")
    query = GetEntityState.Request(entity=name)
    status = {}
    updated = -math.inf

    def report(msg):
        nonlocal status, updated
        for d in msg.status:
            if d.name == "vrchat_ros2/session" and d.hardware_id == prefix.rstrip("/"):
                status = {item.key: item.value for item in d.values}
                updated = time.monotonic()

    node.create_subscription(DiagnosticArray, "diagnostics", report, 1)

    def wait(predicate, seconds, failure):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(failure)
            rclpy.spin_once(node, timeout_sec=.01)

    def call(client, req):
        future = client.call_async(req)
        wait(future.done, .5, "Simulation service timed out")
        response = future.result()
        if response.result.result != Result.RESULT_OK:
            raise Rejected(response.result.error_message or "Session state changed")
        return response

    def transition(state):
        request = SetSimulationState.Request()
        request.state.state = state
        call(control, request)

    def measured():
        state = call(reader, query).state
        stamp = rclpy.time.Time.from_msg(state.header.stamp).nanoseconds
        age = node.get_clock().now().nanoseconds - stamp
        if state.header.frame_id != "world" or not 0 <= age <= 250_000_000:
            raise RuntimeError("Missing or stale world feedback")
        return planar(state.pose.position, state.pose.orientation), stamp

    def send(velocity):
        msg = TwistStamped()
        msg.header.frame_id = "base_footprint"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = velocity
        publisher.publish(msg)

    def check(state):
        if (time.monotonic() - updated > 1. or status.get("state") != state
                or status.get("ready") != "True" or status.get("external") != "True"):
            raise RuntimeError(f"Need a ready {state} session with external control")
        if node.count_publishers(topic) != 1 or publisher.get_subscription_count() != 1:
            raise RuntimeError(f"Expected a single controller and robot on {topic}")

    wait(lambda: status and all(c.service_is_ready() for c in (reader, control, lifecycle)),
         5., "Start a managed session with PosePublisher")
    topic = status.get("command_topic")
    drive = status.get("drive")
    if not topic or drive not in ("differential", "omni"):
        raise RuntimeError("Rebuild the simulation image for world goal support")
    wait(lambda: status.get("ready") == "True", 3., "Session is not ready")
    publisher = node.create_publisher(TwistStamped, topic, 1)
    wait(lambda: publisher.get_subscription_count() and tf.can_transform("world", "odom", rclpy.time.Time()),
         3., "Missing command subscriber or world anchor")
    current, _ = measured()
    check("PAUSED")
    anchor = tf.lookup_transform("world", "odom", rclpy.time.Time()).transform
    origin = planar(anchor.translation, anchor.rotation)
    for index, goal in enumerate(goals, 1):
        try:
            workspace_target(goal, origin, float(status["workspace_extent_m"]))
        except ValueError as exc:
            raise ValueError(f"Waypoint {index}: {exc}") from exc

    def leg(goal, current):
        distance = math.hypot(current.x - goal.x, current.y - goal.y)
        deadline = time.monotonic() + 20 + 2 * distance / SPEED
        arrival = Arrival()
        print(f"Driving {name} to {goal} in world, {distance:.3f} m.", flush=True)
        while True:
            start = time.monotonic()
            current, stamp = measured()
            check("PLAYING")
            if status.get("workspace_limited") == "True" or start >= deadline:
                raise RuntimeError("Workspace limit or goal timeout")
            velocity = command(goal, current, drive)
            send(velocity)
            if arrival.update(stamp, velocity):
                return current
            time.sleep(max(0., .04 - (time.monotonic() - start)))

    print("No obstacle avoidance.", flush=True)
    # A timed-out play request may still have succeeded. Only an explicit
    # rejection proves we should leave the previous controller alone.
    cleanup = True
    try:
        try:
            transition(SimulationState.STATE_PLAYING)
        except Rejected:
            cleanup = False
            raise
        wait(lambda: status.get("state") == "PLAYING", 1., "Session did not start")
        for lap in range(1, laps + 1):
            for index, goal in enumerate(goals, 1):
                label = f"Lap {lap}/{laps}, waypoint {index}/{len(goals)}"
                if call(lifecycle, GetSimulationState.Request()).state.state != SimulationState.STATE_PLAYING:
                    raise RuntimeError(f"{label}: session interrupted")
                print(label, flush=True)
                current = leg(goal, current)
                error = current.relative_to(goal)
                print(f"Arrived at {current} in world. Error "
                      f"{1000 * math.hypot(error.x, error.y):.2f} mm, "
                      f"{abs(math.degrees(error.yaw)):.3f} deg", flush=True)
    finally:
        if cleanup:
            send(STOP)
            state = call(lifecycle, GetSimulationState.Request()).state.state
            if state == SimulationState.STATE_PLAYING:
                transition(SimulationState.STATE_PAUSED)
            elif state != SimulationState.STATE_PAUSED:
                raise RuntimeError("Session stopped during drive")
        listener.unregister()
