"""Paired PC observation trial for a managed 100 m Split avatar. No collision avoidance."""
import argparse
import csv
import math
from pathlib import Path
import signal
import time

MARKS = (5, 10, 25, 50, 100)
RATINGS = ("ok", "jump", "hidden", "offset", "follow", "unknown")


def plan(route, distance=None):
    if route not in ("short", "long"):
        raise ValueError("Unknown route")
    if route == "long":
        if distance not in MARKS:
            raise ValueError("Choose a long route with --distance 5, 10, 25, 50 or 100")
        outward = MARKS[:MARKS.index(distance) + 1]
        return .5, outward + outward[-2::-1] + (0,)
    if distance is not None:
        raise ValueError("--distance only applies to long")
    return .25, (1.5, 0)


def velocity(delta, speed):
    if not math.isfinite(delta):
        raise RuntimeError("Non-finite target error")
    return 0. if abs(delta) <= .001 else max(-speed, min(speed, 4 * delta))


def validate(status, state, age, odom, measured, limit):
    if (status.get("state") != state or status.get("ready") != "True"
            or status.get("external") != "True" or status.get("position_sync") != "split"
            or status.get("workspace_limited") != "False"
            or status.get("workspace_extent_m") != "100.0" or "pose_age_s" not in status):
        raise RuntimeError(f"Need a ready 100 m Split session in {state}: {status}")
    if not 0 <= age < .65:
        raise RuntimeError("Stale odometry, pose or session diagnostics")
    if abs(odom[0] - measured[0]) > .30:
        raise RuntimeError("Shader position differs from odometry by over 30 cm")
    for x, y, yaw in (odom, measured):
        if not (-.05 <= x <= limit + .05 and abs(y) < .05 and abs(yaw) < .05):
            raise RuntimeError("Outside the straight trial corridor")


class Trial:
    def __init__(self, node, spin_once, writer):
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from simulation_interfaces.srv import SetSimulationState
        self.node, self.spin_once, self.writer = node, spin_once, writer
        self.twist, self.service = TwistStamped, SetSimulationState
        self.pub = node.create_publisher(TwistStamped, "cmd_vel", 1)
        self.client = node.create_client(SetSimulationState, "/vrchat/set_simulation_state")
        self.status, self.stamps = {}, {}
        self.base = self.odom = self.pose = None
        self.active = False
        self.start = time.monotonic()
        self.target = 0
        node.create_subscription(DiagnosticArray, "diagnostics", self.report, 1)
        node.create_subscription(Odometry, "odom", self.odometry, qos_profile_sensor_data)
        node.create_subscription(PoseStamped, "vrchat/pose", self.observe, qos_profile_sensor_data)

    def stamp(self, key, msg):
        stamp = msg.header.stamp
        self.stamps[key] = stamp.sec * 10**9 + stamp.nanosec

    def report(self, msg):
        for d in msg.status:
            if d.name == "vrchat_ros2/session" and d.hardware_id == "/vrchat":
                self.status = {v.key: v.value for v in d.values}
                self.stamp("session", msg)

    @staticmethod
    def planar(p):
        from vrchat_ros2_plugins.pose import Pose
        return Pose(p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))

    def odometry(self, msg):
        if msg.header.frame_id == "odom":
            self.odom = self.planar(msg.pose.pose)
            self.stamp("odom", msg)

    def observe(self, msg):
        if msg.header.frame_id == "vrchat_world":
            self.pose = self.planar(msg.pose)
            self.stamp("pose", msg)
            if self.base is not None and self.active:
                self.log("sample")

    def log(self, event, rating=""):
        p = self.pose.relative_to(self.base)
        self.writer.writerow([event, round(time.monotonic()-self.start, 4), self.target,
                              self.odom.x, p.x, p.y, p.yaw, rating])

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin_once(self.node, timeout_sec=.004)

    def check(self, state):
        if self.node.count_publishers("cmd_vel") != 1 or self.pub.get_subscription_count() != 1:
            raise RuntimeError("Need exactly one cmd_vel publisher and one subscriber")
        now = self.node.get_clock().now().nanoseconds
        ages = [(now - stamp) / 1e9 for stamp in self.stamps.values()]
        if len(ages) != 3 or min(ages) < -.1:
            raise RuntimeError("Missing feedback or invalid timestamps")
        validate(self.status, state, max(0., *ages), self.odom,
                 self.pose.relative_to(self.base), self.limit)

    def change(self, state, *, verify_feedback=True):
        from simulation_interfaces.msg import Result
        from vrchat_ros2_plugins.lifecycle import State
        request = self.service.Request()
        request.state.state = int(State[state])
        future = self.client.call_async(request)
        end = time.monotonic() + 3
        while not future.done() and time.monotonic() < end:
            self.spin(.01)
        if not future.done() or future.result().result.result != Result.RESULT_OK:
            raise RuntimeError(f"Cannot enter {state}. Check sim status")
        while self.status.get("state") != state and time.monotonic() < end:
            self.spin(.02)
        if verify_feedback:
            self.check(state)

    def send(self, speed=0.):
        msg = self.twist()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = speed
        self.pub.publish(msg)

    def leg(self, speed, target):
        self.target = target
        self.spin(.55)
        self.check("PAUSED")
        if abs(self.odom.x-self.previous) > .01 or abs(self.pose.relative_to(self.base).x-self.previous) > .03:
            raise RuntimeError("Start or checkpoint moved")
        print(f"Driving to {target:g} m. Ctrl+C to pause.", flush=True)
        self.active = True
        self.change("PLAYING")
        end = time.monotonic() + abs(target-self.odom.x)/speed * 1.3 + 6
        progress = time.monotonic() + 5
        while True:
            self.check("PLAYING")
            if time.monotonic() > end:
                raise RuntimeError("Leg timeout")
            command = velocity(target-self.odom.x, speed)
            self.send(command)
            if not command:
                break
            self.spin(.032)
            if time.monotonic() >= progress:
                print(f"Local pose {self.pose.relative_to(self.base).x:.2f} m", flush=True)
                progress += 5
        self.spin(.45)
        self.check("PLAYING")
        self.change("PAUSED")
        self.active = False
        x = self.pose.relative_to(self.base).x
        self.log("hold")
        if abs(x-target) > .03 or abs(self.odom.x-target) > .01:
            raise RuntimeError("Checkpoint mismatch")
        self.previous = target
        print(f"PAUSED at {target:g} m. Local shader {x:.4f} m.", flush=True)

    def run(self, speed, marks):
        self.limit, self.previous = max(marks), 0
        if not self.client.wait_for_service(timeout_sec=5):
            raise RuntimeError("Start the managed session first")
        self.spin(1.)
        if self.pose is None or self.odom is None:
            raise RuntimeError("No shader pose or odometry")
        self.base = self.pose
        self.check("PAUSED")
        if abs(self.odom.x) > .01:
            raise RuntimeError("Start at the origin")
        self.log("start")
        while marks:
            target, *remaining = marks
            can_return = 0 < self.previous < target
            option = " or back to plan a return" if can_return else ""
            reply = input(f"Clear to {target:g} m? Type go to drive{option}, Enter to end: ").strip()
            if can_return and reply == "back":
                marks = remaining[remaining.index(self.previous)+1:]
                self.log("turnaround")
                continue
            if reply != "go":
                self.log("cancel")
                print("No new motion requested. Check sim status before continuing.")
                return
            marks = remaining
            self.leg(speed, target)
            rating = ""
            while rating not in RATINGS:
                rating = input("Observer report (" + "/".join(RATINGS) + "): ").strip()
            self.log("observer", rating)
        print("Route complete. Still PAUSED. Run sim stop to release.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", choices=("short", "long"))
    parser.add_argument("--distance", type=int, choices=MARKS)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    try:
        speed, marks = plan(args.route, args.distance)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"{speed} m/s | 0 -> " + " -> ".join(map(str, marks)) + " m | No obstacle detection.")
    if args.dry_run:
        return
    if not args.output:
        parser.error("Choose a new CSV path with --output")
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    with args.output.open("x", newline="", buffering=1) as file:
        writer = csv.writer(file)
        writer.writerow(["event", "elapsed_s", "target_m", "odom_x_m", "shader_x_m",
                         "shader_y_m", "shader_yaw_rad", "observer"])
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        node = rclpy.create_node("observer_trial")
        try:
            trial = Trial(node, rclpy.spin_once, writer)
            try:
                trial.run(speed, marks)
            finally:
                if trial.active:
                    trial.send()
                    trial.active = False
                    trial.spin(.3)
                    if trial.status.get("state") == "PLAYING":
                        trial.change("PAUSED", verify_feedback=False)
                    trial.log("abort")
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError, RuntimeError, OSError) as exc:
        raise SystemExit(f"Trial ended: {exc}. Check sim status before continuing.")
