"""Single-writer Hybrid simulation with ROS simulation_interfaces services."""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from simulation_interfaces.msg import Result, SimulatorFeatures
from simulation_interfaces.srv import (
    GetSimulationState, GetSimulatorFeatures, ResetSimulation, SetSimulationState)

from vrchat_ros2_plugins.lifecycle import Session, State, service_prefix
from vrchat_ros2_plugins.pose import Pose
from .entities import RobotEntity
from .node import AvatarLink
from .osc import PREFIX, packet, receive
from .velocity_control import Controller


class Simulation(AvatarLink, Controller):
    def __init__(self):
        super().__init__()
        self.open_link()
        self.session = Session(
            self.control, pose=self.declare_parameter("require_pose", False).value,
            camera=self.declare_parameter("require_camera", False).value,
            timeout=self.declare_parameter("feedback_timeout", 1.0).value,
            grace=self.declare_parameter("tracking_grace", .5).value)
        if self.session.pose_required:
            self.create_subscription(PoseStamped, "vrchat/pose", self.observe, qos_profile_sensor_data)
        if self.session.camera:
            self.create_subscription(Image, "vrchat/camera/depth/image_raw", self.depth,
                                     qos_profile_sensor_data)
        self.status = self.create_publisher(DiagnosticArray, "diagnostics", 1)
        self.create_timer(.25, self.report)
        self.prefix = service_prefix(self.declare_parameter("service_namespace", "/vrchat").value)
        self.create_service(GetSimulatorFeatures, self.prefix + "get_simulator_features", self.features)
        self.create_service(GetSimulationState, self.prefix + "get_simulation_state", self.get_state)
        self.create_service(SetSimulationState, self.prefix + "set_simulation_state", self.set_state)
        self.create_service(ResetSimulation, self.prefix + "reset_simulation", self.reset)
        self.entity = RobotEntity(self)
        self.last_status = None
        self.since = self.get_clock().now().nanoseconds
        self.arm(time.monotonic())

    def send_flag(self, key, value):
        try:
            self.sock.sendto(packet(key, value), self.target)
        except OSError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)

    def arm(self, now):
        self.pose_watermark = 0
        self.pending_pose = None
        self.await_placement_send = False
        self.entity.clear()
        self.session.stop(now)
        self.session.pause(now)
        self.since = self.get_clock().now().nanoseconds
        self.request_at = now + .4
        self.requested = False
        self.send_flag("Lock", False)
        self.send_flag("OSC", False)

    def release(self, now, reason=""):
        self.pending_pose = None
        self.await_placement_send = False
        self.entity.clear()
        self.session.stop(now, reason)
        self.rays.clear()
        self.locked = self.in_bounds = False
        self.send_flag("Lock", False)
        self.send_flag("OSC", False)

    def update(self, address, value, now):
        # Called by osc.receive. Never forward unrelated avatar parameters to ROS.
        s = self.session
        if s.state == State.STOPPED:
            return
        if address == "/avatar/change":
            self.release(now, "avatar changed")
        elif address == PREFIX + "External" and type(value) is bool:
            if value and self.requested:
                s.external = True
            elif not value and s.external:
                self.release(now, "external control disabled")
        elif address == PREFIX + "Lock" and type(value) is bool:
            if s.external and self.locked:
                s.lock_at = now if value else -math.inf
                if not value:
                    self.release(now, "anchor released")
        elif self.scan_pub is not None and s.external:
            self.rays.update(address, value, now)

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def fresh(self, msg):
        stamp = self.stamp(msg)
        return stamp > self.since and 0 <= self.get_clock().now().nanoseconds - stamp < self.session.timeout * 1e9

    def observe(self, msg):
        if self.await_placement_send or msg.header.frame_id != "world" or not self.fresh(msg):
            return
        stamp = self.stamp(msg)
        p, q = msg.pose.position, msg.pose.orientation
        if (not all(map(math.isfinite, (p.x, p.y, p.z))) or q.x != 0. or q.y != 0.
                or not math.isclose(math.hypot(q.z, q.w), 1., abs_tol=1e-6)
                or stamp <= self.pose_watermark):
            return
        self.pose_watermark = stamp
        self.pending_pose = msg

    def publish_world(self, odom, now):
        # A single executor commits the observation and TF in the same odometry tick.
        # Never expose an observation newer than the last odom -> base_footprint.
        msg = self.pending_pose
        if msg is not None and self.stamp(msg) <= self.stamp(odom):
            self.pending_pose = None
            p, q = msg.pose.position, msg.pose.orientation
            pose = Pose(p.x, p.y, 2 * math.atan2(q.z, q.w))
            if self.fresh(msg) and self.session.observe(now, pose, p.z):
                self.entity.update(msg, self.stamp(msg))
        self.entity.broadcast(odom.header.stamp, now)

    def depth(self, msg):
        if (not self.fresh(msg) or msg.encoding != "32FC1" or msg.is_bigendian or
                msg.header.frame_id != "vrchat_camera_optical_frame"):
            return
        if ((msg.width, msg.height) not in ((80, 60), (160, 120)) or
                msg.step != msg.width * 4 or len(msg.data) != msg.step * msg.height):
            return
        pixels = memoryview(msg.data).cast("f")

        def valid(z):
            return .05 <= z <= 8.

        self.session.center = any(valid(pixels[y * msg.width + x])
                                  for y in (msg.height // 2 - 1, msg.height // 2)
                                  for x in (msg.width // 2 - 1, msg.width // 2))
        if any(map(valid, pixels)):
            self.session.depth_at = time.monotonic()

    def command(self, msg):
        if self.session.check(time.monotonic()) and self.stamp(msg) > self.since:
            super().command(msg)

    def publish_pose(self):
        now = time.monotonic()
        receive(self.sock, self, now)
        s = self.session
        s.check(now)
        odom = super().publish_pose()
        if s.state == State.STOPPED:
            return
        if not s.external:
            if now >= self.request_at:
                self.send_flag("OSC", True)
                self.requested = True
                self.request_at = now + 1.
            return
        self.publish_world(odom, now)
        self.on_pose(odom)
        if self.await_placement_send and self.in_bounds:
            self.since = self.get_clock().now().nanoseconds
            self.await_placement_send = False
        self.publish_scan(now)

    def features(self, request, response):
        f = SimulatorFeatures
        response.features.features = [f.SIMULATION_STATE_GETTING, f.SIMULATION_STATE_SETTING,
                                      f.SIMULATION_STATE_PAUSE, f.SIMULATION_RESET,
                                      f.SIMULATION_RESET_STATE, *self.entity.features()]
        return response

    def get_state(self, request, response):
        response.state.state = int(self.session.state)
        response.result.result = Result.RESULT_OK
        return response

    def set_state(self, request, response):
        target, now = request.state.state, time.monotonic()
        s = self.session
        response.result.result = Result.RESULT_OK
        if target == s.state:
            response.result.result = response.ALREADY_IN_TARGET_STATE
        elif target == State.STOPPED:
            self.release(now)
        elif target == State.PAUSED:
            if s.state == State.STOPPED:
                self.arm(now)
            else:
                s.pause(now)
        elif target == State.PLAYING:
            reason = s.play(now)
            if reason:
                response.result.result = response.STATE_TRANSITION_ERROR
                response.result.error_message = reason + " (prepare with PAUSED, then retry PLAYING)"
            else:
                self.since = self.get_clock().now().nanoseconds
        else:
            response.result.result = Result.RESULT_FEATURE_UNSUPPORTED
            response.result.error_message = "VRChat itself cannot be controlled by this service"
        return response

    def place(self, target):
        self.pending_pose = None
        self.await_placement_send = self.session.pose_required
        self.entity.clear()
        self.session.place(time.monotonic(), target)
        self.rays.clear()
        self.since = self.get_clock().now().nanoseconds

    def reset(self, request, response):
        if request.scope not in (request.SCOPE_DEFAULT, request.SCOPE_ALL, request.SCOPE_STATE):
            response.result.result = Result.RESULT_FEATURE_UNSUPPORTED
            response.result.error_message = "Only robot state is simulated"
        else:
            if self.session.state != State.STOPPED:
                self.place(Pose(0., 0., 0.))
            response.result.result = Result.RESULT_OK
        return response

    def report(self):
        s = self.session
        now = time.monotonic()
        issue = s.issue(now)
        d = DiagnosticStatus(name="vrchat_ros2/session", hardware_id=self.prefix.rstrip("/"))
        d.message = issue or "ready"
        d.level = DiagnosticStatus.WARN if issue or (s.camera and not s.center) else DiagnosticStatus.OK
        if not issue and s.camera and not s.center:
            d.message = "ready, center depth unavailable"

        if not issue and self.control.workspace_limited:
            d.level = DiagnosticStatus.WARN
            d.message = "workspace limit reached"
        status = (s.state.name, d.message)
        if status != self.last_status:
            self.get_logger().info(f"{self.prefix} {s.state.name} - {d.message}")
            self.last_status = status

        def age(stamp):
            return f"{now - stamp:.3f}" if math.isfinite(stamp) else "unavailable"

        values = dict(state=s.state.name, ready=str(not issue), external=str(s.external),
                      drive=self.control.drive, command_topic=self.command_sub.topic_name,
                      last_fault=s.fault, lock_age_s=age(s.lock_at),
                      position_sync="split" if self.split else "single",
                      workspace_extent_m=str(self.control.extent),
                      workspace_limited=str(self.control.workspace_limited))
        if self.scan_pub is not None:
            latest, statistics = self.rays.statistics(now)
            values["scan_age_s"] = age(latest)
            values.update(statistics)
        if s.pose_required:
            values["pose_age_s"] = age(s.pose_at)
        if s.camera:
            values["depth_age_s"] = age(s.depth_at)
            values["center_depth"] = str(s.center) if now - s.depth_at <= s.timeout else "unavailable"
        d.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [d]
        self.status.publish(msg)


def main():
    rclpy.init()
    node = Simulation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.session.state != State.STOPPED:
            node.release(time.monotonic())
        node.close()
        rclpy.try_shutdown()
