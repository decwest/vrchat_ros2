"""Expose the one managed URDF robot through standard simulation services."""
import math
import re
import time

from geometry_msgs.msg import TransformStamped
from simulation_interfaces.msg import Bounds, EntityCategory, EntityState, Result, SimulatorFeatures
from simulation_interfaces.srv import GetEntities, GetEntitiesStates, GetEntityInfo, GetEntityState, SetEntityState

from vrchat_ros2_plugins.lifecycle import State
from vrchat_ros2_plugins.pose import Pose


def failure(response, code, reason):
    response.result.result = code
    response.result.error_message = reason
    return response


class RobotEntity:
    def __init__(self, node):
        self.node = node
        self.name = node.declare_parameter("entity_name", "robot").value
        if not self.name.strip():
            raise ValueError("Expected a non-empty entity_name")
        self.clear()
        for service, suffix, callback in (
                (GetEntities, "get_entities", self.query),
                (GetEntitiesStates, "get_entities_states", self.query),
                (GetEntityInfo, "get_entity_info", self.info),
                (GetEntityState, "get_entity_state", self.state),
                (SetEntityState, "set_entity_state", self.set_state)):
            node.create_service(service, node.prefix + suffix, callback)

    def features(self):
        f = SimulatorFeatures
        flags = [f.ENTITY_INFO_GETTING, f.ENTITY_CATEGORIES]
        if self.node.session.pose_required:
            flags.extend((f.ENTITY_STATE_GETTING, f.ENTITY_STATE_SETTING))
        return flags

    def clear(self):
        self.first_tf = True
        self.latest = None
        self.stamp = 0
        self.interval = None

    def update(self, msg, stamp):
        # Derive motion in world axes from observations, never from cmd_vel.
        state = EntityState(header=msg.header, pose=msg.pose)
        dt = (stamp - self.stamp) * 1e-9
        old = self.latest
        if old is not None and 0.001 <= dt < self.node.session.timeout:
            a, b = old.pose, state.pose
            for axis in "xyz":
                delta = getattr(b.position, axis) - getattr(a.position, axis)
                setattr(state.twist.linear, axis, delta / dt)
            yaw = 2 * (math.atan2(b.orientation.z, b.orientation.w)
                       - math.atan2(a.orientation.z, a.orientation.w))
            state.twist.angular.z = math.remainder(yaw, math.tau) / dt
            if self.interval is not None:
                step = (dt + self.interval) / 2
                for key in ("linear", "angular"):
                    u, v = getattr(old.twist, key), getattr(state.twist, key)
                    for axis in "xyz":
                        value = (getattr(v, axis) - getattr(u, axis)) / step
                        setattr(getattr(state.acceleration, key), axis, value)
            self.interval = dt
        else:
            self.interval = None
        self.latest, self.stamp = state, stamp

    def available(self, now):
        s = self.node.session
        age = self.node.get_clock().now().nanoseconds - self.stamp
        return self.latest is not None and s.world_available(now) and 0 <= age < s.timeout * 1e9

    def broadcast(self, stamp, now):
        if not self.available(now):
            return
        # Dynamic TF: an anchor is constant within a session, but can change on re-arm.
        s = self.node.session
        tf = TransformStamped(child_frame_id="odom")
        tf.header.frame_id = "world"
        tf.header.stamp = stamp
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = s.origin.x, s.origin.y, s.origin_height
        q.z, q.w = math.sin(s.origin.yaw / 2), math.cos(s.origin.yaw / 2)
        if self.first_tf:
            # Cover the first observation as well as subsequent interpolated queries.
            first = self.latest.header.stamp
            if first != stamp:
                start = TransformStamped(header=self.latest.header, child_frame_id="odom",
                                         transform=tf.transform)
                self.node.tf.sendTransform(start)
            self.first_tf = False
        self.node.tf.sendTransform(tf)

    def info(self, request, response):
        if request.entity != self.name:
            return failure(response, Result.RESULT_NOT_FOUND, "Unknown robot")
        response.info.category.category = EntityCategory.CATEGORY_ROBOT
        response.info.description = "Managed VRChat robot, reference link base_footprint"
        response.result.result = Result.RESULT_OK
        return response

    def state(self, request, response):
        if request.entity != self.name:
            return failure(response, Result.RESULT_NOT_FOUND, "Unknown robot")
        return self.read(response)

    def set_state(self, request, response):
        if request.entity != self.name:
            return failure(response, Result.RESULT_NOT_FOUND, "Unknown robot")
        session = self.node.session
        if not session.pose_required:
            return failure(response, Result.RESULT_FEATURE_UNSUPPORTED, "Robot needs PosePublisher")
        # Older simulation_interfaces versions assign the whole state.
        pose = getattr(request, "set_pose", True)
        twist = getattr(request, "set_twist", True)
        accel = getattr(request, "set_acceleration", True)
        state = request.state
        response.result.result = Result.RESULT_OK
        if not (pose or twist or accel):
            return response
        if state.header.frame_id not in ("", "world"):
            return failure(response, Result.RESULT_FEATURE_UNSUPPORTED, "Expected world frame")
        for selected, motion in ((twist, state.twist), (accel, state.acceleration)):
            if selected and any(v != 0. for vec in (motion.linear, motion.angular)
                                for v in (vec.x, vec.y, vec.z)):
                return failure(response, Result.RESULT_FEATURE_UNSUPPORTED,
                               "Only stationary placement is supported. Use cmd_vel for motion.")
        now = time.monotonic()
        if session.state != State.PAUSED or session.issue(now) or not self.available(now):
            return failure(response, Result.RESULT_INCORRECT_STATE,
                           "Pause the anchored robot and wait for fresh feedback")
        if not pose:
            return response  # A paused robot already has zero velocity and acceleration.
        p, q = state.pose.position, state.pose.orientation
        if q.x != 0. or q.y != 0. or not math.isclose(math.hypot(q.z, q.w), 1., abs_tol=1e-6):
            return failure(response, response.INVALID_POSE, "Expected a unit yaw quaternion")
        try:
            target = session.local_target(Pose(p.x, p.y, 2 * math.atan2(q.z, q.w)), p.z)
        except ValueError as exc:
            return failure(response, response.INVALID_POSE, str(exc))
        self.node.place(target)
        return response

    def read(self, response):
        if not self.node.session.pose_required:
            return failure(response, Result.RESULT_FEATURE_UNSUPPORTED, "Robot needs PosePublisher")
        if not self.available(time.monotonic()):
            return failure(response, Result.RESULT_INCORRECT_STATE, "No fresh anchored world pose")
        if isinstance(response, GetEntitiesStates.Response):
            response.entities = [self.name]
            response.states = [self.latest]
        else:
            response.state = self.latest
        response.result.result = Result.RESULT_OK
        return response

    def query(self, request, response):
        f = request.filters
        if f.tags.tags or f.bounds.type != Bounds.TYPE_EMPTY:
            return failure(response, Result.RESULT_FEATURE_UNSUPPORTED, "No tag or bounds filters")
        try:
            matches = not f.filter or re.fullmatch(f.filter, self.name)
        except (re.error, OverflowError, RecursionError):
            return failure(response, Result.RESULT_OPERATION_FAILED, "Invalid entity name pattern")
        response.result.result = Result.RESULT_OK
        if not matches or (f.categories and not any(
                c.category == EntityCategory.CATEGORY_ROBOT for c in f.categories)):
            return response
        if isinstance(response, GetEntitiesStates.Response):
            return self.read(response)
        response.entities = [self.name]
        return response
