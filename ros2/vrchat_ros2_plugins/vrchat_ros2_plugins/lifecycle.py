"""Feedback and state transitions for a single Hybrid robot. Times are monotonic."""
import math
import re
from enum import IntEnum

from .pose import Pose
from .velocity import STOP


def service_prefix(namespace):
    value = namespace.strip("/")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*", value):
        raise ValueError("Expected a ROS service namespace such as /vrchat")
    return "/" + value + "/"


class State(IntEnum):
    STOPPED = 0
    PLAYING = 1
    PAUSED = 2


POSITION_TOLERANCE = .005
YAW_TOLERANCE = math.radians(.5)


def workspace_target(world, origin, extent):
    x, y, yaw = world.relative_to(origin)
    if not all(map(math.isfinite, (x, y, yaw, extent))) or extent <= 0:
        raise ValueError("Invalid goal or workspace")
    if max(abs(x), abs(y)) > extent + 1e-9:
        raise ValueError(f"Outside the +/-{extent:g} m anchor-relative workspace")
    # A rotated point on the boundary can round a few ulps past the OSC limit.
    return Pose(max(-extent, min(x, extent)), max(-extent, min(y, extent)), yaw)


class Session:
    def __init__(self, control, *, pose=False, camera=False, timeout=1., grace=.5):
        if not all(math.isfinite(x) and x > 0 for x in (timeout, grace)):
            raise ValueError("Feedback timeout and tracking grace must be positive")
        self.control = control
        self.pose_required = pose or camera
        self.camera = camera
        self.timeout = timeout
        self.grace = grace
        self.state = State.STOPPED
        self.fault = ""
        self.clear_feedback()

    def clear_feedback(self):
        self.external = False
        self.lock_at = self.pose_at = self.depth_at = -math.inf
        self.origin = self.observed = None
        self.origin_height = None
        self.placement_pending = False
        self.target_seen_at = None
        self.mismatch_since = None
        self.center = False

    def pause(self, now, fault=""):
        self.control.advance(now)
        self.control.velocity = STOP
        self.control.expires = now
        self.state = State.PAUSED
        self.fault = fault

    def local_target(self, world, height):
        """Transform a planar world goal to the avatar's anchor-relative workspace."""
        if not all(map(math.isfinite, (*world, height))):
            raise ValueError("Pose must be finite")
        if abs(height - self.origin_height) > POSITION_TOLERANCE:
            raise ValueError(f"Use the anchor height z={self.origin_height:g} m")
        return workspace_target(world, self.origin, self.control.extent)

    def reset(self, now):
        self.place(now, Pose(*STOP))

    def place(self, now, target):
        self.pause(now)
        self.control.pose = target
        self.control.workspace_limited = False
        # Keep the anchor. Confirm the jump before resuming motion or state queries.
        self.placement_pending = self.pose_required and self.origin is not None
        self.target_seen_at = None
        self.pose_at = self.depth_at = -math.inf
        self.observed = self.mismatch_since = None
        self.center = False

    def stop(self, now, reason=""):
        self.reset(now)
        self.clear_feedback()
        self.state = State.STOPPED
        self.fault = reason

    def observe(self, now, pose, height=0.):
        if not self.external or now - self.lock_at > self.timeout:
            return False
        if not all(map(math.isfinite, (*pose, height))):
            return False
        if self.origin is None:
            self.origin = pose
            self.origin_height = height
        relative = pose.relative_to(self.origin)
        diff = relative.relative_to(self.control.pose)
        if self.placement_pending:
            distance = math.hypot(diff.x, diff.y, height - self.origin_height)
            if distance > POSITION_TOLERANCE or abs(diff.yaw) > YAW_TOLERANCE:
                self.target_seen_at = None
                return False
            if self.target_seen_at is None or now - self.target_seen_at >= self.timeout:
                self.target_seen_at = now
                return False
            self.placement_pending = False
            self.target_seen_at = None
        self.observed = relative
        self.pose_at = now
        if math.hypot(diff.x, diff.y) > .15 or abs(diff.yaw) > math.radians(15):
            if self.mismatch_since is None:
                self.mismatch_since = now
        else:
            self.mismatch_since = None
        return True

    def world_available(self, now):
        return (self.state != State.STOPPED and self.external and self.origin is not None
                and now - self.lock_at <= self.timeout and now - self.pose_at <= self.timeout)

    def issue(self, now):
        if self.state == State.STOPPED:
            return "stopped"
        if not self.external:
            return "waiting for VRCROS_External"
        if now - self.lock_at > self.timeout:
            return "missing Lock echo"
        if self.placement_pending:
            return ("waiting for observed reset origin" if self.control.pose == STOP
                    else "waiting for observed target pose")
        if self.pose_required and now - self.pose_at > self.timeout:
            return "missing world pose"
        if self.camera and now - self.depth_at > self.timeout:
            return "missing valid RGB-D"
        if self.mismatch_since is not None and (
                self.state != State.PLAYING or now - self.mismatch_since >= self.grace):
            return "observed pose differs from odometry"
        return ""

    def play(self, now):
        reason = self.issue(now)
        if reason:
            return reason
        self.pause(now)
        self.state = State.PLAYING
        return ""

    def check(self, now):
        if self.state == State.PLAYING:
            reason = self.issue(now)
            if reason:
                self.pause(now, reason)
        return self.state == State.PLAYING
