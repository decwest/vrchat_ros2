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
        self.reset_pending = False
        self.origin_seen_at = None
        self.mismatch_since = None
        self.center = False

    def pause(self, now, fault=""):
        self.control.advance(now)
        self.control.velocity = STOP
        self.control.expires = now
        self.state = State.PAUSED
        self.fault = fault

    def reset(self, now):
        self.pause(now)
        self.control.pose = Pose(*STOP)
        self.control.workspace_limited = False
        # Retain the original world reference. A reset must be observed at that origin.
        self.reset_pending = self.pose_required and self.origin is not None
        self.origin_seen_at = None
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
        if self.reset_pending:
            # A newly decoded frame can still show the robot before the reset.
            distance = math.hypot(relative.x, relative.y, height - self.origin_height)
            if distance > .005 or abs(relative.yaw) > math.radians(.5):
                self.origin_seen_at = None
                return False
            if self.origin_seen_at is None or now - self.origin_seen_at >= self.timeout:
                self.origin_seen_at = now
                return False
            self.reset_pending = False
            self.origin_seen_at = None
        self.observed = relative
        self.pose_at = now
        diff = self.observed.relative_to(self.control.pose)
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
        if self.reset_pending:
            return "waiting for observed reset origin"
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
