"""Planar body velocity control with a monotonic watchdog."""
import math

from .pose import Pose

STOP = (0., 0., 0.)


class VelocityControl:
    def __init__(self, now, extent, timeout=.5, *, drive="omni"):
        if drive not in ("omni", "differential"):
            raise ValueError(f"Unknown drive: {drive}")
        self.drive = drive
        self.last = self.expires = now
        self.extent = extent
        self.timeout = timeout
        self.pose = Pose(*STOP)
        self.velocity = STOP

    def command(self, now, vx, vy, wz, age=0.):
        self.advance(now)
        if ((self.drive == "differential" and vy != 0) or
                not all(map(math.isfinite, (vx, vy, wz, age))) or
                not -.1 <= age < self.timeout or math.hypot(vx, vy) > 1 or abs(wz) > math.pi):
            self.velocity = STOP
            return False
        self.velocity = vx, vy, wz
        self.expires = now + self.timeout - max(0., age)
        return True

    def advance(self, now):
        dt = max(0., min(now, self.expires) - self.last)
        self.last = now
        vx, vy, wz = self.velocity
        if now >= self.expires:
            self.velocity = STOP
        # Exact constant body twist, including the straight-line limit.
        x, y, yaw = self.pose
        half = wz * dt / 2
        scale = dt * (math.sin(half) / half if half else 1.)
        c, s = math.cos(yaw + half), math.sin(yaw + half)
        x += scale * (vx*c - vy*s)
        y += scale * (vx*s + vy*c)
        if max(abs(x), abs(y)) > self.extent:
            self.velocity = STOP
            return self.pose
        self.pose = Pose(x, y, math.remainder(yaw + 2*half, math.tau))
        return self.pose
