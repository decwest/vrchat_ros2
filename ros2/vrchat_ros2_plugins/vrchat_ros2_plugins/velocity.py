"""Planar body velocity control with a monotonic watchdog."""
import math

from .limits import resolve_limits
from .pose import Pose

STOP = (0., 0., 0.)
DEFAULT_EXTENT = 5.0


def workspace_extent(value):
    """Half-width in metres, independent of the sensor ranges."""
    value = float(value)
    if not 0.01 <= value <= 200.0:
        raise ValueError("workspace_extent must be 0.01..200 metres per axis")
    return value


class VelocityControl:
    def __init__(self, now, extent, timeout=.5, *, drive="omni", limits=None):
        if drive not in ("omni", "differential"):
            raise ValueError(f"Unknown drive: {drive}")
        self.drive = drive
        self.last = self.expires = now
        self.extent = workspace_extent(extent)
        self.workspace_limited = False
        self.timeout = timeout
        self.pose = Pose(*STOP)
        self.velocity = self.target = STOP
        bounds = resolve_limits({} if limits is None else limits)
        self.bounds = [(bounds.get(f"min_{axis}_velocity", -math.inf),
                        bounds.get(f"max_{axis}_velocity", math.inf),
                        bounds.get(f"min_{axis}_acceleration", -math.inf),
                        bounds.get(f"max_{axis}_acceleration", math.inf))
                       for axis in ("linear", "linear", "angular")]

    def halt(self, now):
        """Cancel both the active ramp and its target without coasting."""
        self.velocity = self.target = STOP
        self.expires = now

    def command(self, now, vx, vy, wz, age=0.):
        self.advance(now)
        if ((self.drive == "differential" and vy != 0) or
                not all(map(math.isfinite, (vx, vy, wz, age))) or
                not -.1 <= age < self.timeout or math.hypot(vx, vy) > 1 or abs(wz) > math.pi):
            self.halt(now)
            return False
        self.target = tuple(min(high, max(low, v)) for v, (low, high, _, _) in
                            zip((vx, vy, wz), self.bounds))
        # An unbounded direction changes instantly, including on receipt.
        self.velocity = self._ramp(0.)
        self.expires = now + self.timeout - max(0., age)
        return True

    def _ramp(self, dt):
        result = []
        for v, goal, (_, _, low, high) in zip(self.velocity, self.target, self.bounds):
            rate = high if goal > v else low
            if not math.isfinite(rate) or abs(goal-v) <= abs(rate)*dt:
                result.append(goal)
            else:
                result.append(v + rate*dt)
        # With unequal braking rates a switch between axes can otherwise
        # exceed the existing 1 m/s envelope even when both commands fit.
        if math.hypot(*result[:2]) > 1.:
            i = 0 if abs(result[0]) > abs(self.velocity[0]) else 1
            result[i] = math.copysign(math.sqrt(max(0., 1.-result[1-i]**2)), result[i])
        return tuple(result)

    def advance(self, now):
        dt = max(0., min(now, self.expires) - self.last)
        self.last = now
        # Short midpoint steps during ramps. Preserve the exact constant
        # twist path and avoid dependence on the cmd_vel publication rate.
        while dt > 0:
            if self.velocity == self.target:
                step, twist = dt, self.velocity
            else:
                step = min(dt, .005)
                twist = self._ramp(step / 2)
                self.velocity = self._ramp(step)
            if not self._integrate(step, *twist):
                self.halt(now)
                break
            dt -= step
        if now >= self.expires:
            self.halt(now)
        return self.pose

    def _integrate(self, dt, vx, vy, wz):
        # Exact constant body twist, including the straight-line limit.
        x, y, yaw = self.pose
        half = wz * dt / 2
        scale = dt * (math.sin(half) / half if half else 1.)
        c, s = math.cos(yaw + half), math.sin(yaw + half)
        x += scale * (vx*c - vy*s)
        y += scale * (vx*s + vy*c)
        if max(abs(x), abs(y)) > self.extent:
            self.workspace_limited = True
            return False
        if (x, y) != self.pose[:2]:
            self.workspace_limited = False
        self.pose = Pose(x, y, math.remainder(yaw + 2*half, math.tau))
        return True
