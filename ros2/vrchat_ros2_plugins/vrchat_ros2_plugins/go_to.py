"""Short, unobstructed planar moves with measured world feedback."""
import math

from .lifecycle import POSITION_TOLERANCE, YAW_TOLERANCE
from .velocity import STOP

SPEED = .25
TURN = .8


def yaw_rate(error):
    return max(-TURN, min(TURN, 2.5 * error))


def command(goal, measured, drive):
    """Translate first, then match the requested final heading."""
    if drive not in ("omni", "differential"):
        raise ValueError("Unknown drive")
    dx, dy, yaw = goal.relative_to(measured)
    distance = math.hypot(dx, dy)
    if not math.isfinite(distance) or not math.isfinite(yaw):
        raise ValueError("Invalid world pose")
    if distance <= POSITION_TOLERANCE:
        return STOP if abs(yaw) <= YAW_TOLERANCE else (0., 0., yaw_rate(yaw))
    speed = min(SPEED, 2. * distance)
    if drive == "omni":
        return speed * dx / distance, speed * dy / distance, 0.
    bearing = math.atan2(dy, dx)
    return (speed if abs(bearing) < .04 else 0.), 0., yaw_rate(bearing)


class Arrival:
    """Require a stationary interval covered by distinct observation timestamps."""

    def __init__(self):
        self.start = self.last = None

    def update(self, stamp, velocity):
        if self.last is not None and stamp < self.last:
            raise RuntimeError("Observation time moved backwards")
        if velocity != STOP or (self.last is not None and stamp - self.last > 250_000_000):
            self.start = None
        self.last = stamp
        if velocity != STOP:
            return False
        if self.start is None:
            self.start = stamp
        return stamp - self.start >= 300_000_000
