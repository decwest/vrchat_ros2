"""Short, unobstructed planar moves with measured world feedback."""
import csv
import math

from .lifecycle import POSITION_TOLERANCE, YAW_TOLERANCE
from .pose import Pose
from .velocity import STOP

SPEED = .25
TURN = .8


def read_route(stream):
    """Validate the complete route before starting a session."""
    rows = csv.reader(stream, strict=True)
    goals = []
    try:
        if next(rows, None) != ["x", "y", "yaw"]:
            raise ValueError("Expected CSV header x,y,yaw")
        for row in rows:
            if not row:
                continue
            try:
                if len(row) != 3:
                    raise ValueError
                goal = Pose(*map(float, row))
                if not all(map(math.isfinite, goal)):
                    raise ValueError
            except ValueError:
                raise ValueError(f"Expected finite x,y,yaw on line {rows.line_num}") from None
            goals.append(goal)
    except csv.Error as exc:
        raise ValueError(f"Invalid CSV on line {rows.line_num}: {exc}") from exc
    if not goals:
        raise ValueError("Empty route")
    return goals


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
