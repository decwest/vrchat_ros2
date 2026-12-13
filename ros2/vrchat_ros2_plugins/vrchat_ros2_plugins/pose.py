"""Independent planar observations for the optional local avatar pose test."""

import math
import struct
from typing import NamedTuple


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float

    def relative_to(self, start):
        """Express a world pose in the starting robot frame, with ROS axes."""
        dx, dy = self.x - start.x, self.y - start.y
        c, s = math.cos(start.yaw), math.sin(start.yaw)
        turn = self.yaw - start.yaw
        return Pose(c * dx + s * dy, -s * dx + c * dy,
                    math.atan2(math.sin(turn), math.cos(turn)))


class Observation(NamedTuple):
    network_ms: int  # VRChat display clock, not a ROS timestamp
    pose: Pose
    height: float


def decode_grid(bgra):
    """Read the centre pixel of each 4x4 cell in a 128x32 top-down BGRA image.

    Missing or damaged data is not a pose. Never substitute a command or a
    cached coordinate. The encoded position is the base_link renderer origin.
    """
    if len(bgra) != 128 * 32 * 4:
        return None
    words = []
    for row in range(8):
        word = 0
        offset = ((row * 4 + 2) * 128 + 2) * 4
        for bit in range(32):
            word = (word << 1) | (bgra[offset + bit * 16 + 1] >= 128)
        if row == 0 and word != 0x56505231:  # VPR1
            return None
        words.append(word)
    checksum = 2166136261
    for word in words[:-1]:
        checksum = ((checksum ^ word) * 16777619) & 0xffffffff
    if checksum != words[-1]:
        return None
    right, up, forward, fx, fz = struct.unpack(">5f", struct.pack(">5I", *words[2:7]))
    if not all(map(math.isfinite, (right, up, forward, fx, fz))):
        return None
    if not 0.99 <= math.hypot(fx, fz) <= 1.01:
        return None  # planar test only
    return Observation(words[1], Pose(forward, -right, math.atan2(-fx, fz)), up)


# Local-only parameters emitted by two VRCContactReceivers. The samples
# are change-driven. Keep their individual ages for evaluating data quality.
CONTACT_FIELDS = tuple(
    name + "_SenderLocalPosition" + axis
    for name in ("Body", "Nose") for axis in "XZ"
)


def contact_pose(values):
    """Estimate an anchor-relative pose from four measured local coordinates.

    The two probes are 1 m apart and use 1/8 position constraints. Reject
    incomplete points or a distorted baseline (for instance, a partial update).
    Caller is responsible for interval selection and resetting on avatar change.
    """
    if any(k not in values or type(values[k]) is not float for k in CONTACT_FIELDS):
        return None
    bx, bz, nx, nz = (values[k] * 8 for k in CONTACT_FIELDS)
    if not all(map(math.isfinite, (bx, bz, nx, nz))):
        return None
    dx, dz = nx - bx, nz - bz
    if not 0.95 <= math.hypot(dx, dz) <= 1.05:
        return None
    return Pose(bz, -bx, math.atan2(-dx, dz))
