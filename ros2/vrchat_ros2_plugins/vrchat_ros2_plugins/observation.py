"""Bounded local transport for shader observations. No OSC commands on this path."""

import math
import struct

from .pose import Observation, Pose

WIDTH, HEIGHT = 80, 60
RGB_BYTES = WIDTH * HEIGHT * 3
DEPTH_BYTES = WIDTH * HEIGHT * 4
HEADER = struct.Struct("!4sI4d")
MAX_SIZE = HEADER.size + RGB_BYTES + DEPTH_BYTES


def pack(sample, rgb=b"", depth=b""):
    if (len(rgb), len(depth)) not in ((0, 0), (RGB_BYTES, DEPTH_BYTES)):
        raise ValueError("Expected a complete RGB8 and little-endian 32FC1 pair")
    return HEADER.pack(b"VRO1", sample.network_ms, *sample.pose, sample.height) + rgb + depth


def unpack(data):
    if len(data) not in (HEADER.size, MAX_SIZE):
        return None
    magic, tick, x, y, yaw, height = HEADER.unpack_from(data)
    if magic != b"VRO1" or not all(map(math.isfinite, (x, y, yaw, height))) or abs(yaw) > math.pi:
        return None
    start = HEADER.size
    return (Observation(tick, Pose(x, y, yaw), height),
            data[start:start + RGB_BYTES], data[start + RGB_BYTES:])


def newer(tick, last):
    """VRChat network time wraps at 32 bits. One running session per receiver."""
    return last is None or 0 < ((tick - last) & 0xffffffff) < 0x80000000
