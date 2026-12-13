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


def packets(sample, rgb, depth):
    """Four independent row bands for a 160x120 image, one packet at 80x60."""
    if len(rgb) != 4 * RGB_BYTES or len(depth) != 4 * DEPTH_BYTES:
        return (pack(sample, rgb, depth),)
    return tuple(b"VRH" + bytes([i]) + pack(
        sample, rgb[i*RGB_BYTES:(i+1)*RGB_BYTES],
        depth[i*DEPTH_BYTES:(i+1)*DEPTH_BYTES])[4:] for i in range(4))


class Assembler:
    """Keep only the newest partial frame, bounded to four packets."""
    def __init__(self):
        self.sample = None
        self.parts = {}

    def feed(self, data):
        if data[:3] != b"VRH":
            return unpack(data)
        if len(data) != MAX_SIZE or data[3] >= 4:
            return None
        band = unpack(b"VRO1" + data[4:])
        if not band:
            return None
        sample, rgb, depth = band
        if self.sample is None or newer(sample.network_ms, self.sample.network_ms):
            self.sample = sample
            self.parts.clear()
        if sample != self.sample:
            return None
        self.parts[data[3]] = (rgb, depth)
        if len(self.parts) < 4:
            return None
        pair = tuple(b"".join(self.parts[i][k] for i in range(4)) for k in (0, 1))
        self.parts.clear()
        return sample, *pair
