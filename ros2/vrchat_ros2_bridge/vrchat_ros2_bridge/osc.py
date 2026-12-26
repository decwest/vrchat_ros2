"""Minimal OSC 1.0 subset used by VRChat. No ROS dependency."""

import math
import struct

PREFIX = "/avatar/parameters/VRCROS_"
EXTENT = 5.0


def _string(value):
    raw = value.encode("utf-8") + b"\0"
    return raw + b"\0" * (-len(raw) % 4)


def packet(name, value):
    address = _string(PREFIX + name)
    if type(value) is bool:
        return address + _string(",T" if value else ",F")
    if not math.isfinite(value):
        raise ValueError("non-finite OSC value")
    return address + _string(",f") + struct.pack(">f", value)


def compensate_yaw(angle):
    """Invert normalized linear quaternion interpolation between 45-degree FX keys."""
    step = math.pi / 4
    start = math.floor(angle / step) * step
    half = (angle - start) / 2
    weight = math.sin(half) / (math.sin(half) + math.sin(step / 2 - half))
    return start + weight * step


def pose_packets(x, y, yaw, *, compensate=False, extent=EXTENT, split=False):
    """ROS odom (forward, left, CCW) -> Unity (right, forward, clockwise)."""
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError("non-finite pose")
    if not math.isfinite(extent) or extent <= 0:
        raise ValueError("Invalid workspace extent")
    if max(abs(x), abs(y)) > extent:
        raise ValueError(f"outside the +/-{extent:g} m avatar workspace")
    angle = math.atan2(math.sin(yaw), math.cos(yaw))
    if compensate:
        angle = compensate_yaw(angle)
    if split:
        # One immediate OSC bundle keeps both halves in the same UDP datagram.
        parts = []
        for axis, value in (("X", -y / extent), ("Z", x / extent)):
            index = round(value * 127)
            parts.extend((packet(axis, index / 127),
                          packet(axis + "Fine", 2 * (value * 127 - index))))
        parts.extend((packet("Yaw", -angle / math.pi), packet("Lock", True)))
        return (b"#bundle\0" + struct.pack(">Q", 1) +
                b"".join(struct.pack(">I", len(part)) + part for part in parts),)
    return (packet("X", -y / extent), packet("Z", x / extent),
            packet("Yaw", -angle / math.pi), packet("Lock", True))


def _read_string(data, offset):
    end = data.index(0, offset)
    after = (end + 4) & ~3
    if after > len(data) or any(data[end:after]):
        raise ValueError("bad OSC padding")
    return data[offset:end].decode("utf-8"), after


def messages(data, depth=0):
    """Decode one-argument OSC messages and bounded nested bundles."""
    if depth > 4:
        raise ValueError("OSC bundle too deep")
    address, cursor = _read_string(data, 0)
    if address == "#bundle":
        cursor += 8  # timetag is not a ROS time stamp
        if cursor > len(data):
            raise ValueError("missing OSC timetag")
        while cursor < len(data):
            size = int.from_bytes(data[cursor:cursor + 4], "big")
            cursor += 4
            if not size or size % 4 or cursor + size > len(data):
                raise ValueError("bad OSC element length")
            yield from messages(data[cursor:cursor + size], depth + 1)
            cursor += size
        return
    if not address.startswith("/"):
        raise ValueError("bad OSC address")
    tag, cursor = _read_string(data, cursor)
    payload = data[cursor:]
    if tag in (",f", ",i") and len(payload) == 4:
        yield address, struct.unpack(">" + tag[1], payload)[0]
    elif tag in (",T", ",F") and not payload:
        yield address, tag == ",T"
    elif tag == ",s":
        value, end = _read_string(data, cursor)
        if end == len(data):
            yield address, value


def receive(sock, buffer, now):
    # Bound work per callback even when unrelated avatar parameters are streaming.
    for _ in range(256):
        try:
            data = sock.recv(65535)
        except BlockingIOError:
            return
        try:
            decoded = list(messages(data))
        except ValueError:
            continue
        for address, value in decoded:
            buffer.update(address, value, now)
