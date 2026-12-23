"""Build sparse laser snapshots from VRCRaycast's change-driven Ratio outputs."""

import math
import re

COUNT = 19
ANGLE_MIN = -math.pi / 2
ANGLE_STEP = math.pi / (COUNT - 1)
MAX_RANGE = 5.0
MIN_RANGE = 0.02
_BEAM = re.compile(r"/avatar/parameters/VRCROS_R([0-9]{2})_Ratio")


def validate_scan(ttl, minimum, maximum):
    if not math.isfinite(ttl) or ttl <= 0:
        raise ValueError("scan_ttl must be positive")
    if not MIN_RANGE <= minimum < maximum <= MAX_RANGE:
        raise ValueError(f"Expected {MIN_RANGE} <= scan_min < scan_max <= {MAX_RANGE}")


class ScanBuffer:
    def __init__(self, ttl=0.25, minimum=MIN_RANGE, maximum=MAX_RANGE):
        validate_scan(ttl, minimum, maximum)
        self.ttl = ttl
        self.minimum = minimum
        self.maximum = maximum
        self.clear()

    def clear(self):
        self.samples = [None] * COUNT
        self.changed = False

    def update(self, address, value, now):
        if address == "/avatar/change":
            self.clear()
            return
        match = _BEAM.fullmatch(address)
        if not match or type(value) is not float or not 0 <= value <= 1:
            return
        index = int(match[1])
        if index >= COUNT:
            return
        # SnapToEnd gives Ratio=1 on a miss. Zero / too close is not free space.
        distance = math.inf if value == 1 else value * MAX_RANGE
        if distance < self.minimum:
            distance = math.nan
        elif distance > self.maximum:
            distance = math.inf
        self.samples[index] = (now, distance)
        self.changed = True

    def snapshot(self, now):
        return [
            item[1] if item and 0 <= now - item[0] <= self.ttl else math.nan
            for item in self.samples
        ]

    def statistics(self, now):
        ranges = self.snapshot(now)
        hits = sum(math.isfinite(r) for r in ranges)
        misses = sum(math.isinf(r) for r in ranges)
        last = max((item[0] for item in self.samples if item), default=-math.inf)
        if not math.isfinite(last):
            state = "waiting"
        elif not 0 <= now - last <= self.ttl:
            state = "stale"
        else:
            state = "receiving"
        return last, dict(scan_state=state, scan_hits=str(hits), scan_misses=str(misses),
                          scan_unknown=str(COUNT - hits - misses), scan_ttl_s=str(self.ttl))

    def take(self, now):
        if not self.changed:
            return None
        self.changed = False
        return self.snapshot(now)
