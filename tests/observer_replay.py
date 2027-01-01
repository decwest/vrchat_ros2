"""Replay a PR2 round trip through idealized paired and skewed VRChat float updates."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/vrchat_ros2_bridge"))
from vrchat_ros2_bridge.osc import PREFIX, messages, pose_packets


def replay(split, delay=False):
    previous = 0
    previous_fine = 0
    errors, jumps = [], []
    for tick in range(4001):
        x = min(tick, 4000 - tick) / 20  # 0.5 m/s, illustrative 10 Hz
        values = dict(m for packet in pose_packets(x, 0, 0, extent=100, split=split)
                      for m in messages(packet))
        coarse = round(values[PREFIX + "Z"] * 127)
        fine = round(values.get(PREFIX + "ZFine", 0) * 127)
        position = (coarse + (previous_fine if delay else fine) / 254) * 100 / 127
        errors.append(abs(x - position))
        jumps.append(abs(position - previous))
        previous, previous_fine = position, fine
    return max(errors), max(jumps), jumps.count(0) - 1


if __name__ == "__main__":
    for mode, split, delay in [("single", False, False), ("split", True, False),
                               ("split, fine one tick late", True, True)]:
        error, jump, stalls = replay(split, delay)
        print(f"{mode}: max error {error:.6f} m, max step {jump:.6f} m, unchanged {stalls}/4000")
