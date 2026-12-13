"""Summarize a pose_trial CSV without assuming synchronized clocks."""

import argparse
from collections import Counter
import csv
import math
from statistics import median, quantiles


def is_stop(phase):
    return phase.startswith("check_") or phase in ("origin", "straight_end", "left_end", "near", "end")


def compare(trials):
    """Pool errors, keeping each file's reference and settling period separate."""
    stops, moving, previous = [], [], []
    for rows in trials:
        first = {}
        for index, r in enumerate(rows):
            phase, t = r["phase"], float(r["elapsed_s"])
            elapsed = t - first.setdefault(phase, t)
            if is_stop(phase) and elapsed >= 0.5:
                stops.append(r)
            elif phase in ("forward", "left", "approach", "return"):
                moving.append(r)
                if index:
                    # A diagnostic comparison with the preceding command, not a delay estimate.
                    previous.append({**r, **{k: rows[index - 1][k] for k in ("cmd_x", "cmd_y", "cmd_yaw")}})
    if not stops and not moving:
        return
    print("Same-poll differences including held Contact axes. Clocks are not aligned.")
    print("Group   Compared             N     XY p95/max (mm)     |yaw| p95/max (deg)")
    for group, subset in (("stops", stops), ("moving", moving), ("prevCmd", previous)):
        for a, b in (("relative", "cmd"), ("contact", "cmd"), ("contact", "relative")):
            if group == "prevCmd" and b != "cmd":
                continue
            dxy, angles = [], []
            for row in subset:
                if not row[a + "_x"] or not row[b + "_x"]:
                    continue
                x, y, yaw = (float(row[a + "_" + k]) - float(row[b + "_" + k])
                             for k in ("x", "y", "yaw"))
                dxy.append(1000 * math.hypot(x, y))
                angles.append(abs(math.degrees(math.remainder(yaw, math.tau))))
            if len(dxy) < 2:
                continue
            xy95 = quantiles(dxy, n=100, method="inclusive")[94]
            yaw95 = quantiles(angles, n=100, method="inclusive")[94]
            print(f"{group:7} {a + '-' + b:18} {len(dxy):4} {xy95:10.5f}/{max(dxy):.5f} "
                  f"{yaw95:13.6f}/{max(angles):.6f}")


def summarize(rows):
    if not rows:
        raise ValueError("Empty pose trial")
    times = [float(r["elapsed_s"]) for r in rows if r["grid"] == "ok"]
    counts = Counter(r["grid"] for r in rows)
    repeats = counts["repeat"]
    print(f"Grid: {len(times)}/{len(rows)} new ticks, {repeats} repeats, "
          f"{len(rows) - repeats - len(times)} missing")
    print("Grid status:", dict(counts))
    if len(times) > 1:
        gaps = [b - a for a, b in zip(times, times[1:])]
        print(f"New tick interval (ms): median {1000 * median(gaps):.1f}, max {1000 * max(gaps):.1f}")
    if rows[0]["phase"] == "observe":
        return

    age_keys = [key for key in rows[0] if key.startswith("age_")]
    valid = [r for r in rows if r["contact_x"]]
    changed = sum(any(float(r[k]) == 0 for k in age_keys if r[k]) for r in valid)
    print(f"Contact: {len(valid)} snapshots, {changed} with at least one axis update")
    for key in age_keys:
        ages = [float(r[key]) for r in rows if r[key]]
        if ages:
            print(f"{key[4:-2]}: {ages.count(0)} polls with updates, max age {max(ages):.3f} s")
    print("Stopped poses after settling for 0.5 s. Contact includes held axes.")
    print("Phase         Source     Rows    X(m)    Y(m)  Yaw(deg)  Max dXY(mm)  Max dYaw(deg)")
    for phase in dict.fromkeys(r["phase"] for r in rows if is_stop(r["phase"])):
        stopped = [r for r in rows if r["phase"] == phase]
        cutoff = float(stopped[0]["elapsed_s"]) + 0.5
        for source in ("relative", "contact"):
            samples = [r for r in stopped if float(r["elapsed_s"]) >= cutoff and r[source + "_x"]]
            if not samples:
                print(f"{phase:13} {source:9}    0")
                continue
            dx, dy, turns = [], [], []
            for r in samples:
                dx.append(float(r[source + "_x"]) - float(r["cmd_x"]))
                dy.append(float(r[source + "_y"]) - float(r["cmd_y"]))
                turns.append(math.remainder(float(r[source + "_yaw"]) - float(r["cmd_yaw"]), math.tau))
            x, y, yaw = (float(samples[0]["cmd_" + axis]) for axis in ("x", "y", "yaw"))
            max_xy = max(map(math.hypot, dx, dy))
            max_turn = math.degrees(max(map(abs, turns)))
            print(f"{phase:13} {source:9} {len(samples):4d} {x + median(dx):7.3f} {y + median(dy):7.3f}"
                  f" {math.degrees(yaw + median(turns)):9.3f} {1000 * max_xy:12.4f} {max_turn:14.5f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+")
    args = parser.parse_args()
    trials = []
    for path in args.csv:
        print(path)
        with open(path, newline="", encoding="utf-8") as stream:
            trials.append(list(csv.DictReader(stream)))
        summarize(trials[-1])
    compare(trials)
