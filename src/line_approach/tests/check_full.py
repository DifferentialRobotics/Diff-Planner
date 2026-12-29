#!/usr/bin/env python3
"""Recompute the full-mission criteria from the traces, independently of ros_sim.
Usage: check_full.py [--campaign FIRST_SEED] MISSION_DIR [...]
Each folder holds trace.csv, commands.csv and approach.yaml. Campaigns also need result.csv."""
import argparse
import csv
import math
import os
import sys
from itertools import groupby

APPROACH = ["search", "align", "ascend", "hover", "retreat"]
SOURCES = ["none", "planner", "none", "approach", "none", "planner", "none"]


def vector(path, key):
    line = [s for s in open(path) if s.startswith(key + ":")][-1]
    return [float(x) for x in line.split("[")[1].split("]")[0].split(",")]


def audit(folder):
    errors, worst = [], {}
    with open(os.path.join(folder, "trace.csv"), newline="") as stream:
        rows = list(csv.DictReader(stream))
    text = {k: [r[k] for r in rows] for k in ("phase", "source")}
    num = {k: [float(r[k]) for r in rows] for k in rows[0] if k not in text}
    if any(not math.isfinite(x) for values in num.values() for x in values):
        raise ValueError("non-finite trace")
    n = len(rows)

    def limit(name, value, bound, over=True):
        worst[name] = value
        if not (value <= bound if over else value >= bound):
            errors.append(f"{name} {value:.4f}")

    # The whole mission happened, in order, from the ground to the ground.
    phases = [k for k, _ in groupby(text["phase"]) if k not in ("idle", "done")]
    if phases != APPROACH: errors.append("phases " + ">".join(phases))
    sources = [k for k, _ in groupby(text["source"])]
    if sources != SOURCES: errors.append("sources " + ">".join(sources))
    armed = [k for k, _ in groupby(num["armed"])]
    if armed != [0, 1, 0] or num["pz"][0] != 0 or num["pz"][-1] != 0: errors.append("not ground to ground")
    away = max(math.hypot(x - num["px"][0], y - num["py"][0]) for x, y in zip(num["px"], num["py"]))
    limit("transit_m", away, 5, over=False)
    limit("home_m", math.hypot(num["px"][-1] - num["px"][0], num["py"][-1] - num["py"][0]), 0.35)

    limit("min_gap_m", min(num["gap"]), 0.6, over=False)
    config = os.path.join(folder, "approach.yaml")
    q, normal = vector(config, "fence_point"), vector(config, "fence_normal")
    limit("fence_m", min((x - q[0]) * normal[0] + (y - q[1]) * normal[1]
                         for x, y in zip(num["px"], num["py"])), 0, over=False)

    # Hover accuracy, and true vertical speed over 40 ms from the geometry.
    hover = [i for i in range(n) if text["phase"][i] == "hover"]
    settled = [i for i in hover if num["t"][i] > num["t"][hover[0]] + 5] if hover else []
    if len(settled) < 500: errors.append("hover too short")
    else:
        for key, actual in (("hover_lateral_m", max(abs(num["lateral"][i]) for i in settled)),
                            ("hover_gap_m", max(abs(num["gap"][i] - 1.0) for i in settled))):
            worst[key] = actual
            if actual >= 0.05:
                errors.append(f"{key} {actual:.4f}")
    climb = up = 0
    for i in range(4, n):
        dt = num["t"][i] - num["t"][i - 4]
        if text["phase"][i] in APPROACH and text["phase"][i - 4] in APPROACH and dt > 0.03:
            rise = (num["pz"][i] - num["pz"][i - 4]) / dt
            climb = max(climb, abs(rise))
            if num["gap"][i] < 2.0: up = max(up, rise)
    limit("climb_mps", climb, 0.3)
    limit("final_climb_mps", up, 0.1)

    # Commands: one entry per new time stamp.
    cmd = [i for i in range(1, n) if num["stamp"][i] != num["stamp"][i - 1]]
    accel = jump = yaw_jump = first = first_yaw = 0
    for a, b in zip([None] + cmd, cmd):
        dt = num["stamp"][b] - num["stamp"][a] if a is not None else 1
        if dt > 0.3 or a is None:  # a source takes over from px4ctrl's own hover
            first = max(first, math.dist([num["cmd_p" + c][b] for c in "xyz"], [num["p" + c][b] for c in "xyz"]))
            first_yaw = max(first_yaw, abs(math.remainder(num["cmd_yaw"][b] - num["yaw"][b], 2 * math.pi)))
            continue
    # Between every two setpoints that reached px4ctrl. The trace would skip some when the test machine
    # stalls: the simulated clock then stands still while the nodes keep their own steady time.
    with open(os.path.join(folder, "commands.csv"), newline="") as stream:
        sent = list(csv.DictReader(stream))
    if not any(r["source"] == "approach" for r in sent) or not any(r["source"] == "planner" for r in sent):
        raise ValueError("incomplete command stream")
    if any(not math.isfinite(float(v)) for r in sent for k, v in r.items() if k != "source"):
        raise ValueError("non-finite command")
    resumed = None
    for a, b in zip([None] + sent, sent):
        if a is None or float(b["t"]) - float(a["t"]) > 0.3:
            resumed = float(b["t"])
            continue
        approach = a["source"] == b["source"] == "approach"
        if approach or (b["step"] == "7" and float(b["t"]) < resumed + 5):
            v = max(math.hypot(*(float(r["v" + c]) for c in "xyz")) for r in (a, b))
            step = math.dist(*([float(r["p" + c]) for c in "xyz"] for r in (a, b)))
            jump = max(jump, step - v * max(0.0, float(b["stamp"]) - float(a["stamp"])))
        if approach:
            yaw_jump = max(yaw_jump, abs(math.remainder(float(b["yaw"]) - float(a["yaw"]), 2 * math.pi)))
    steady = [i for i in cmd if text["source"][i] == "approach" and text["phase"][i] in APPROACH]
    if len(steady) <= 20:
        raise ValueError("insufficient samples to measure acceleration")
    for a, b in zip(steady, steady[20:]):  # over 0.2 s, so that delivery jitter averages out
        dv = math.dist(*([num["cmd_v" + c][i] for c in "xyz"] for i in (a, b)))
        accel = max(accel, dv / (num["stamp"][b] - num["stamp"][a]))
    limit("command_accel", accel, 0.30)
    limit("handover_jump_m", jump, 0.006)
    limit("yaw_jump_rad", yaw_jump, 0.02)
    limit("first_offset_m", first, 0.10)
    limit("first_yaw_rad", first_yaw, 0.05)
    return errors, worst


def check_campaign(folders, first):
    """Match every requested seed to a unique completed mission, including its sensor mode."""
    expected = {f"full-{s}-{'true' if s % 2 == 0 else 'false'}": s for s in range(first, first + 20)}
    if sorted(os.path.basename(os.path.normpath(f)) for f in folders) != sorted(expected):
        raise ValueError("expected exactly 20 consecutive missions with alternating vision")
    for folder in folders:
        seed = expected[os.path.basename(os.path.normpath(folder))]
        with open(os.path.join(folder, "result.csv"), newline="") as stream:
            row, = csv.reader(stream)
        if (len(row) != 34 or row[:6] != ["full", str(seed), str(1 - seed % 2), "1", "", "finished"]
                or row[-2:] != ["0", "2"]):
            raise ValueError(f"seed {seed}: failed, retriggered or mismatched mission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign", type=int, metavar="FIRST_SEED")
    parser.add_argument("--csv", help="write the individual trace measurements")
    parser.add_argument("folders", nargs="+")
    args = parser.parse_args()
    failed_campaign = False
    if args.campaign is not None:
        try:
            check_campaign(args.folders, args.campaign)
        except (OSError, ValueError) as e:
            print(f"campaign FAIL: {e}")
            failed_campaign = True
    bad, table, summaries = 0, {}, []
    for folder in args.folders:
        try:
            errors, worst = audit(folder)
        except (OSError, IndexError, KeyError, ValueError, TypeError, ZeroDivisionError) as e:
            errors, worst = [f"unreadable: {e}"], {}
        bad += bool(errors)
        name = os.path.basename(os.path.normpath(folder))
        print(name, "FAIL " + "; ".join(errors) if errors else "pass")
        summaries.append(dict(mission=name, errors="; ".join(errors), **worst))
        for k, v in worst.items():
            table.setdefault(k, []).append(v)
    if args.csv:
        with open(args.csv, "w", newline="") as stream:
            writer = csv.DictWriter(stream, ["mission", "errors", *table], lineterminator="\n")
            writer.writeheader()
            writer.writerows(summaries)
    for k, v in table.items():
        print(f"  {k:<18} {min(v):8.4f} .. {max(v):8.4f}")
    total = len(args.folders)
    print(f"independent full-mission audit: {total - bad}/{total} pass")
    return failed_campaign or bad != 0 or total == 0


if __name__ == "__main__":
    sys.exit(main())
