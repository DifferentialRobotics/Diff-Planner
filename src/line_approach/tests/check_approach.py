#!/usr/bin/env python3
"""Recompute the approach criteria from trace files, independently of the C++ audit.
Usage: check_approach.py TRACE.csv [...]"""
import csv
import math
import sys
from itertools import groupby

DT, MIN_GAP, TARGET = 0.01, 0.6, 1.0
FINISHED = {"nominal", "lidar_only", "dropout_0.2s_hover", "lost_align_1.5s"}
RELEASED = {"takeover_align", "takeover_ascend", "takeover_hover", "odometry_ascend"}


def audit(name, rows):
    errors = []
    phases = [k for k, _ in groupby(r["phase"] for r in rows)]
    num = {k: [float(r[k]) for r in rows]
           for k in ("t", "px", "py", "pz", "vx", "vy", "vz", "gap", "lateral")}
    active = [r["active"] == "1" for r in rows]
    acc = step = up = climb = 0
    for i in range(1, len(rows)):
        if not (active[i] and active[i - 1]):
            continue
        dv = [num[k][i] - num[k][i - 1] for k in ("vx", "vy", "vz")]
        acc = max(acc, math.hypot(*dv) / DT)
        for p, v in (("px", "vx"), ("py", "vy"), ("pz", "vz")):
            step = max(step, abs(num[p][i] - num[p][i - 1] - num[v][i] * DT))
        # True vertical speed over 40 ms from the geometry, not from the simulator state.
        if i >= 4 and active[i - 4] and rows[i]["phase"] not in ("done", "idle"):
            rise = (num["gap"][i - 4] - num["gap"][i]) / (4 * DT)
            climb = max(climb, abs(rise))
            if num["gap"][i] < TARGET + 1:
                up = max(up, rise)
    hover = [i for i, r in enumerate(rows) if r["phase"] == "hover"]
    settled = [i for i in hover if num["t"][i] > num["t"][hover[0]] + 5] if hover else []
    if acc > 0.3 + 1e-4: errors.append(f"acceleration {acc:.4f}")
    if step > 1e-6: errors.append(f"jump {step:.2e}")
    if min(num["gap"]) < MIN_GAP: errors.append("true gap")
    if name != "gust_up_hover" and (climb > 0.302 or up > 0.102):
        errors.append(f"true speed {climb:.3f} {up:.3f}")
    if name in FINISHED:
        lat = max(abs(num["lateral"][i]) for i in settled)
        gap = max(abs(num["gap"][i] - TARGET) for i in settled)
        if lat > 0.05 or gap > 0.05: errors.append(f"hover {lat:.4f} {gap:.4f}")
    if name in RELEASED:
        first = next(i for i, r in enumerate(rows) if r["fault"] == "1")
        if any(active[first + 1:]): errors.append("published after release")
    elif phases[-1] != "done":
        errors.append("did not finish")
    if name not in FINISHED | RELEASED | {"no_line", "fence"} and "hover" in phases[phases.index("retreat"):]:
        errors.append("returned to hover")
    if name in ("no_line", "fence", "corridor_align") and "ascend" in phases:
        errors.append("climbed")
    return errors


def main():
    runs = bad = 0
    for path in sys.argv[1:]:
        with open(path, newline="") as stream:
            for (name, seed), rows in groupby(csv.DictReader(stream), lambda r: (r["scenario"], r["seed"])):
                errors = audit(name, list(rows))
                runs += 1
                if errors:
                    bad += 1
                    print(path, name, seed, *errors)
    print(f"independent approach audit: {runs - bad}/{runs} runs pass")
    return bad != 0 or runs == 0


if __name__ == "__main__":
    sys.exit(main())
