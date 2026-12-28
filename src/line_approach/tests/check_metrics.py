#!/usr/bin/env python3
"""Independent CSV audit. Run after tools/verify.sh with the printed work directory."""
import csv
import math
from collections import Counter
from pathlib import Path
import sys


def load(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def require(ok, label):
    if not ok:
        raise ValueError(label)


def p95(series):
    return sorted(series)[math.ceil(.95 * len(series)) - 1]


def check(folder, mode, count=4320, recall=.95):
    rows = load(folder / (mode + "-frames.csv"))
    summary = load(folder / (mode + ".csv"))
    require(len(rows) == count and len(summary) == 7, "incomplete benchmark")
    require(len({(r["seed"], r["stamp"], r["true_gap_m"]) for r in rows}) == len(rows),
            "duplicate example")
    for entry in summary:
        group = [r for r in rows if entry["gap_m"] == "ALL"
                 or float(r["true_gap_m"]) == float(entry["gap_m"])]
        require(len(group) == int(entry["frames"]), "frame count")
        measured = [r for r in group if r["status"] == "confirmed"]
        for row in group:
            if row["status"] != "confirmed":
                require(all(math.isnan(float(row[k])) for k in
                            ["foot_x", "foot_y", "foot_z", "gap_m", "lateral_m", "yaw_error_rad"]),
                        "unconfirmed pose")
        dy = [abs(float(r["lateral_m"]) - float(r["true_lateral_m"])) for r in measured]
        dz = [abs(float(r["gap_m"]) - float(r["true_gap_m"])) for r in measured]
        da = [abs(math.degrees(math.remainder(float(r["yaw_error_rad"]) -
                                            float(r["true_yaw_error_rad"]), math.pi))) for r in measured]
        # Independent tighter geometric check on every confirmed example.
        require(max(dy) < .05 and max(dz) < .05 and max(da) < 3, "pose tolerance")
        require(len(measured) == int(entry["correct"]) and len(measured) >= recall * len(group),
                "selection or recall")
        for key, series in [("p95_abs_lateral_m", dy), ("p95_abs_gap_m", dz),
                            ("p95_abs_yaw_deg", da), ("p95_ms", [float(r["core_ms"]) for r in group])]:
            require(abs(p95(series) - float(entry[key])) < 0.00000051, key)
        visual = sum(math.isfinite(float(r["vision_ms"])) for r in group)
        require(visual == int(entry["vision_frames"]), "image usage")
        if mode == "lidar":
            require(visual == 0, "unexpected image dependency")
        if entry["gap_m"] == "ALL":
            print(mode, dict(Counter(r["status"] for r in rows)),
                  f"max abs errors (confirmed) = {max(dy):.6f} m lateral, "
                  f"{max(dz):.6f} m gap, {max(da):.6f} deg")
    return [(r["seed"], r["stamp"], r["true_lateral_m"], r["true_gap_m"],
             r["true_yaw_error_rad"]) for r in rows]


if __name__ == "__main__":
    work = Path(sys.argv[1])
    require(check(work, "fusion") == check(work, "lidar"), "benchmark inputs not paired")
    # Sparse runs: verify the arithmetic and every pose. Recall is reported, not required.
    for name in ("mid360", "mid360-heldout"):
        check(work, name, 21600, 0)
    print("PASS independent frame, pairing, error and percentile checks")
