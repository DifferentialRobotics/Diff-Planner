#!/usr/bin/env python3
"""Validate labelled synthetic rosbag outputs without a ROS master."""
import csv
import math
import sys

for path, vision in [(sys.argv[1], True), (sys.argv[2], False)]:
    with open(path, newline="") as fp:
        rows = list(csv.DictReader(fp))
    expected = ["tracking"] * 2 + ["confirmed"] * 5
    expected.append("inconsistent" if vision else "confirmed")
    if [r["status"] for r in rows] != expected:
        raise ValueError(f"unexpected state sequence in {path}")
    for row in rows:
        if (int(row["vision_support"]) > 0) != vision:
            raise ValueError("incorrect visual participation")
        for key, truth in [("lateral_m", .15), ("gap_m", 1.5), ("yaw_error_rad", 0)]:
            v = float(row[key])
            if row["status"] == "confirmed":
                if not math.isfinite(v) or abs(v - truth) > .01:
                    raise ValueError(f"{key} outside smoke tolerance")
            elif not math.isnan(v):
                raise ValueError("unconfirmed observation leaked a pose")
    print(f"PASS {path} ({len(rows)} frames), last state {expected[-1]}")
