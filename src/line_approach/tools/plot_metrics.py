#!/usr/bin/env python3
"""Render a plot from the two summary CSVs produced by tools/verify.sh."""
from pathlib import Path
import argparse
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser()
parser.add_argument("folder", type=Path)
args = parser.parse_args()
fig, axes = plt.subplots(1, 3, figsize=(12, 4.4))
fig.patch.set_facecolor("#f5f8fa")
for mode, color, marker in [("lidar", "#475773", "s"), ("fusion", "#008979", "o")]:
    with (args.folder / (mode + ".csv")).open(newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["gap_m"] != "ALL"]
    for ax, col, factor, label in zip(
            axes, ["p95_abs_lateral_m", "p95_abs_gap_m", "p95_ms"], [1000, 1000, 1],
            ["Lateral error (mm)", "Vertical gap error (mm)", "Perception time (ms)"]):
        x = [float(r["gap_m"]) for r in rows]
        y = [factor * float(r[col]) for r in rows]
        ax.plot(x, y, marker=marker, ms=5, color=color, lw=2, label=mode)
        ax.set_title(label, loc="left", color="#183449", weight="bold", size=11, pad=11)
        ax.grid(axis="y", color="#e3e8ec")
        peak = max(max(line.get_ydata()) for line in ax.lines)
        ax.set_ylim(0, 1.12 * peak)
        ax.set_xlabel("True gap (m)", color="#35536b", fontsize=10)
        ax.set_xticks(x)
        ax.tick_params(length=0, pad=5, colors="#35536b", labelsize=9)
        for edge in ax.spines.values():
            edge.set_visible(False)

fig.text(.055, .922, "Wire perception   /   synthetic benchmark", fontsize=17,
         weight="bold", color="#183449")
fig.text(.055, .855, "95th percentile   |   720 frames per bin   |   pose errors on confirmed frames only",
         fontsize=10, color="#466479")
axes[-1].legend(loc="lower left", frameon=False, fontsize=9)
fig.text(.055, .035, "Color verification is gated by the estimated gap (< 2 m).   Timing excludes I/O and scene generation.",
         fontsize=9, color="#466479")
fig.subplots_adjust(left=.055, right=.98, bottom=.21, top=.705, wspace=.25)
fig.savefig(args.folder / "metrics.png", dpi=135, facecolor=fig.get_facecolor())
