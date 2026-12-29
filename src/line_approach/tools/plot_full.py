#!/usr/bin/env python3
"""Plot one full mission. Usage: plot_full.py TRACE.csv POINTS.yaml OUT.png"""
import csv
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

INK, MUTED, GRID, BLUE, ORANGE = "#191919", "#666666", "#e6e6e6", "#257de0", "#f47230"
with open(sys.argv[1], newline="") as stream:
    rows = list(csv.DictReader(stream))[::5]
route = yaml.safe_load(open(sys.argv[2]))["test1"]
col = lambda k: [float(r[k]) for r in rows]
t, x, y, z, gap, owner = col("t"), col("px"), col("py"), col("pz"), col("gap"), [r["source"] for r in rows]

# Top view in wire coordinates: u along the wire, w away from the track.
(gx, gy, _), (ex, ey, _), (sx, sy, _) = route
yaw = math.atan2(sy - ey, sx - ex)
turn = lambda a, b: (a * math.cos(yaw) + b * math.sin(yaw), -a * math.sin(yaw) + b * math.cos(yaw))
u, w = zip(*(turn(a, b) for a, b in zip(x, y)))
trunk = turn((gx + ex) / 2, (gy + ey) / 2)

fig, axes = plt.subplots(3, 1, figsize=(10, 10.5), gridspec_kw={"height_ratios": [1.1, 1, 1.2]})
fig.patch.set_facecolor("white")
for ax, title in zip(axes, ["Height above ground (m)", "Gap, robot top to wire (m)",
                            "Top view: along the wire (m) and away from the track (m)"]):
    ax.set_title(title, loc="left", color=INK, fontsize=11, pad=8)
    ax.grid(axis="y", color=GRID, lw=1)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, colors=MUTED, labelsize=9)
    for edge in ax.spines.values():
        edge.set_visible(False)


def limit(ax, value, text):
    ax.axhline(value, color=MUTED, lw=1.5, dashes=(4, 2.7), zorder=1)
    ax.annotate(text, (1, value), xycoords=("axes fraction", "data"), xytext=(6, 0),
                textcoords="offset points", va="center", color=MUTED, fontsize=9)


axes[0].plot(t, z, color=BLUE, lw=2)
axes[1].plot(t, gap, color=BLUE, lw=2)
active = [i for i, s in enumerate(owner) if s == "approach"]
start, end = t[active[0]], t[active[-1]]
for ax in axes[:2]:
    ax.axvspan(start, end, color=ORANGE, alpha=0.12, lw=0)
    ax.set_xlim(0, t[-1])
    ax.set_ylim(0, None)
axes[0].annotate("line_approach in control", ((start + end) / 2, 0.4), ha="center", color=MUTED, fontsize=9)
limit(axes[1], 1.0, "target 1.0 m")
limit(axes[1], 0.6, "minimum 0.6 m")
axes[1].set_xlabel("Time (s)", color=MUTED, fontsize=10)

ax = axes[2]
split = active[0]
ax.plot(u[:split], w[:split], color=BLUE, lw=2, label="outbound")
ax.plot(u[active[-1]:], w[active[-1]:], color=ORANGE, lw=2, label="return")
ax.add_patch(plt.Circle(trunk, 0.15, color=INK))
ax.annotate("trunk", trunk, xytext=(0, 9), textcoords="offset points", ha="center", color=MUTED, fontsize=9)
ax.axhline(0, color=MUTED, lw=1.5)
ax.annotate("wire", (1, 0), xycoords=("axes fraction", "data"), xytext=(6, 0), textcoords="offset points",
            va="center", color=MUTED, fontsize=9)
ax.annotate("home", (u[0], w[0]), xytext=(-8, 0), textcoords="offset points", ha="right", va="center",
            color=MUTED, fontsize=9)
ax.set_aspect("equal", adjustable="datalim")
ax.legend(loc="lower right", bbox_to_anchor=(1, 1), frameon=False, fontsize=9, ncol=2)
fig.suptitle("Simulated full mission", x=0.07, ha="left", color=INK, fontsize=14, weight="bold")
fig.subplots_adjust(left=0.07, right=0.88, top=0.92, bottom=0.05, hspace=0.35)
fig.savefig(sys.argv[3], dpi=130)
