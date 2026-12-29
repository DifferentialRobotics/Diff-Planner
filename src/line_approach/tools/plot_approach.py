#!/usr/bin/env python3
"""Plot runs from an approach_sim trace. Usage: plot_approach.py TRACE.csv OUT.png [SCENARIO SEED]"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, MUTED, GRID, BLUE, ORANGE = "#191919", "#666666", "#e6e6e6", "#257de0", "#f47230"
source, output = sys.argv[1:3]
scenario, seed = (sys.argv[3], sys.argv[4]) if len(sys.argv) > 4 else ("nominal", "1")
with open(source, newline="") as stream:
    rows = [r for r in csv.DictReader(stream) if r["scenario"] == scenario and r["seed"] == seed]
rows = [r for r in rows if r["phase"] != "done"]  # the planner flies again after that
if not rows:
    sys.exit("no such run")
t = [float(r["t"]) for r in rows]
gap = [float(r["gap"]) for r in rows]
lateral = [100 * float(r["lateral"]) for r in rows]
command = [float(r["vz"]) for r in rows]
span = 10  # 0.1 s difference of the true gap
speed = [(gap[max(i - span, 0)] - gap[i]) / (0.01 * span) for i in range(len(gap))]

fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
fig.patch.set_facecolor("white")


def limit(ax, y, text):
    ax.axhline(y, color=MUTED, lw=1.5, dashes=(4, 2.7), zorder=1)
    ax.annotate(text, (1, y), xycoords=("axes fraction", "data"), xytext=(6, 0),
                textcoords="offset points", va="center", color=MUTED, fontsize=9)


axes[0].plot(t, gap, color=BLUE, lw=2)
axes[0].set_ylim(0, 3.4)
limit(axes[0], 1.0, "target 1.0 m")
limit(axes[0], 0.6, "minimum 0.6 m")
axes[1].plot(t, lateral, color=BLUE, lw=2)
limit(axes[1], 5, "+5 cm")
limit(axes[1], -5, "-5 cm")
axes[2].plot(t, speed, color=BLUE, lw=2, label="vehicle")
axes[2].plot(t, command, color=ORANGE, lw=2, label="command")
reach = 1.15 * max(0.31, max(map(abs, speed)))
axes[2].set_ylim(-reach, reach)
limit(axes[2], 0.3, "+0.3 m/s")
limit(axes[2], -0.3, "-0.3 m/s")
axes[2].legend(loc="lower right", bbox_to_anchor=(1, 1), frameon=False, fontsize=9, ncol=2)
for ax, title in zip(axes, ["True gap, robot top to wire (m)", "True lateral offset (cm)",
                            "Vertical speed, up positive (m/s)"]):
    ax.set_title(title, loc="left", color=INK, fontsize=11, pad=8)
    ax.grid(axis="y", color=GRID, lw=1)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, colors=MUTED, labelsize=9)
    ax.margins(x=0)
    for edge in ax.spines.values():
        edge.set_visible(False)
axes[2].set_xlabel("Time (s)", color=MUTED, fontsize=10)
start, x_end = 0, t[-1]
for i in range(1, len(rows) + 1):
    if i == len(rows) or rows[i]["phase"] != rows[start]["phase"]:
        if start:
            for ax in axes:
                ax.axvline(t[start], color=GRID, lw=1, zorder=0)
        end = t[min(i, len(rows) - 1)]
        if end - t[start] > 0.055 * x_end:
            axes[0].annotate(rows[start]["phase"], ((t[start] + end) / 2, 3.2), ha="center",
                             color=MUTED, fontsize=9)
        start = i
fig.suptitle(f"Simulated approach: {scenario}, seed {seed}", x=0.07, ha="left", color=INK,
             fontsize=14, weight="bold")
fig.subplots_adjust(left=0.07, right=0.88, top=0.9, bottom=0.07, hspace=0.32)
fig.savefig(output, dpi=130)
