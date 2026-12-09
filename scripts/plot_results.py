#!/usr/bin/env python3
"""Plot the CSV that hello_node prints.

Usage: python3 plot_results.py run.csv tracking.png
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")  # draw to a file, no window needed
import matplotlib.pyplot as plt

in_path, out_path = sys.argv[1], sys.argv[2]

time, angle, torque, target = [], [], [], []
with open(in_path) as f:
    for row in csv.DictReader(f):
        time.append(float(row["time"]))
        angle.append(float(row["angle"]))
        torque.append(float(row["torque"]))
        target.append(float(row["target"]))

fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True,
                                  gridspec_kw={"height_ratios": [1.6, 1]})

top.plot(time, target, "--", color="gray", label="target")
top.plot(time, angle, color="tab:blue", linewidth=2, label="knee angle")
top.set_ylabel("Knee angle (deg)")
top.set_title("Simulated knee following a moving target")
top.legend(loc="upper left")
top.grid(alpha=0.3)

bottom.plot(time, torque, color="tab:orange", linewidth=2)
bottom.axhline(300, linestyle=":", color="tab:red", label="torque limit")
bottom.axhline(-300, linestyle=":", color="tab:red")
bottom.set_ylim(-360, 360)
bottom.set_ylabel("Torque (arb. units)")
bottom.set_xlabel("Time (s)")
bottom.legend(loc="upper right")
bottom.grid(alpha=0.3)

fig.tight_layout()
fig.savefig(out_path, dpi=150)
print("saved", out_path)
