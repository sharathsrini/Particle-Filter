"""Plots the offline particle filter run and writes results/summary.md."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

d = pd.read_csv("results/pf_run.csv")
lm = np.loadtxt("data/map_data.txt")
stats = dict(l.split() for l in open("results/errors.txt") if l.strip())

fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.4), dpi=140, gridspec_kw={"height_ratios": [1.5, 1]})
fig.patch.set_facecolor("#0d1117")
a1.scatter(lm[:, 0], lm[:, 1], marker="^", s=28, color="#d29922", label="landmarks")
a1.plot(d.gt_x, d.gt_y, color="#8b949e", lw=3, label="ground truth")
a1.plot(d.pf_x, d.pf_y, color="#3fb950", lw=1.2, label="best particle")
a1.set_aspect("equal"); a1.set_title("Car on the landmark map", color="#c9d1d9", fontsize=10)
pos_err = np.hypot(d.err_x, d.err_y)
a2.plot(d.t, pos_err, color="#3fb950", lw=1.2, label="position error (m)")
a2.plot(d.t, d.err_theta * 10, color="#58a6ff", lw=1.0, label="yaw error × 10 (rad)")
a2.axhline(1.0, color="#f85149", lw=1, ls="--", label="1 m limit")
a2.set_xlabel("time (s)", color="#c9d1d9"); a2.set_ylim(0, 1.2)
for ax in (a1, a2):
    ax.set_facecolor("#0d1117"); ax.tick_params(colors="#8b949e")
    for s in ax.spines.values(): s.set_color("#30363d")
    ax.legend(facecolor="#161b22", edgecolor="#30363d", labelcolor="#c9d1d9", fontsize=7, loc="upper right")
fig.tight_layout(); fig.savefig("results/pf_run.png")

limits = {"max_err_x": 1.0, "max_err_y": 1.0, "max_err_yaw": 0.05}
with open("results/summary.md", "w") as f:
    f.write("| Error of the best particle | Value | Limit |\n|---|---|---|\n")
    f.write(f"| Worst x | {float(stats['max_err_x']):.3f} m | {limits['max_err_x']} m |\n")
    f.write(f"| Worst y | {float(stats['max_err_y']):.3f} m | {limits['max_err_y']} m |\n")
    f.write(f"| Worst yaw | {float(stats['max_err_yaw']):.4f} rad | {limits['max_err_yaw']} rad |\n")
    f.write(f"| Mean position | {float(stats['mean_pos_err']):.3f} m | |\n")
    f.write(f"\n{stats['steps']} steps of 0.1 s, 100 particles, two laps.\n")
print(open("results/summary.md").read())
sys.exit(0 if all(float(stats[k]) < v for k, v in limits.items()) else 1)
