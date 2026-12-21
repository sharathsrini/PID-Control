"""Plots the offline PID runs and writes results/summary.md."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

runs = {"pid": ("P + I + D (repo gains)", "#3fb950"), "pd": ("P + D", "#58a6ff"), "p": ("P only", "#f85149")}
data = {k: pd.read_csv(f"results/run_{k}.csv") for k in runs}

fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6), dpi=140, gridspec_kw={"width_ratios": [1, 1.4]})
fig.patch.set_facecolor("#0d1117")
th = np.linspace(-np.pi / 2, 0, 60)
road_x = np.r_[np.linspace(0, 60, 20), 60 + 80 * np.cos(th), np.full(20, 140)]
road_y = np.r_[np.zeros(20), 80 + 80 * np.sin(th), np.linspace(80, 260, 20)]
a1.plot(road_x, road_y, color="#30363d", lw=10, solid_capstyle="round", label="road")
for k, (lab, c) in runs.items():
    d = data[k]; a1.plot(d.x, d.y, color=c, lw=1.4, label=lab)
    a2.plot(d.t, d.cte, color=c, lw=1.4, label=lab)
a1.set_aspect("equal"); a1.set_title("Path", color="#c9d1d9", fontsize=10)
a2.axhline(0, color="#30363d"); a2.set_ylim(-3, 3)
a2.set_xlabel("time (s)", color="#c9d1d9"); a2.set_ylabel("cross-track error (m)", color="#c9d1d9")
a2.set_title("Cross-track error", color="#c9d1d9", fontsize=10)
for ax in (a1, a2):
    ax.set_facecolor("#0d1117"); ax.tick_params(colors="#8b949e")
    for s in ax.spines.values(): s.set_color("#30363d")
a2.legend(facecolor="#161b22", edgecolor="#30363d", labelcolor="#c9d1d9", fontsize=8, loc="upper right")
fig.tight_layout(); fig.savefig("results/pid_response.png")

rows = []
for k, (lab, _) in runs.items():
    s = data[k][data[k].t > 5]
    rows.append((lab, np.sqrt((s.cte ** 2).mean()), s.cte.abs().max()))
speed = data["pid"].speed_mph.iloc[-1]
with open("results/summary.md", "w") as f:
    f.write("| Steering gains | CTE RMSE (m) | Worst CTE (m) |\n|---|---|---|\n")
    for lab, r, m in rows:
        f.write(f"| {lab} | {r:.3f} | {m:.3f} |\n")
    f.write(f"\nSpeed settles at {speed:.1f} mph against a 30 mph target. Errors are measured after the first 5 s.\n")
print(open("results/summary.md").read())
sys.exit(0 if rows[0][1] < 0.5 and rows[0][2] < 1.0 else 1)
