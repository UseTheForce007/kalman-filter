import sys

import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
import pandas as pd

csv_path = sys.argv[1] if len(sys.argv) > 1 else "ekf_output.csv"
dataset_path = sys.argv[2] if len(sys.argv) > 2 else "data/MRCLAM_Dataset9"
robot_id = int(sys.argv[3]) if len(sys.argv) > 3 else 1

ekf = pd.read_csv(csv_path)
gt = pd.read_csv(
    f"{dataset_path}/Robot{robot_id}_Groundtruth.dat",
    sep=r"\s+",
    comment="#",
    header=None,
    names=["time", "x", "y", "theta"],
)

skip = 50
xs = ekf["x"].values[::skip]
ys = ekf["y"].values[::skip]
gt_xs = gt["x"].values[::skip]
gt_ys = gt["y"].values[::skip]
n = len(xs)

fig, ax = plt.subplots(figsize=(8, 8))
ax.set_xlabel("x")
ax.set_ylabel("y")
ax.set_title("EKF vs Ground Truth")
ax.grid(True, alpha=0.3)

(est_line,) = ax.plot([], [], label="EKF", lw=1.2, color="blue")
(gt_line,) = ax.plot([], [], label="Ground truth", lw=1.2, color="orange", ls="--")
(est_dot,) = ax.plot([], [], "o", color="blue", ms=4)
(gt_dot,) = ax.plot([], [], "o", color="orange", ms=4)
ax.legend()

xmin = min(xs.min(), gt_xs.min())
xmax = max(xs.max(), gt_xs.max())
ymin = min(ys.min(), gt_ys.min())
ymax = max(ys.max(), gt_ys.max())
margin = 3
ax.set_xlim(xmin - margin, xmax + margin)
ax.set_ylim(ymin - margin, ymax + margin)
ax.set_aspect("equal")


def animate(i):
    est_line.set_data(xs[: i + 1], ys[: i + 1])
    gt_line.set_data(gt_xs[: i + 1], gt_ys[: i + 1])
    est_dot.set_data([xs[i]], [ys[i]])
    gt_dot.set_data([gt_xs[i]], [gt_ys[i]])
    return est_line, gt_line, est_dot, gt_dot


anim = animation.FuncAnimation(fig, animate, frames=n, interval=20, blit=True)
anim.save("ekf_animation.gif", writer="pillow", fps=30)
print("Saved ekf_animation.gif")