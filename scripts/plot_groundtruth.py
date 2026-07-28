import sys

import matplotlib.pyplot as plt
import pandas as pd

dataset_path = sys.argv[1] if len(sys.argv) > 1 else "data/MRCLAM_Dataset9"
robot_id = int(sys.argv[2]) if len(sys.argv) > 2 else 1

gt = pd.read_csv(
    f"{dataset_path}/Robot{robot_id}_Groundtruth.dat",
    sep=r"\s+",
    comment="#",
    header=None,
    names=["time", "x", "y", "theta"],
)

plt.figure(figsize=(8, 8))
plt.plot(gt["x"], gt["y"], label="Ground truth", lw=0.8, color="orange")
plt.xlabel("x")
plt.ylabel("y")
plt.title("Ground truth trajectory")
plt.legend()
plt.axis("equal")
plt.grid(True, alpha=0.3)
plt.savefig("ekf_groundtruth.png", dpi=150)
print("Saved ekf_groundtruth.png")