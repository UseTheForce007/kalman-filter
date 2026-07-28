import sys

import matplotlib.pyplot as plt
import pandas as pd

csv_path = sys.argv[1] if len(sys.argv) > 1 else "ekf_output.csv"

ekf = pd.read_csv(csv_path)

plt.figure(figsize=(8, 8))
plt.plot(ekf["x"], ekf["y"], label="EKF estimate", lw=0.8, color="blue")
plt.xlabel("x")
plt.ylabel("y")
plt.title("Estimated trajectory")
plt.legend()
plt.axis("equal")
plt.grid(True, alpha=0.3)
plt.savefig("ekf_estimated.png", dpi=150)
print("Saved ekf_estimated.png")