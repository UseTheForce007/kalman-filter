Timeline & root causes

1) Measurements ignored due to barcode mapping bug
   - Symptom: EKF relied almost entirely on odometry and drifted; estimates were far from ground truth (RMSE x~1.27 m, y~1.01 m).
   - Cause: Barcodes.dat lines are "Subject#  Barcode#" but parser constructed a map using subject->barcode. Measurements report barcode values; code looked up measurement value directly as key and failed.
   - Fix: src/parser.cpp now maps barcode -> subject (swap the assignment). This lets measurements resolve to landmark IDs.

2) Missing-landmark iterator / silent invalid updates
   - Symptom: Large, infrequent jumps in the estimate and runtime warnings.
   - Cause: EKF::update assumed the landmark id existed and dereferenced the iterator without checking.
   - Fix: src/ekf.cpp now checks iterator == landmarks.end() and skips the update with a warning if missing. Also added #include <iostream> for logging.

3) Outlier measurements occasionally created large innovations
   - Symptom: A small number of measurements had very large residuals (bearing up to ~1.65 rad) and caused transient deviations.
   - Fix: Implemented Mahalanobis gating in EKF::update. Innovations with d2 > 11.8 (chi-square 2 DOF, ~99.7%) are rejected.

Diagnostics and tools added

- scripts/plot_residuals.py: computes measurement residuals and writes plots (res_range_hist.png, res_bearing_hist.png, residuals_ts.png, traj_overlay.png). Use:
    chmod +x scripts/plot_residuals.py
    python3 scripts/plot_residuals.py

Key verification numbers (measured after fixes):
  - RMSE x = 0.2314 m
  - RMSE y = 0.1702 m
  - RMSE theta = 0.2018 rad

Files changed

- src/parser.cpp — barcode -> subject mapping fix
- src/ekf.cpp — missing-iterator guard, logging, Mahalanobis gating, include <iostream>
- scripts/plot_residuals.py — new diagnostic/plotting script


