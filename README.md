# kalman-filter

Implementing Kalman filter and EKF in C++ for robot localization using the [MRCLAM dataset](https://asrl.utias.utoronto.ca/datasets/mrclam/).

## Overview

This project implements an **Extended Kalman Filter (EKF)** for 2D robot localization. It processes odometry and range-bearing landmark measurements from the MRCLAM Multi-Robot Cooperative Localization and Mapping Dataset to estimate a robot's pose (x, y, θ) over time.

### Pipeline

```
MRCLAM Dataset → Parser → Event Queue → EKF (predict/update) → CSV Output → Plotting Scripts
```

### Components

- **`src/parser.cpp`**: Parses MRCLAM `.dat` files (groundtruth, odometry, measurements, barcodes, landmarks) and builds a time-sorted event queue.
- **`src/ekf.cpp`**: EKF with unicycle motion model (predict) and range-bearing landmark model (update).
- **`src/main.cpp`**: Runs the EKF on Robot 1's data, outputs estimated trajectory to `ekf_output.csv`.
- **`scripts/`**: Python scripts for plotting trajectories and creating animations.

### EKF Implementation Details

The EKF maintains a 3D state vector **x** = [x, y, θ]ᵀ with covariance **P** (3×3).

**Prediction** (unicycle model): Uses forward velocity `v` and angular velocity `ω` to propagate position and heading, with Jacobian **F** for covariance propagation: **P** = **FPF**ᵀ + **Q**

**Update** (range-bearing model): Linearizes the measurement model using Jacobian **H** (2×3) to compute Kalman gain **K** = **P·H**ᵀ(**H·P·H**ᵀ + **R**)⁻¹, then corrects state and covariance.

**Noise**: Process noise Q (σₓ=0.1, σᵧ=0.1, σθ=0.05), Measurement noise R (σᵣ=0.1, σφ=0.01).

## Building

```bash
mkdir build && cd build
cmake ..
make
```

## Usage

```bash
./kalman_example
python scripts/plot_estimated.py
python scripts/plot_groundtruth.py data/MRCLAM_Dataset9 1
python scripts/animate.py
```

## Results

![EKF Trajectory Overlay - Dataset 9, Robot 1](results/traj_overlay.png)

The trajectory overlay shows the EKF estimate (red line) compared to the groundtruth (green line) for Robot 1 in Dataset 9, plotting the x vs y coordinates over time. Generated using `scripts/plot_residuals.py` along with diagnostic plots:
- Range residuals histogram (`res_range_hist.png`)
- Bearing residuals histogram (`res_bearing_hist.png`)
- Residuals time series (`residuals_ts.png`)

After fixing the barcode mapping bug and adding Mahalanobis gating, RMSEs improved to:
- x: 0.23 m, y: 0.17 m, θ: 0.20 rad
