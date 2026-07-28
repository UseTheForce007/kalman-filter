#include "ekf.h"
#include <algorithm>
#include <cmath>
#include <iostream>

static double normalizeAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

EKF::EKF(double init_x, double init_y, double init_theta, double t0,
         const Eigen::Matrix3d &Q,
         const Eigen::Matrix2d &R)
    : t_(t0), x_(init_x, init_y, init_theta), Q_(Q), R_(R) {
  P_.setZero();
  P_(0, 0) = 0.1;
  P_(1, 1) = 0.1;
  P_(2, 2) = 0.05;
}

void EKF::predict(double v, double omega, double dt) {
  double theta = x_(2);
  double c = std::cos(theta);
  double s = std::sin(theta);

  x_(0) += v * c * dt;
  x_(1) += v * s * dt;
  x_(2) += omega * dt;

  Eigen::Matrix3d F;
  F.setIdentity();
  F(0, 2) = -v * s * dt;
  F(1, 2) =  v * c * dt;

  P_ = F * P_ * F.transpose() + Q_;
}

void EKF::update(int landmark_id, double range, double bearing,
                 const std::vector<Landmark> &landmarks) {
  auto it = std::find_if(landmarks.begin(), landmarks.end(),
                         [landmark_id](const Landmark &lm) {
                           return lm.id == landmark_id;
                         });

  if (it == landmarks.end()) {
    std::cerr << "Warning: landmark id " << landmark_id << " not found. Skipping update.\n";
    return;
  }

  double dx = it->x - x_(0);
  double dy = it->y - x_(1);
  double r = std::sqrt(dx * dx + dy * dy);

  double pred_range = r;
  double pred_bearing = std::atan2(dy, dx) - x_(2);

  Eigen::Vector2d y;
  y << range - pred_range,
       normalizeAngle(bearing - pred_bearing);

  Eigen::Matrix<double, 2, 3> H;
  double r2 = r * r;
  H << -dx / r, -dy / r, 0,
        dy / r2, -dx / r2, -1;

  Eigen::Matrix2d S = H * P_ * H.transpose() + R_;

  // Mahalanobis gating: reject measurements with large normalized innovation
  const double gate_threshold = 11.8; // chi-square(2 dof) ~11.83 for 99.7% (~3-sigma)
  double d2 = (y.transpose() * S.inverse() * y)(0,0);
  if (d2 > gate_threshold) {
    std::cerr << "Mahalanobis gating: rejecting measurement for landmark " << landmark_id
              << " (d2=" << d2 << ")\n";
    return;
  }

  Eigen::Matrix<double, 3, 2> K = P_ * H.transpose() * S.inverse();

  x_ += K * y;
  P_ = (Eigen::Matrix3d::Identity() - K * H) * P_;
}

Estimate EKF::estimate() const {
  return {t_, x_(0), x_(1), normalizeAngle(x_(2))};
}