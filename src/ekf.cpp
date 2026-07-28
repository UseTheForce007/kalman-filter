#include "ekf.h"

EKF::EKF(double init_x, double init_y, double init_theta, double t0)
    : t_(t0)
    , x_(init_x, init_y, init_theta)
{
    P_.setZero();
    P_(0, 0) = 0.1;
    P_(1, 1) = 0.1;
    P_(2, 2) = 0.05;
}

void EKF::predict(double v, double omega, double dt) {
}

void EKF::update(int landmark_id, double range, double bearing,
                 const std::vector<Landmark>& landmarks) {
}

Estimate EKF::estimate() const {
    return {t_, x_(0), x_(1), x_(2)};
}