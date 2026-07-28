#ifndef EKF_H
#define EKF_H

#include "data_types.h"
#include <Eigen/Dense>

class EKF {
public:
    EKF(double init_x, double init_y, double init_theta, double t0,
        const Eigen::Matrix3d& Q,
        const Eigen::Matrix2d& R);

    void predict(double v, double omega, double dt);
    void update(int landmark_id, double range, double bearing,
                const std::vector<Landmark>& landmarks);

    Estimate estimate() const;

private:
    double t_;
    Eigen::Vector3d x_;
    Eigen::Matrix3d P_;
    Eigen::Matrix3d Q_;
    Eigen::Matrix2d R_;
};

#endif