#include "ekf.h"
#include "parser.h"
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>

int main() {
  Dataset ds = loadDataset("data/MRCLAM_Dataset9");

  int robot_id = 1;
  auto &robot = ds.robots.at(robot_id);
  auto events = buildEventQueue(robot);

  if (events.empty()) return 1;

  double t0 = getTime(events.front());

  auto gt_it = std::upper_bound(
      robot.groundtruth.begin(), robot.groundtruth.end(), t0,
      [](double t, const Groundtruth &g) { return t < g.time; });
  if (gt_it != robot.groundtruth.begin()) --gt_it;
  const auto &gt0 = *gt_it;

  Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();
  Q(0, 0) = 0.1;
  Q(1, 1) = 0.1;
  Q(2, 2) = 0.05;

  Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
  R(0, 0) = 0.1;
  R(1, 1) = 0.01;

  EKF ekf(gt0.x, gt0.y, gt0.theta, t0, Q, R);

  std::ofstream csv("ekf_output.csv");
  csv << std::fixed << std::setprecision(6);
  csv << "time,type,x,y,theta\n";

  csv << t0 << ",init," << gt0.x << "," << gt0.y << "," << gt0.theta << "\n";

  double last_t = t0;

  for (const auto &e : events) {
    double t = getTime(e);
    double dt = t - last_t;
    last_t = t;

    if (std::holds_alternative<Odometry>(e)) {
      auto &o = std::get<Odometry>(e);
      ekf.predict(o.forward_vel, o.angular_vel, dt);
    } else {
      auto &m = std::get<Measurement>(e);
      auto barcode_it = ds.barcodes.find(m.subject_id);
      if (barcode_it != ds.barcodes.end()) {
        ekf.update(barcode_it->second, m.range, m.bearing, ds.landmarks);
      }
    }

    auto est = ekf.estimate();
    csv << t << ","
        << (std::holds_alternative<Odometry>(e) ? "odom" : "meas") << ","
        << est.x << "," << est.y << "," << est.theta << "\n";
  }

  csv.close();
  std::cout << "Wrote ekf_output.csv\n";

  return 0;
}