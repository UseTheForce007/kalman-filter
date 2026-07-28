#include "parser.h"
#include <iomanip>
#include <iostream>

int main() {
    Dataset ds = loadDataset("data/MRCLAM_Dataset9");
    std::cout << "Loaded " << ds.landmarks.size() << " landmarks\n";
    for (auto& [id, robot] : ds.robots) {
        std::cout << "Robot " << id << ": "
                  << robot.measurements.size() << " measurements, "
                  << robot.odometry.size() << " odometry, "
                  << robot.groundtruth.size() << " groundtruth\n";
    }

    auto events = buildEventQueue(ds.robots.at(1));
    double t0 = getTime(events.front());
    std::cout << "\nRobot 1 event queue: " << events.size() << " events\n";
    std::cout << "Duration: " << std::fixed << std::setprecision(2)
              << (getTime(events.back()) - t0) << " seconds\n";

    int odom_count = 0, meas_count = 0;
    for (auto& e : events) {
        if (std::holds_alternative<Odometry>(e)) odom_count++;
        else meas_count++;
    }
    std::cout << "Odometry: " << odom_count
              << ", Measurements: " << meas_count << "\n";

    std::cout << "\nFirst 20 events (relative time):\n";
    for (int i = 0; i < 20 && i < (int)events.size(); ++i) {
        double rel = getTime(events[i]) - t0;
        if (std::holds_alternative<Odometry>(events[i])) {
            auto& o = std::get<Odometry>(events[i]);
            std::cout << "  t=" << std::setprecision(3) << rel
                      << "  ODOM  v=" << o.forward_vel
                      << "  w=" << o.angular_vel << "\n";
        } else {
            auto& m = std::get<Measurement>(events[i]);
            std::cout << "  t=" << std::setprecision(3) << rel
                      << "  MEAS  id=" << m.subject_id
                      << "  r=" << m.range << "  phi=" << m.bearing << "\n";
        }
    }

    return 0;
}