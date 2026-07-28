#ifndef DATA_TYPES_H
#define DATA_TYPES_H

#include <map>
#include <string>
#include <variant>
#include <vector>

struct Landmark {
    int id;
    double x;
    double y;
    double x_std;
    double y_std;
};

struct Measurement {
    double time;
    int subject_id;
    double range;
    double bearing;
};

struct Odometry {
    double time;
    double forward_vel;
    double angular_vel;
};

struct Groundtruth {
    double time;
    double x;
    double y;
    double theta;
};

using Event = std::variant<Odometry, Measurement>;

struct Estimate {
    double time;
    double x;
    double y;
    double theta;
};

struct RobotData {
    std::vector<Measurement> measurements;
    std::vector<Odometry> odometry;
    std::vector<Groundtruth> groundtruth;
};

struct Dataset {
    std::vector<Landmark> landmarks;
    std::map<int, int> barcodes;
    std::map<int, RobotData> robots;
};

#endif