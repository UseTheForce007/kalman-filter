#include "parser.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iostream>

static bool isComment(const std::string& line) {
    for (char c : line) {
        if (c == '#') return true;
        if (!std::isspace(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

static std::vector<double> parseDoubles(const std::string& line) {
    std::vector<double> vals;
    std::istringstream iss(line);
    double v;
    while (iss >> v) vals.push_back(v);
    return vals;
}

std::vector<Landmark> parseLandmarks(const std::string& path) {
    std::vector<Landmark> result;
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Error: cannot open " << path << "\n";
        return result;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (isComment(line)) continue;
        auto vals = parseDoubles(line);
        if (vals.size() < 5) continue;
        result.push_back({
            static_cast<int>(vals[0]),
            vals[1], vals[2], vals[3], vals[4]
        });
    }
    return result;
}

std::map<int, int> parseBarcodes(const std::string& path) {
    std::map<int, int> result;
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Error: cannot open " << path << "\n";
        return result;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (isComment(line)) continue;
        auto vals = parseDoubles(line);
        if (vals.size() < 2) continue;
        // Map barcode -> subject id so measurement barcode values can be looked up
        result[static_cast<int>(vals[1])] = static_cast<int>(vals[0]);
    }
    return result;
}

std::vector<Measurement> parseMeasurements(const std::string& path) {
    std::vector<Measurement> result;
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Error: cannot open " << path << "\n";
        return result;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (isComment(line)) continue;
        auto vals = parseDoubles(line);
        if (vals.size() < 4) continue;
        result.push_back({
            vals[0],
            static_cast<int>(vals[1]),
            vals[2], vals[3]
        });
    }
    return result;
}

std::vector<Odometry> parseOdometry(const std::string& path) {
    std::vector<Odometry> result;
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Error: cannot open " << path << "\n";
        return result;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (isComment(line)) continue;
        auto vals = parseDoubles(line);
        if (vals.size() < 3) continue;
        result.push_back({vals[0], vals[1], vals[2]});
    }
    return result;
}

std::vector<Groundtruth> parseGroundtruth(const std::string& path) {
    std::vector<Groundtruth> result;
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Error: cannot open " << path << "\n";
        return result;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (isComment(line)) continue;
        auto vals = parseDoubles(line);
        if (vals.size() < 4) continue;
        result.push_back({vals[0], vals[1], vals[2], vals[3]});
    }
    return result;
}

RobotData parseRobotData(const std::string& base, int robot_id) {
    RobotData data;
    data.measurements = parseMeasurements(
        base + "/Robot" + std::to_string(robot_id) + "_Measurement.dat");
    data.odometry = parseOdometry(
        base + "/Robot" + std::to_string(robot_id) + "_Odometry.dat");
    data.groundtruth = parseGroundtruth(
        base + "/Robot" + std::to_string(robot_id) + "_Groundtruth.dat");
    return data;
}

Dataset loadDataset(const std::string& base_path) {
    Dataset ds;
    ds.landmarks = parseLandmarks(base_path + "/Landmark_Groundtruth.dat");
    ds.barcodes = parseBarcodes(base_path + "/Barcodes.dat");
    for (int i = 1; i <= 5; ++i) {
        ds.robots[i] = parseRobotData(base_path, i);
    }
    return ds;
}

double getTime(const Event& e) {
    return std::visit([](const auto& v) { return v.time; }, e);
}

std::vector<Event> buildEventQueue(const RobotData& data) {
    std::vector<Event> events;
    for (const auto& o : data.odometry) events.push_back(o);
    for (const auto& m : data.measurements) events.push_back(m);
    std::sort(events.begin(), events.end(),
        [](const Event& a, const Event& b) {
            return getTime(a) < getTime(b);
        });
    return events;
}