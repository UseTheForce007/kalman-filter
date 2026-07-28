#ifndef PARSER_H
#define PARSER_H

#include "data_types.h"
#include <string>

std::vector<Landmark> parseLandmarks(const std::string& path);
std::map<int, int> parseBarcodes(const std::string& path);
std::vector<Measurement> parseMeasurements(const std::string& path);
std::vector<Odometry> parseOdometry(const std::string& path);
std::vector<Groundtruth> parseGroundtruth(const std::string& path);
RobotData parseRobotData(const std::string& base, int robot_id);
Dataset loadDataset(const std::string& base_path);

double getTime(const Event& e);
std::vector<Event> buildEventQueue(const RobotData& data);

#endif