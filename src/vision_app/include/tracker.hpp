#pragma once

#include "speed.hpp"
#include "vision_interface/msg/detection_array.hpp"
#include <deque>
#include <vector>
#include <cmath>
#include <algorithm>
#include <opencv2/video/tracking.hpp>
struct Tracked
{
    int id =0;
    vision_interface::msg::Detection detection;
    double cx = 0.0;
    double cy = 0.0;
    double last_filter_time = 0.0;
    int missed_frames = 0;
    cv::KalmanFilter kf;
    std::deque<TrackPoint> history;//每条轨迹各有一个历史对列
    SpeedResult speed{};
    WorldSpeedResult world_speed{};
};
struct Match
{
    std::size_t tracked_index;
    std::size_t detection_index;
    double distance;
};
std::vector<Match> match_detections(
    const std::vector<Tracked>& tracks,
    const vision_interface::msg::DetectionArray& detections,
    double max_distance
);

class Tracker
{
public:
   const std::vector<Tracked>& update(const vision_interface::msg::DetectionArray& msg);
private:
    std::vector<Tracked> tracked_objects_;
    int next_id_ = 1;

    double match_distance_ = 50.0;
    int max_missed_frames_ = 5;
};

