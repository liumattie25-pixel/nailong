#pragma once
#include <deque>
#include <opencv2/core.hpp>
struct TrackPoint
{
    double x;
    double y;
    double timestamp;
};
struct SpeedResult
{
    bool valid;
    double instant_px_s;
    double window_px_s;
};
struct WorldSpeedResult
{
    bool valid = false;
    double instant_mm_s = 0.0;
    double window_mm_s = 0.0;
};

WorldSpeedResult calculate_world_speed(
    const std::deque<TrackPoint>& pixel_history);
SpeedResult calculate_speed(const std::deque<TrackPoint>& history);
bool pixel_to_world(const cv::Point2d& pixel,cv::Point2d& world);