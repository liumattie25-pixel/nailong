#pragma once

#include "rclcpp/rclcpp.hpp"
#include "vision_interface/msg/detection_array.hpp"
#include "tracker.hpp"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>

class ControlNode : public rclcpp::Node
{
public:
    ControlNode();
    ~ControlNode();

private:
    void detectionsCallback(
        const vision_interface::msg::DetectionArray::ConstSharedPtr msg);

    void openLog();
    void writeLog(
        std::uint64_t frame_id,
        const Tracked& track,
        const std::string& category);

    Tracker tracker_;

    rclcpp::Subscription<vision_interface::msg::DetectionArray>::SharedPtr subscription_;

    int serial_fd_ = -1;
    std::uint32_t sequence_ = 0;
    std::uint64_t sent_ = 0;
    std::uint64_t ack_ = 0;
    std::uint64_t failed_ = 0;
    std::chrono::steady_clock::time_point stats_start_ = std::chrono::steady_clock::now();

    std::ofstream log_;
};
