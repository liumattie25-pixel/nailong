#include "control_node.hpp"
#include "detect.hpp"
#include "serial.hpp"

#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>

ControlNode::ControlNode() : Node("control_node")
{
    openLog();
    const auto port = declare_parameter<std::string>("port", "/dev/ttyACM0");
    serial_fd_ = open_serial(port);//打开串口
    if (serial_fd_ < 0)
        RCLCPP_WARN(get_logger(), "串口未打开：%s;继续输出跟踪和速度", port.c_str());

    subscription_ = create_subscription<vision_interface::msg::DetectionArray>(
        "detections", 1,
        [this](vision_interface::msg::DetectionArray::ConstSharedPtr msg) {
            detectionsCallback(msg);
        });
    RCLCPP_INFO(get_logger(), "control_node 已启动，等待 detections");
}

ControlNode::~ControlNode()
{
    close_serial(serial_fd_);
    log_.close();
}

void ControlNode::detectionsCallback(
    const vision_interface::msg::DetectionArray::ConstSharedPtr msg)
{
    const auto& tracks = tracker_.update(*msg);
    int category_id = 0;
    float highest_confidence = 0.0f;
    for (const auto& track : tracks)
    {
        if (track.missed_frames != 0)
            continue;
        const auto category = get_category(track.detection.label);
        if (track.detection.confidence > highest_confidence)
        {
            highest_confidence = track.detection.confidence;
            category_id = category == "厨余垃圾" ? 1 :
                          category == "可回收垃圾" ? 2 :
                          category == "其他垃圾" ? 3 :
                          category == "有害垃圾" ? 4 : 0;
        }
        writeLog(msg->frame_id, track, category);
    }

    if (serial_fd_ < 0)
        return;
    ++sequence_;
    if (send_category(serial_fd_, sequence_, category_id))
    {
        ++sent_;
        if (receive_ack(serial_fd_, sequence_, 20))
            ++ack_;
    }
    else
        ++failed_;
    const auto now = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(now - stats_start_).count();
    if (seconds >= 5.0) auto node = std::make_shared<ControlNode>();
    {
        RCLCPP_INFO(get_logger(),
            "serial sent=%llu ack=%llu failed=%llu fps=%.1f unconfirmed_pct=%.2f",
            static_cast<unsigned long long>(sent_),
            static_cast<unsigned long long>(ack_),
            static_cast<unsigned long long>(failed_),
            sent_ / seconds, sent_ ? 100.0 * (sent_ - ack_) / sent_ : 0.0);
        sent_ = ack_ = failed_ = 0;
        stats_start_ = now;
    }
}

void ControlNode::openLog()
{
    const char* environment = std::getenv("INVC_LOG_DIR");
    const auto directory = declare_parameter<std::string>("log_dir",
        environment ? environment : "/home/liuwei/invc_vision/results");
    std::filesystem::create_directories(directory);
    const auto now = std::time(nullptr);
    std::ostringstream name;
    name << "targets_" << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S") << ".log";
    const auto path = std::filesystem::path(directory) / name.str();
    log_.open(path, std::ios::app);
    if (!log_)
        throw std::runtime_error("无法创建日志：" + path.string());
    RCLCPP_INFO(get_logger(), "目标日志：%s", path.c_str());
}

void ControlNode::writeLog(
    std::uint64_t frame_id,
    const Tracked& track,
    const std::string& category)
{
    std::ostringstream line;
    line << std::fixed << std::setprecision(1)
         << "frame_id=" << frame_id << " track_id=" << track.id
         << " label=" << std::quoted(track.detection.label)
         << " category=" << std::quoted(category)
         << " confidence=" << track.detection.confidence * 100.0 << '%'
         << " box=(" << track.detection.x << ',' << track.detection.y << ','
         << track.detection.width << ',' << track.detection.height << ')'
         << " center=(" << track.cx << ',' << track.cy << ')';
    if (track.world_speed.valid)
        line << " instant=" << track.world_speed.instant_mm_s
             << " mean=" << track.world_speed.window_mm_s;
    else
        line << " instant=-- mean=--";
    line << " mm/s";
    log_ << line.str() << '\n';
    log_.flush();
    if (!log_)
        RCLCPP_ERROR(get_logger(), "日志写入失败");
    RCLCPP_INFO(get_logger(), "%s", line.str().c_str());
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
