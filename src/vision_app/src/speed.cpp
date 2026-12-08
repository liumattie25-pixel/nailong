#include "speed.hpp"
#include <cmath>
#include <cstddef>
#include <opencv2/calib3d.hpp>
#include <iostream>
#include <vector>

namespace {
struct CameraParameters
{
    cv::Mat K, D, H_inverse;
};

CameraParameters read_camera_parameters()
{
    CameraParameters camera;
    cv::FileStorage file(
        "/home/liuwei/invc_vision/src/vision_app/config/camera.yaml",
        cv::FileStorage::READ);
    if (!file.isOpened()) {
        std::cerr << "无法读取相机配置，毫米测速不可用\n";
        return camera;
    }
    file["camera_matrix"] >> camera.K;
    file["dist_coeffs"] >> camera.D;
    if (file["rvec"].empty() || file["tvec"].empty()) {
        std::cerr << "相机内参已加载；尚未设置当前桌面外参，毫米速度暂不可用\n";
        return camera;
    }

    cv::Mat rvec, tvec, R, plane, H;
    file["rvec"] >> rvec;
    file["tvec"] >> tvec;
    if (camera.K.rows != 3 || camera.K.cols != 3 || camera.D.empty() ||
        rvec.total() != 3 || tvec.total() != 3) {
        std::cerr << "相机参数尺寸错误，毫米测速不可用\n";
        return camera;
    }
    camera.K.convertTo(camera.K, CV_64F);
    camera.D.convertTo(camera.D, CV_64F);
    rvec.convertTo(rvec, CV_64F);
    tvec.convertTo(tvec, CV_64F);
    tvec = tvec.reshape(1, 3);//平移向量整理成单通道，3行列向量
    cv::Rodrigues(rvec, R);//转换成3*3旋转矩阵
    // 桌面Z=0：像素 ~ K * [R第一列, R第二列, t] * [X,Y,1]。
    cv::hconcat(std::vector<cv::Mat>{R.col(0), R.col(1), tvec}, plane);//取出旋转矩阵前两列与平移列向量横向拼接（z=0)
    H = camera.K * plane;
    if (cv::invert(H, camera.H_inverse) == 0)
        camera.H_inverse.release();
    return camera;
}
}

SpeedResult calculate_speed(
    const std::deque<TrackPoint>& history)
{
    SpeedResult result{};

    const std::size_t n = history.size();
    if (n < 2)
    {
        result.valid = false;
        return result;
    }
    const std::size_t start_index = n > 15 ? n - 15 : 0;//大于15帧则更新
    const auto& current = history[n-1];
    const auto& previous = history[n-2];
    const auto& first = history[start_index];
    const double dt = current.timestamp - previous.timestamp;
    const double dt_window = current.timestamp - first.timestamp; //平均的时间间隔

    if (dt <= 0.0 || dt_window <= 0.0)
    {
        result.valid = false;
        return result;
    }
    double total_distance = 0.0;
    for (std::size_t i = start_index + 1; i < n; ++i)//累计相邻点距离
    {
        const auto& p1 =history[i-1];
        const auto& p2=history[i];
        const double dx = p2.x - p1.x;
        const double dy = p2.y - p1.y;
        total_distance += std::sqrt(dx * dx + dy * dy);

    }
    result.instant_px_s = std::sqrt(std::pow(current.x - previous.x, 2) + std::pow(current.y - previous.y, 2)) / dt;
    result.window_px_s = total_distance / dt_window;
    result.valid = true;
    return result;
}
bool pixel_to_world(const cv::Point2d& pixel, cv::Point2d& world)
{
    // 配置只读取一次；现场更新外参后重启，不需要修改或重新编译代码。
    static const CameraParameters camera = read_camera_parameters();
    if (camera.H_inverse.empty())
        return false;
    std::vector<cv::Point2d> input{pixel};//单个点放进数组
    std::vector<cv::Point2d> corrected;
    cv::undistortPoints(input, corrected, camera.K, camera.D,
                       cv::noArray(), camera.K);
    cv::Mat point = (cv::Mat_<double>(3, 1) <<
        corrected[0].x, corrected[0].y, 1.0);//齐次坐标
    cv::Mat position = camera.H_inverse * point;
    const double scale = position.at<double>(2, 0);
    // 对应相机前方的桌面点，齐次尺度应为正；近乎平行的射线也不使用。
    if (scale <= 1e-12)
        return false;
    world.x = position.at<double>(0, 0) / scale;
    world.y = position.at<double>(1, 0) / scale;
    return std::isfinite(world.x) && std::isfinite(world.y);
}
WorldSpeedResult calculate_world_speed(
    const std::deque<TrackPoint>& pixel_history)
{
    std::deque<TrackPoint> world_history;

    for (const auto& point : pixel_history)
    {
        cv::Point2d world;

        if (!pixel_to_world(
                cv::Point2d(point.x, point.y), world))
        {
            return {};  
        }

        world_history.push_back({
            world.x,
            world.y,
            point.timestamp
        });
    }

    const auto result = calculate_speed(world_history);

    return {
        result.valid,
        result.instant_px_s,
        result.window_px_s
    };
}
