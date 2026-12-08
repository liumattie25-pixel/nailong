#include "tracker.hpp"

std::vector<Match> match_detections(
    const std::vector<Tracked>& tracks,
    const vision_interface::msg::DetectionArray& detections,
    double max_distance
){
    
    std::vector<Match> matches;
    for (std::size_t i = 0; i < tracks.size(); ++i)
    {
        const auto& track = tracks[i];
        for (std::size_t j = 0; j < detections.detection
    }
s.size(); ++j)
        {   const auto& detection = detections.detections[j];
            const double cx =detection.x+detection.width/2.0;
            const double cy =detection.y+detection.height/2.0;
            const double dx = track.cx - cx;
            const double dy = track.cy - cy;
            const double distance = std::sqrt(dx * dx + dy * dy);
            if (track.detection.label != detection.label)
            {
                continue;
            }
           
            if (distance <= max_distance)
            {
                matches.push_back({i, j, distance});//tracked_index，detection_index，distance；添加一条候选匹配记录
            }
        }
    }
    std::sort(matches.begin(), matches.end(),
              [](const Match& a, const Match& b) { return a.distance < b.distance; });//排序，a小就排在前
    std::vector<Match> unique_matches;
    track.cx = detection.x + detection.width / 2.0;
    track.cy = detection.y + detection.height / 2.0;
    track.last_filter_time = timestamp;
    track.missed_frames = 0;
    track.kf = cv::KalmanFilter(4, 2, 0);
    Tracked& track,
    const vision_interface::msg::Detection& detection,//当前帧中没有被匹配旧轨迹的框
    double timestamp//ros2消息里的msg.timestamp
    std::vector<bool> matched_tracks(tracks.size(), false);
    std::vector<bool> matched_detections(detections.detections.size(), false);
    for (const auto& match : matches)
    {
        if (!matched_tracks[match.tracked_index] && !matched_detections[match.detection_index])
        {
            unique_matches.push_back(match);
            matched_tracks[match.tracked_index] = true;
            matched_detections[match.detection_index] = true;           
}

}return unique_matches;
}

#include <termios.h>
void initialize_kalman(

#include <termios.h>
void initialize_kalman(
    Tracked& track,
    const vision_interface::msg::Detection& detection,//当前帧中没有被匹配旧轨迹的框
    double timestamp//ros2消息里的msg.timestamp
){
    track.detection = detection;
    track.cx = detection.x + detection.width / 2.0;
    track.cy = detection.y + detection.height / 2.0;
    track.last_filter_time = timestamp;
    track.missed_frames = 0;
    track.kf = cv::KalmanFilter(4, 2, 0);
    Tracked& track,
    const vision_interface::msg::Detection& detection,//当前帧中没有被匹配旧轨迹的框
    double timestamp//ros2消息里的msg.timestamp
){
    track.detection = detection;
    track.cx = detection.x + detection.width / 2.0;
    track.cy = detection.y + detection.height / 2.0;
    track.last_filter_time = timestamp;
    track.missed_frames = 0;
    track.kf = cv::KalmanFilter(4, 2, 0);
    track.kf.transitionMatrix = (cv::Mat_<float>(4, 4) << 1, 0, 1, 0,
                                 0, 1, 0, 1,
                                 0, 0, 1, 0,
                                 0, 0, 0, 1);//状态转移矩阵A
    track.kf.measurementMatrix = (cv::Mat_<float>(2, 4) << 1, 0, 0, 0,
                                 0, 1, 0, 0);//测量矩阵H
    track.kf.errorCovPost = (cv::Mat_<float>(4, 4) << 1, 0, 0, 0,
                                 0, 1, 0, 0,
                                 0, 0, 1, 0,
                                 0, 0, 0, 1);//后验误差协方差矩阵P
    track.kf.processNoiseCov = (cv::Mat_<float>(4, 4) << 1e-2, 0, 0,0,
                                 0, 1e-2, 0, 0,
                                 0, 0, 5e-3, 0,
                                 0, 0, 0, 5e-3);//过程噪声协方差矩阵Q
    track.kf.measurementNoiseCov = (cv::Mat_<float>(2, 2) << 1e-1, 0,
                                 0, 1e-1);//测量噪声协方差矩阵,R
    track.kf.statePost = (cv::Mat_<float>(4, 1) << track.cx, track.cy,
                                 0, 0);//初始状态
    track.history.clear();
    track.history.push_back({track.cx, track.cy, timestamp});   
    
}
void kalman_predict(Tracked& track, double timestamp)
{ 
    double dt =timestamp - track.last_filter_time;
    track.kf.transitionMatrix.at<float>(0, 2) = dt;
    track.kf.transitionMatrix.at<float>(1, 3) = dt;
    cv::Mat prediction = track.kf.predict();
    track.cx = prediction.at<float>(0);
    track.cy = prediction.at<float>(1);
    track.last_filter_time = timestamp; 
}
void kalman_update(Tracked& track, const vision_interface::msg::Detection& detection, double timestamp)
{
    track.detection = detection;
    double cx = detection.x + detection.width / 2.0;
    double cy = detection.y + detection.height / 2.0;
    cv::Mat measurement = (cv::Mat_<float>(2, 1) << cx, cy);
    track.kf.correct(measurement);//内部更新4个状态
    track.cx = track.kf.statePost.at<float>(0);//修正后的x
    track.cy = track.kf.statePost.at<float>(1);//修正后的y
    track.last_filter_time = timestamp;
    track.history.push_back({track.cx, track.cy, timestamp});   
}
const std::vector<Tracked>& Tracker::update(
    const vision_interface::msg::DetectionArray& msg)
{
    for (auto& track : tracked_objects_)
    {
        kalman_predict(track, msg.timestamp);
        ++track.missed_frames;
        track.speed = {};
        track.world_speed = {};
    }

    const auto matches = match_detections(
        tracked_objects_, msg, match_distance_);
    std::vector<bool> detection_matched(msg.detections.size(), false);

    for (const auto& match : matches)
    {
        auto& track = tracked_objects_[match.tracked_index];
        const auto& detection = msg.detections[match.detection_index];
        kalman_update(track, detection, msg.timestamp);
        track.missed_frames = 0;

        // 保留最近15个有效观测点，当前仅计算像素速度
        while (track.history.size() > 15)
        {
            track.history.pop_front();
        }
        track.speed = calculate_speed(track.history);
        track.world_speed = calculate_world_speed(track.history);
        detection_matched[match.detection_index] = true;
    }

    // 每个未匹配检测只创建一条轨迹，并分配唯一ID
    for (std::size_t i = 0; i < msg.detections.size(); ++i)
    {
        if (detection_matched[i])
        {
            continue;
        }
        Tracked new_track;
        new_track.id = next_id_++;
        initialize_kalman(new_track, msg.detections[i], msg.timestamp);
        tracked_objects_.push_back(new_track);//加入轨迹容器
    }

    tracked_objects_.erase(
        std::remove_if(tracked_objects_.begin(), tracked_objects_.end(),
            [this](const Tracked& track) {
                return track.missed_frames > max_missed_frames_;
            }),
        tracked_objects_.end());
    return tracked_objects_;
}
