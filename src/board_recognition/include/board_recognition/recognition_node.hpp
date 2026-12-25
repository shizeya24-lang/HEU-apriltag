#ifndef BOARD_RECOGNITION__RECOGNITION_NODE_HPP_
#define BOARD_RECOGNITION__RECOGNITION_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include "interfaces/msg/board_observation.hpp"

#include "board_recognition/board_config.hpp"
#include "board_recognition/charuco_detector.hpp"
#include "board_recognition/pose_solver.hpp"

namespace board_recognition
{

class RecognitionNode : public rclcpp::Node
{
public:
  explicit RecognitionNode(const rclcpp::NodeOptions & options);

private:
  // ---- 回调 ----
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg);

  // ---- 看门狗：图像断了也要持续发状态 ----
  void check_timeout();

  // ---- 发布 ----
  void publish_observation(
    const std_msgs::msg::Header & header,
    bool pose_valid,
    bool input_stale,
    const std::vector<int> & tag_ids);
  void publish_pose(const std_msgs::msg::Header & header, const PoseResult & pose);
  void publish_debug(
    const std_msgs::msg::Header & header,
    const cv::Mat & bgr,
    const Detection & detection,
    const PoseResult & pose);

  // ---- 参数 ----
  std::string board_yaml_;
  double input_timeout_sec_{0.5};
  double axis_length_m_{0.1};
  bool publish_debug_image_{true};

  // ---- 板与算法对象 ----
  BoardConfig config_;
  std::unique_ptr<CharucoDetector> detector_;

  // ---- 内参缓存（CameraInfo 只来一次，图像每帧都来） ----
  bool camera_ready_{false};
  cv::Mat camera_matrix_;   // 3x3, CV_64F
  cv::Mat dist_coeffs_;     // 1x5, CV_64F

  // ---- 状态：上一次有效位姿 ----
  bool has_last_pose_{false};
  geometry_msgs::msg::Pose last_pose_{};
  builtin_interfaces::msg::Time last_pose_stamp_{};
  cv::Vec3d last_rvec_{0.0, 0.0, 0.0};   // 仅在调试图里画 STALE 位姿用
  cv::Vec3d last_tvec_{0.0, 0.0, 0.0};

  // ---- 状态：输入是否还在 ----
  rclcpp::Time last_image_time_;
  bool image_received_{false};

  // ---- ROS 接口 ----
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
  rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr pub_observation_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace board_recognition

#endif  // BOARD_RECOGNITION__RECOGNITION_NODE_HPP_
