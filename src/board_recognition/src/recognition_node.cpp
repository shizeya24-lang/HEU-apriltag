#include "board_recognition/recognition_node.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace board_recognition
{

namespace
{

/// 旋转矩阵 → 四元数（用 Shepperd 分支避免除以接近 0 的数）。
geometry_msgs::msg::Quaternion rotation_to_quaternion(const cv::Matx33d & R)
{
  const double trace = R(0, 0) + R(1, 1) + R(2, 2);
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;

  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R(2, 1) - R(1, 2)) / s;
    y = (R(0, 2) - R(2, 0)) / s;
    z = (R(1, 0) - R(0, 1)) / s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    w = (R(2, 1) - R(1, 2)) / s;
    x = 0.25 * s;
    y = (R(0, 1) + R(1, 0)) / s;
    z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    w = (R(0, 2) - R(2, 0)) / s;
    x = (R(0, 1) + R(1, 0)) / s;
    y = 0.25 * s;
    z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    w = (R(1, 0) - R(0, 1)) / s;
    x = (R(0, 2) + R(2, 0)) / s;
    y = (R(1, 2) + R(2, 1)) / s;
    z = 0.25 * s;
  }

  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  geometry_msgs::msg::Quaternion q;
  if (norm > 1e-12) {
    q.x = x / norm;
    q.y = y / norm;
    q.z = z / norm;
    q.w = w / norm;
  } else {
    q.w = 1.0;
  }
  return q;
}

geometry_msgs::msg::Pose to_pose_msg(const PoseResult & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.tvec[0];
  msg.position.y = pose.tvec[1];
  msg.position.z = pose.tvec[2];
  msg.orientation = rotation_to_quaternion(pose.rotation);
  return msg;
}

}  // namespace

RecognitionNode::RecognitionNode(const rclcpp::NodeOptions & options)
: Node("board_recognition", options)
{
  // ---------------- 参数 ----------------
  board_yaml_ = declare_parameter<std::string>("board_yaml", "");
  input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 0.5);
  axis_length_m_ = declare_parameter<double>("axis_length_m", 0.1);
  publish_debug_image_ = declare_parameter<bool>("publish_debug_image", true);
  const auto image_topic = declare_parameter<std::string>(
    "image_topic", "/camera/front/capture");
  const auto camera_info_topic = declare_parameter<std::string>(
    "camera_info_topic", "/camera/front/camera_info");

  if (board_yaml_.empty()) {
    throw std::runtime_error("Set board_yaml to config/board.yaml");
  }
  if (input_timeout_sec_ <= 0.0 || axis_length_m_ <= 0.0) {
    throw std::runtime_error("input_timeout_sec and axis_length_m must be positive");
  }

  // ---------------- 板配置与检测器 ----------------
  config_ = load_board_config(board_yaml_);
  detector_ = std::make_unique<CharucoDetector>(config_);
  RCLCPP_INFO(
    get_logger(), "板配置: %s  %dx%d  方格 %.3f m  标记 %.3f m  中心偏移 (%.3f, %.3f, %.3f) m",
    config_.dictionary_name.c_str(), config_.squares_x, config_.squares_y,
    config_.square_length_m, config_.marker_length_m,
    config_.centre_offset[0], config_.centre_offset[1], config_.centre_offset[2]);
  RCLCPP_INFO(
    get_logger(), "订阅图像: %s, 内参: %s",
    image_topic.c_str(), camera_info_topic.c_str());

  // ---------------- 订阅 / 发布 ----------------
  // SensorDataQoS = BEST_EFFORT + keep_last(1)，必须和回放节点一致，
  // 否则两边 QoS 不兼容会"静默不通信"（没报错、没数据）。
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);

  sub_image_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic, qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });

  sub_camera_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic, qos,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { on_camera_info(msg); });

  pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/recognition/board_pose", qos);
  pub_debug_image_ = create_publisher<sensor_msgs::msg::Image>(
    "/recognition/debug_image", qos);
  pub_observation_ = create_publisher<interfaces::msg::BoardObservation>(
    "/recognition/board_observation", qos);

  // ---------------- 看门狗 ----------------
  // 图像断了也要持续发状态，所以不能只依赖图像回调。
  watchdog_ = create_wall_timer(
    std::chrono::milliseconds(100), [this]() { check_timeout(); });

  RCLCPP_INFO(get_logger(), "board_recognition 已启动");
}

void RecognitionNode::on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  last_image_time_ = now();
  image_received_ = true;

  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception & error) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000, "图像转换失败: %s", error.what());
    publish_observation(msg->header, false, false, {});
    return;
  }

  Detection detection = detector_->detect(cv_ptr->image);
  PoseResult pose;
  if (!camera_ready_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "尚未收到有效的 CameraInfo：本帧只发布检测结果和调试图，暂不解算位姿");
  } else {
    pose = solve_pose(detection, config_, camera_matrix_, dist_coeffs_);
  }

  if (pose.valid) {
    // 只有解算成功才更新"上一次有效位姿"，并发布 PoseStamped（沿用图像时间戳）。
    last_pose_ = to_pose_msg(pose);
    last_pose_stamp_ = msg->header.stamp;
    has_last_pose_ = true;
    last_rvec_ = pose.rvec;
    last_tvec_ = pose.tvec;
    publish_pose(msg->header, pose);
  }

  // 每帧都发布识别状态（无论成功失败）。
  publish_observation(msg->header, pose.valid, false, detection.tag_ids);

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "tag=%zu charuco=%zu pose=%s",
    detection.tag_ids.size(), detection.charuco_corner_count,
    pose.valid ? "OK" : "FAILED");

  if (publish_debug_image_) {
    publish_debug(msg->header, cv_ptr->image, detection, pose);
  }
}

void RecognitionNode::on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
  // 内参只来一次（回放节点每帧也发，但内容不变），缓存成 cv::Mat 供 PnP 用。
  // 注意 k 是 std::array<double, 9>，d 是 std::vector<double>，都要逐个搬。
  if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "CameraInfo 内参无效（K 为 0），解算不可用");
    camera_ready_ = false;
    return;
  }

  camera_matrix_ = cv::Mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      camera_matrix_.at<double>(r, c) =
        msg->k[static_cast<std::size_t>(r) * 3U + static_cast<std::size_t>(c)];
    }
  }

  dist_coeffs_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
  for (std::size_t i = 0; i < msg->d.size(); ++i) {
    dist_coeffs_.at<double>(0, static_cast<int>(i)) = msg->d[i];
  }

  if (!camera_ready_) {
    RCLCPP_INFO(
      get_logger(), "内参就绪: %ux%u fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
      msg->width, msg->height, msg->k[0], msg->k[4], msg->k[2], msg->k[5]);
  }
  camera_ready_ = true;
}

void RecognitionNode::check_timeout()
{
  if (!image_received_) {
    return;
  }
  const double age = (now() - last_image_time_).seconds();
  if (age <= input_timeout_sec_) {
    return;
  }

  // 超时：仍持续发状态；header.stamp 用当前 ROS 时间，last_pose 保持不动。
  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = "camera_frame";
  publish_observation(header, false, true, {});

  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 2000, "输入超时 %.2f s（input_stale=true）", age);
}

void RecognitionNode::publish_observation(
  const std_msgs::msg::Header & header,
  bool pose_valid,
  bool input_stale,
  const std::vector<int> & tag_ids)
{
  interfaces::msg::BoardObservation msg;
  msg.header = header;
  msg.tag_ids.assign(tag_ids.begin(), tag_ids.end());
  msg.pose_valid = pose_valid;
  msg.has_last_pose = has_last_pose_;
  msg.input_stale = input_stale;
  msg.last_pose = last_pose_;
  msg.last_pose_stamp = last_pose_stamp_;
  msg.pose_age_sec = has_last_pose_
    ? (now() - rclcpp::Time(last_pose_stamp_)).seconds()
    : -1.0;
  pub_observation_->publish(msg);
}

void RecognitionNode::publish_pose(
  const std_msgs::msg::Header & header,
  const PoseResult & pose)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header = header;   // 沿用图像时间戳，不能用 now()
  msg.pose = to_pose_msg(pose);
  pub_pose_->publish(msg);
}

void RecognitionNode::publish_debug(
  const std_msgs::msg::Header & header,
  const cv::Mat & bgr,
  const Detection & detection,
  const PoseResult & pose)
{
  cv::Mat vis = bgr.clone();   // 不改原始图像数据

  if (!detection.marker_ids.empty()) {
    // 画标记边框 + ID（绿色）
    cv::aruco::drawDetectedMarkers(vis, detection.marker_corners, detection.marker_ids);
  }
  if (!detection.charuco_corners.empty()) {
    // 画插值出的 ChArUco 角点及其索引（蓝色）
    cv::aruco::drawDetectedCornersCharuco(
      vis, detection.charuco_corners, detection.charuco_ids);
  }

  const int font = cv::FONT_HERSHEY_SIMPLEX;
  if (pose.valid) {
    // 红=X 绿=Y 蓝=Z，箭头从板中心画出。
    cv::drawFrameAxes(
      vis, camera_matrix_, dist_coeffs_, pose.rvec, pose.tvec,
      static_cast<float>(axis_length_m_));
    cv::putText(
      vis,
      cv::format("X=%.3f Y=%.3f Z=%.3f m", pose.tvec[0], pose.tvec[1], pose.tvec[2]),
      cv::Point(20, 40), font, 0.9, cv::Scalar(0, 255, 255), 2);
  } else if (has_last_pose_) {
    // 解算失败或板子不在画面：保留上一次位姿，叠加 STALE 和经过的秒数。
    const double stale_sec = (now() - rclcpp::Time(last_pose_stamp_)).seconds();
    cv::drawFrameAxes(
      vis, camera_matrix_, dist_coeffs_, last_rvec_, last_tvec_,
      static_cast<float>(axis_length_m_));
    cv::putText(
      vis, cv::format("STALE %.1fs", stale_sec),
      cv::Point(20, 40), font, 0.9, cv::Scalar(0, 0, 255), 2);
    cv::putText(
      vis,
      cv::format("X=%.3f Y=%.3f Z=%.3f m", last_tvec_[0], last_tvec_[1], last_tvec_[2]),
      cv::Point(20, 80), font, 0.9, cv::Scalar(0, 0, 255), 2);
  } else {
    cv::putText(
      vis, "NO POSE", cv::Point(20, 40), font, 0.9, cv::Scalar(0, 0, 255), 2);
  }

  cv_bridge::CvImage out_img(header, "bgr8", vis);
  auto image_msg = std::make_unique<sensor_msgs::msg::Image>();
  out_img.toImageMsg(*image_msg);
  pub_debug_image_->publish(std::move(image_msg));
}

}  // namespace board_recognition
