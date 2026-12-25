#include "board_recognition/recognition_node.hpp"

#include <chrono>
#include <cstddef>
#include <utility>

namespace board_recognition
{

RecognitionNode::RecognitionNode(const rclcpp::NodeOptions & options)
: Node("board_recognition", options)
{
  // ---------------- 参数 ----------------
  board_yaml_ = declare_parameter<std::string>("board_yaml", "");
  input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 0.5);
  axis_length_m_ = declare_parameter<double>("axis_length_m", 0.1);
  publish_debug_image_ = declare_parameter<bool>("publish_debug_image", true);
  RCLCPP_INFO(get_logger(), "board_yaml = '%s'（阶段② 才真正加载）", board_yaml_.c_str());

  // TODO(阶段②): 取消下面两行的注释，并在 board_config.cpp 里实现 load_board_config
  // config_ = load_board_config(board_yaml_);
  // detector_ = std::make_unique<CharucoDetector>(config_);

  // ---------------- 订阅 / 发布 ----------------
  // SensorDataQoS = BEST_EFFORT + keep_last(1)，必须和回放节点一致，
  // 否则两边 QoS 不兼容会"静默不通信"（没报错、没数据）。
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);

  sub_image_ = create_subscription<sensor_msgs::msg::Image>(
    "/camera/front/capture", qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { on_image(msg); });

  sub_camera_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/front/camera_info", qos,
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { on_camera_info(msg); });

  pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "/recognition/board_pose", qos);
  pub_debug_image_ = create_publisher<sensor_msgs::msg::Image>(
    "/recognition/debug_image", qos);
  pub_observation_ = create_publisher<interfaces::msg::BoardObservation>(
    "/recognition/board_observation", qos);

  // ---------------- 看门狗 ----------------
  // 图像断了也要继续发状态，所以不能只依赖图像回调。
  watchdog_ = create_wall_timer(
    std::chrono::milliseconds(100), [this]() { check_timeout(); });

  RCLCPP_INFO(get_logger(), "board_recognition 已启动（骨架阶段，识别逻辑待实现）");
}

void RecognitionNode::on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  last_image_time_ = now();
  image_received_ = true;

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "收到图像 %ux%u encoding=%s step=%u（检测逻辑待实现）",
    msg->width, msg->height, msg->encoding.c_str(), msg->step);

  // TODO(阶段③④⑤): 按 落地方案 §4.6 的顺序填
  //   1. cv_bridge::toCvShare(msg, "bgr8")
  //   2. 内参没就绪就发一条 pose_valid=false 的观测后 return
  //   3. Detection d = detector_->detect(image);
  //   4. PoseResult p = solve_pose(d, config_, camera_matrix_, dist_coeffs_);
  //   5. p.valid 时才 publish_pose(msg->header, p)，并更新 last_pose_ / last_pose_stamp_
  //   6. publish_observation(msg->header, p.valid, false, d.tag_ids);
  //   7. publish_debug(msg->header, 画好的图)
}

void RecognitionNode::on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
  // 内参只来一次（回放节点每帧也发，但内容不变），这里缓存成 cv::Mat 供 PnP 用。
  // 注意 k 是 std::array<double, 9>，d 是 std::vector<double>，都要逐个搬。
  camera_matrix_ = cv::Mat(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      camera_matrix_.at<double>(r, c) = msg->k[static_cast<std::size_t>(r) * 3U + static_cast<std::size_t>(c)];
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

  // TODO(阶段⑥): 超时也要发 BoardObservation：
  //   input_stale = true, pose_valid = false, tag_ids 为空,
  //   last_pose / last_pose_stamp 保持不动（"never refresh when stale"）,
  //   header.stamp 用 now()（不是上一帧图像的时间戳）。
  //   并在调试图上叠加 "STALE  age=%.1fs"（可选）。
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 2000, "输入超时 %.1f s（应发 input_stale=true）", age);
}

void RecognitionNode::publish_observation(
  const std_msgs::msg::Header & header,
  bool pose_valid,
  bool input_stale,
  const std::vector<int> & tag_ids)
{
  // TODO(阶段⑥): 对着 msg 定义填 7 个字段，别漏
  //   msg.header = header;
  //   msg.tag_ids = tag_ids;
  //   msg.pose_valid = pose_valid;
  //   msg.has_last_pose = has_last_pose_;
  //   msg.input_stale = input_stale;
  //   msg.last_pose = last_pose_;
  //   msg.last_pose_stamp = last_pose_stamp_;
  //   msg.pose_age_sec = has_last_pose_
  //       ? (now() - rclcpp::Time(last_pose_stamp_)).seconds()
  //       : -1.0;
  (void)header;
  (void)pose_valid;
  (void)input_stale;
  (void)tag_ids;
}

void RecognitionNode::publish_pose(
  const std_msgs::msg::Header & header,
  const PoseResult & pose)
{
  // TODO(阶段④⑤): 组 PoseStamped 并发布
  //   msg.header = header;                     // ★ 沿用图像时间戳，不能用 now()
  //   msg.pose.position.x = pose.tvec[0]; ...
  //   // rvec -> 四元数，推荐用 tf2：
  //   //   tf2::Quaternion q; q.setRotation(tf2::Vector3(r0,r1,r2), cv::norm(rvec));
  //   //   msg.pose.orientation = tf2::toMsg(q);  // 记得归一化
  //   pub_pose_->publish(msg);
  (void)header;
  (void)pose;
}

void RecognitionNode::publish_debug(
  const std_msgs::msg::Header & header,
  const cv::Mat & image)
{
  // TODO(阶段⑤): 画图 + 发布
  //   cv::aruco::drawDetectedMarkers(...)       // 标记边框
  //   cv::aruco::drawDetectedCornersCharuco(...) // 角点
  //   cv::drawFrameAxes(image, camera_matrix_, dist_coeffs_,
  //                     rvec, tvec_centre, axis_length_m_);  // RGB=XYZ 箭头
  //   cv::putText(...)                          // X/Y/Z 三位小数，失败时 "STALE age=..."
  //   cv_bridge::CvImage(header, "bgr8", image).toImageMsg(msg);
  //   pub_debug_image_->publish(msg);
  (void)header;
  (void)image;
}

}  // namespace board_recognition
