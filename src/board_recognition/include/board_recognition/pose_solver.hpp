#ifndef BOARD_RECOGNITION__POSE_SOLVER_HPP_
#define BOARD_RECOGNITION__POSE_SOLVER_HPP_

#include <opencv2/core.hpp>

#include "board_recognition/board_config.hpp"
#include "board_recognition/charuco_detector.hpp"

namespace board_recognition
{

/// 一帧的解算结果。
struct PoseResult
{
  bool valid{false};                            // 是否解算成功
  cv::Vec3d rvec{0.0, 0.0, 0.0};                // 板相对相机的旋转向量
  cv::Vec3d tvec{0.0, 0.0, 0.0};                // 板中心在相机系下的位置（已平移，单位米）
  cv::Matx33d rotation{cv::Matx33d::eye()};     // rvec 转出来的旋转矩阵
};

/// 用 ChArUco 角点做 PnP，并把原点从板角平移到板中心。
/// 失败时返回 valid=false，且不要写 rvec/tvec（调用方会沿用它上一次的值）。
PoseResult solve_pose(
  const Detection & detection,
  const BoardConfig & config,
  const cv::Mat & camera_matrix,
  const cv::Mat & dist_coeffs);

}  // namespace board_recognition

#endif  // BOARD_RECOGNITION__POSE_SOLVER_HPP_
