#include "board_recognition/pose_solver.hpp"

#include <opencv2/calib3d.hpp>

namespace board_recognition
{

PoseResult solve_pose(
  const Detection & detection,
  const BoardConfig & config,
  const cv::Mat & camera_matrix,
  const cv::Mat & dist_coeffs)
{
  PoseResult result;

  // 至少 4 个非共线角点才可能解出位姿。
  if (!config.board || camera_matrix.empty() || dist_coeffs.empty() ||
      detection.charuco_corner_count < 4 || detection.charuco_corners.empty())
  {
    return result;
  }

  cv::Vec3d rvec;
  cv::Vec3d tvec;
  const bool ok = cv::aruco::estimatePoseCharucoBoard(
    detection.charuco_corners, detection.charuco_ids, config.board,
    camera_matrix, dist_coeffs, rvec, tvec, false);
  if (!ok) {
    // 失败时 rvec/tvec 不一定被赋值，保持 valid=false 即可。
    return result;
  }

  cv::Mat rotation_mat;
  cv::Rodrigues(rvec, rotation_mat);
  cv::Matx33d rotation;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      rotation(r, c) = rotation_mat.at<double>(r, c);
    }
  }

  // OpenCV 解出的 tvec 是"板物理角"的位置；作业要求板中心为原点，
  // 板中心在板坐标系里的坐标是 centre_offset，转换到相机系：t_centre = t + R * offset。
  cv::Vec3d t_centre = tvec;
  for (int r = 0; r < 3; ++r) {
    t_centre[r] += rotation(r, 0) * config.centre_offset[0] +
                   rotation(r, 1) * config.centre_offset[1] +
                   rotation(r, 2) * config.centre_offset[2];
  }

  result.valid = true;
  result.rvec = rvec;
  result.tvec = t_centre;
  result.rotation = rotation;
  return result;
}

}  // namespace board_recognition
