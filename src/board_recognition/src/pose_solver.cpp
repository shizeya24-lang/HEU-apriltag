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

  // TODO(阶段④): 解算 + 平移
  //
  // 1) 角点不够就别解了（estimatePoseCharucoBoard 至少要 4 个非共线角点，
  //    失败时它不会写 rvec/tvec，所以必须看返回值）
  //      if (detection.charuco_corner_count < 4) return result;
  //
  // 2) 解 PnP（注意传的是"板坐标系"下的角点，OpenCV 自己会算）
  //      cv::Vec3d rvec, tvec;
  //      bool ok = cv::aruco::estimatePoseCharucoBoard(
  //          detection.charuco_corners, detection.charuco_ids, config.board,
  //          camera_matrix, dist_coeffs, rvec, tvec, false);
  //      if (!ok) return result;
  //
  // 3) rvec -> 旋转矩阵
  //      cv::Rodrigues(rvec, result.rotation);
  //
  // 4) ★ 把原点从"板的物理角"平移到"板中心"
  //      cv::Vec3d t_centre = tvec + result.rotation * config.centre_offset;
  //      result.rvec = rvec; result.tvec = t_centre; result.valid = true;
  //
  // 自检：media/Image_20261122192618491.bmp 平移后距离约 3.52 m（不平移是 3.05 m，错的）。
  // 自检：media/Image_20261122192652741.bmp 只有 4 个角点，应返回 valid=false。
  (void)detection;
  (void)config;
  (void)camera_matrix;
  (void)dist_coeffs;
  return result;
}

}  // namespace board_recognition
