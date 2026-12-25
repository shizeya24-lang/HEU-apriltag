#ifndef BOARD_RECOGNITION__CHARUCO_DETECTOR_HPP_
#define BOARD_RECOGNITION__CHARUCO_DETECTOR_HPP_

#include <cstddef>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

#include "board_recognition/board_config.hpp"

namespace board_recognition
{

/// 一帧的检测结果。
struct Detection
{
  std::vector<std::vector<cv::Point2f>> marker_corners;  // 每个 marker 的 4 个角
  cv::Mat marker_ids;                                    // CV_32S, Nx1
  cv::Mat charuco_corners;                               // CV_32FC2, Mx1（插值出的棋盘角点）
  cv::Mat charuco_ids;                                   // CV_32S, Mx1
  std::size_t charuco_corner_count{0};                   // = charuco_corners.rows
  std::vector<int> tag_ids;                              // marker_ids 拍平并升序排列后的 int 列表
};

class CharucoDetector
{
public:
  /// 构造时按板子参数建好 detector 与参数对象（只做一次，别每帧重建）。
  explicit CharucoDetector(const BoardConfig & config);

  /// 输入 BGR 图，输出本帧检测结果。内部要先转灰度。
  Detection detect(const cv::Mat & bgr);

private:
  cv::Ptr<cv::aruco::CharucoBoard> board_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> params_;
};

}  // namespace board_recognition

#endif  // BOARD_RECOGNITION__CHARUCO_DETECTOR_HPP_
