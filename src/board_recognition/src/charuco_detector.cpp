#include "board_recognition/charuco_detector.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace board_recognition
{

CharucoDetector::CharucoDetector(const BoardConfig & config)
: board_(config.board)
{
  if (!board_) {
    throw std::runtime_error("CharucoBoard is null: load_board_config() failed");
  }
  dictionary_ = board_->dictionary;
  // 参数对象只建一次，每帧复用；在 detect() 里重建会很慢。
  params_ = cv::aruco::DetectorParameters::create();
}

Detection CharucoDetector::detect(const cv::Mat & bgr)
{
  Detection result;
  if (bgr.empty()) {
    return result;
  }

  // detectMarkers 只接受灰度图，彩色图直接喂会断言失败。
  cv::Mat gray;
  if (bgr.channels() == 3) {
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  } else if (bgr.channels() == 4) {
    cv::cvtColor(bgr, gray, cv::COLOR_BGRA2GRAY);
  } else {
    gray = bgr;
  }

  cv::aruco::detectMarkers(gray, dictionary_, result.marker_corners, result.marker_ids, params_);

  if (result.marker_ids.empty()) {
    return result;
  }

  // marker_ids 是 CV_32S 的 Nx1 Mat，拍平到 vector<int> 给 BoardObservation.tag_ids 用。
  result.tag_ids.reserve(result.marker_ids.total());
  for (int i = 0; i < result.marker_ids.rows; ++i) {
    result.tag_ids.push_back(result.marker_ids.at<int>(i, 0));
  }
  std::sort(result.tag_ids.begin(), result.tag_ids.end());

  // 用已检出的 marker 插值出棋盘角点；返回值是插值出的角点数。
  cv::aruco::interpolateCornersCharuco(
    result.marker_corners, result.marker_ids, gray, board_,
    result.charuco_corners, result.charuco_ids);
  if (!result.charuco_corners.empty()) {
    result.charuco_corner_count = static_cast<std::size_t>(result.charuco_corners.rows);
  }
  return result;
}

}  // namespace board_recognition
