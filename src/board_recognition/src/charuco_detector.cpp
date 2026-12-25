#include "board_recognition/charuco_detector.hpp"

#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace board_recognition
{

CharucoDetector::CharucoDetector(const BoardConfig & config)
: board_(config.board)
{
  // 这块是"建对象"，不是业务逻辑，已经写好：
  //   board_ 直接用 config 里建好的小板子；dictionary 从板子上取；
  //   params_ 只创建一次，每帧复用（别在 detect() 里重建，很慢）。
  if (!board_) {
    throw std::runtime_error("CharucoBoard is null: load_board_config() 还没实现完");
  }
  dictionary_ = board_->dictionary;
  params_ = cv::aruco::DetectorParameters::create();
}

Detection CharucoDetector::detect(const cv::Mat & bgr)
{
  Detection result;

  // TODO(阶段③): 三步走，全部用 OpenCV 4.5.4 的 aruco API
  //
  // 1) 转灰度（彩色图直接喂 detectMarkers 会断言失败）
  //      cv::Mat gray;
  //      if (bgr.channels() == 3) cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  //      else gray = bgr;
  //
  // 2) 找 4x4 标记
  //      cv::aruco::detectMarkers(gray, dictionary_, result.marker_corners,
  //                               result.marker_ids, params_);
  //      // 检测不到时 marker_ids 是空的，后面不要硬用
  //
  // 3) 用标记插值出棋盘角点
  //      if (!result.marker_ids.empty()) {
  //        cv::aruco::interpolateCornersCharuco(
  //            result.marker_corners, result.marker_ids, gray, board_,
  //            result.charuco_corners, result.charuco_ids);
  //        result.charuco_corner_count = result.charuco_corners.rows;
  //      }
  //
  // 4) 顺手把 marker_ids 拍平成 std::vector<int> 存到 result.tag_ids，
  //    给 BoardObservation.tag_ids 用（注意 Mat 的类型是 CV_32S）
  //
  // 自检：对 media/Image_20261122192618491.bmp 应得到 16 个 marker、19 个 charuco 角点。
  (void)bgr;
  return result;
}

}  // namespace board_recognition
