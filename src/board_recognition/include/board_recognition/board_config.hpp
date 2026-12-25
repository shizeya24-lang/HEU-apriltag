#ifndef BOARD_RECOGNITION__BOARD_CONFIG_HPP_
#define BOARD_RECOGNITION__BOARD_CONFIG_HPP_

#include <string>
#include <vector>

#include <opencv2/aruco/charuco.hpp>
#include <opencv2/aruco/dictionary.hpp>
#include <opencv2/core.hpp>

namespace board_recognition
{

/// 从 config/board.yaml 读出来的板子参数，以及据此建好的 OpenCV 板对象。
struct BoardConfig
{
  std::string dictionary_name;      // "DICT_4X4_50"
  int squares_x{0};                 // 6
  int squares_y{0};                 // 6
  float square_length_m{0.0F};      // 0.15
  float marker_length_m{0.0F};      // 0.12
  std::vector<int> marker_ids;      // 空 = 用 OpenCV 默认连续 ID（本题 0-17）

  /// OpenCV 的板对象，检测与解算都要用它
  cv::Ptr<cv::aruco::CharucoBoard> board;

  /// 板坐标系原点到板中心的平移量（米）。
  /// OpenCV 的原点在板的物理角上，而作业要求位姿以板中心为原点，
  /// 所以必须自己算这个偏移：{(nx*sq)/2, (ny*sq)/2, 0}，本题为 (0.45, 0.45, 0)。
  cv::Vec3d centre_offset{0.0, 0.0, 0.0};
};

/// 把 yaml 里的字符串字典名映射成 OpenCV 的枚举。
/// 未知名字要抛异常，别静默返回默认值。
cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary_from_name(const std::string & name);

/// 读取 config/board.yaml（注意：这是 OpenCV FileStorage 格式，首行是 %YAML:1.0）。
/// 读不到文件、字段缺失、参数不自洽都要抛异常。
BoardConfig load_board_config(const std::string & yaml_path);

}  // namespace board_recognition

#endif  // BOARD_RECOGNITION__BOARD_CONFIG_HPP_
