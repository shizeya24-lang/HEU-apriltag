#include "board_recognition/board_config.hpp"

#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace board_recognition
{

cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary_from_name(const std::string & name)
{
  // 只列出常用字典；作业用的是 DICT_4X4_50。
  // 名字写错时直接抛异常，避免悄悄用默认字典导致"检测不到标"。
  static const std::unordered_map<std::string, cv::aruco::PREDEFINED_DICTIONARY_NAME> kNames = {
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
    {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
    {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
    {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
    {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
    {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
    {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
    {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
    {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
    {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
    {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
  };

  const auto it = kNames.find(name);
  if (it == kNames.end()) {
    throw std::invalid_argument("unsupported aruco dictionary: " + name);
  }
  return it->second;
}

BoardConfig load_board_config(const std::string & yaml_path)
{
  if (yaml_path.empty()) {
    throw std::runtime_error("board_yaml is empty; pass config/board.yaml");
  }

  // board.yaml 是 OpenCV FileStorage 格式（首行 %YAML:1.0），不能换成 yaml-cpp 读。
  cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    throw std::runtime_error("Could not open board config: " + yaml_path);
  }

  BoardConfig cfg;
  cfg.dictionary_name = fs["dictionary"].string();
  cfg.squares_x = static_cast<int>(fs["squares_x"].real());
  cfg.squares_y = static_cast<int>(fs["squares_y"].real());
  cfg.square_length_m = static_cast<float>(fs["square_length_m"].real());
  cfg.marker_length_m = static_cast<float>(fs["marker_length_m"].real());

  // marker_ids 为空数组时不读，使用 OpenCV 默认的连续 ID（0..17）。
  const cv::FileNode ids_node = fs["marker_ids"];
  if (!ids_node.empty() && ids_node.isSeq()) {
    for (const auto & node : ids_node) {
      cfg.marker_ids.push_back(static_cast<int>(node.real()));
    }
  }

  if (cfg.dictionary_name.empty() || cfg.squares_x <= 0 || cfg.squares_y <= 0 ||
      cfg.square_length_m <= 0.0F || cfg.marker_length_m <= 0.0F ||
      cfg.marker_length_m > cfg.square_length_m)
  {
    throw std::runtime_error("invalid board config: " + yaml_path);
  }

  const auto dict = cv::aruco::Dictionary::get(dictionary_from_name(cfg.dictionary_name));
  cfg.board = cv::aruco::CharucoBoard::create(
    cfg.squares_x, cfg.squares_y, cfg.square_length_m, cfg.marker_length_m, dict);
  if (!cfg.board) {
    throw std::runtime_error("failed to create CharucoBoard from " + yaml_path);
  }

  // 自定义 ID：数量必须与板上 marker 数一致（6x6 板 = 18 个），再按 objPoints 顺序写入。
  if (!cfg.marker_ids.empty()) {
    if (cfg.marker_ids.size() != cfg.board->ids.size()) {
      throw std::runtime_error(
        "marker_ids size " + std::to_string(cfg.marker_ids.size()) +
        " does not match board marker count " + std::to_string(cfg.board->ids.size()));
    }
    cfg.board->setIds(cfg.marker_ids);
  }

  // 原点从板的物理角平移到板中心：板边长 = 方格数 × 方格边长。
  cfg.centre_offset = cv::Vec3d(
    cfg.squares_x * cfg.square_length_m / 2.0,
    cfg.squares_y * cfg.square_length_m / 2.0,
    0.0);
  return cfg;
}

}  // namespace board_recognition
