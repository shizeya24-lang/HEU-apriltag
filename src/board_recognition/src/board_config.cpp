#include "board_recognition/board_config.hpp"

#include <stdexcept>
#include <string>

namespace board_recognition
{

cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary_from_name(const std::string & name)
{
  // TODO(阶段②): 把 yaml 里的字符串映射成枚举。
  //   yaml 里写的是 "DICT_4X4_50"，你要返回 cv::aruco::DICT_4X4_50。
  //   建议用 if 链或 std::map<std::string, int>，未知名字抛 std::invalid_argument。
  //   现在先固定返回 4X4_50，保证骨架能编译。
  if (name == "DICT_4X4_50") {
    return cv::aruco::DICT_4X4_50;
  }
  throw std::invalid_argument("unsupported dictionary: " + name);
}

BoardConfig load_board_config(const std::string & yaml_path)
{
  // TODO(阶段②): 用 cv::FileStorage 读 config/board.yaml
  //
  //   cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
  //   if (!fs.isOpened()) throw std::runtime_error(...);
  //   cfg.dictionary_name = fs["dictionary"].string();          // .string() 不是 .real()
  //   cfg.squares_x       = static_cast<int>(fs["squares_x"].real());
  //   cfg.squares_y       = static_cast<int>(fs["squares_y"].real());
  //   cfg.square_length_m = static_cast<float>(fs["square_length_m"].real());
  //   cfg.marker_length_m = static_cast<float>(fs["marker_length_m"].real());
  //   // marker_ids 是空数组，可以读也可以先跳过后校验
  //
  //   auto dict = cv::aruco::Dictionary::get(dictionary_from_name(cfg.dictionary_name));
  //   cfg.board = cv::aruco::CharucoBoard::create(
  //       cfg.squares_x, cfg.squares_y, cfg.square_length_m, cfg.marker_length_m, dict);
  //   cfg.centre_offset = {cfg.squares_x * cfg.square_length_m / 2.0,
  //                        cfg.squares_y * cfg.square_length_m / 2.0, 0.0};
  //
  // 自检：加载 config/board.yaml 后应打印
  //   DICT_4X4_50  6x6  square=0.150  marker=0.120  centre=(0.450, 0.450, 0.000)
  //   且 cfg.board->objPoints.size() 应为 18
  (void)yaml_path;

  BoardConfig cfg;
  cfg.dictionary_name = "DICT_4X4_50";   // 占位，阶段② 改成从文件读
  cfg.squares_x = 6;
  cfg.squares_y = 6;
  cfg.square_length_m = 0.15F;
  cfg.marker_length_m = 0.12F;
  return cfg;   // 注意：这一版还没有 cfg.board，检测前必须补上
}

}  // namespace board_recognition
