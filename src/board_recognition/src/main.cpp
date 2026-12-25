#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "board_recognition/recognition_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<board_recognition::RecognitionNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
