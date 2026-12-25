cmake_minimum_required(VERSION 3.16)
project(board_recognition)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
# 注意：aruco 必须显式列出来，否则链接期才报 undefined reference
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

add_library(board_recognition SHARED
  src/board_config.cpp
  src/charuco_detector.cpp
  src/pose_solver.cpp
  src/recognition_node.cpp
)
target_compile_features(board_recognition PRIVATE cxx_std_20)
target_compile_options(board_recognition PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_recognition PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(board_recognition
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  std_msgs
  builtin_interfaces
  interfaces
  cv_bridge
)
target_link_libraries(board_recognition ${OpenCV_LIBS})

rclcpp_components_register_nodes(board_recognition "board_recognition::RecognitionNode")

add_executable(board_recognition_node src/main.cpp)
target_compile_features(board_recognition_node PRIVATE cxx_std_20)
# 库的头目录是 PRIVATE，不会传给 exe，所以这里要再写一次。
target_include_directories(board_recognition_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(board_recognition_node rclcpp)
target_link_libraries(board_recognition_node board_recognition ${OpenCV_LIBS})

install(TARGETS board_recognition
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS board_recognition_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
