cmake_minimum_required(VERSION 3.8)
project(dy_pointcloud_to_laserscan)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-O3 -Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

add_library(dy_pointcloud_to_laserscan SHARED
  src/dy_pointcloud_to_laserscan_node.cpp)
ament_target_dependencies(dy_pointcloud_to_laserscan
  rclcpp rclcpp_components sensor_msgs tf2 tf2_ros tf2_sensor_msgs)
target_include_directories(dy_pointcloud_to_laserscan PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_definitions(dy_pointcloud_to_laserscan PRIVATE
  DY_POINTCLOUD_TO_LASERSCAN_BUILDING_LIBRARY)
rclcpp_components_register_node(dy_pointcloud_to_laserscan
  PLUGIN "dy_pointcloud_to_laserscan::DyPointCloudToLaserScanNode"
  EXECUTABLE dy_pointcloud_to_laserscan_node)

install(TARGETS dy_pointcloud_to_laserscan
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# 安装 Python 节点脚本(窄道中线可视化 + 相机-雷达外参标定), 注册为可执行节点
install(PROGRAMS
  src/corridor_viz.py
  scripts/calibrate_camera_lidar.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
