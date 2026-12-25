cmake_minimum_required(VERSION 3.5)
project(kruisee_lidar)

# Default to C++17 for ROS2 Humble
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable SDK_TEST mode to publish raw data for comparison
# add_definitions(-DSDK_TEST)

# SDK config file directory
add_definitions(-DSDK_CFG_FILES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/sdk_core/config")

# Config file name (without path)
add_definitions(-DCFG_FILE="kruisee_lidar.lua")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ── sdk_core library (ROS-independent) ──────────────────────────
add_subdirectory(sdk_core)

# ── ROS2 node ────────────────────────────────────────────────────
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/top/include
  ${CMAKE_CURRENT_SOURCE_DIR}/sdk_core/include
)

add_executable(kruisee_lidar_node
  top/src/main.cpp
  top/src/node.cpp
)

target_link_libraries(kruisee_lidar_node
  sdk_core
  ${rclcpp_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
)

ament_target_dependencies(kruisee_lidar_node
  rclcpp
  sensor_msgs
)

# ── Install ──────────────────────────────────────────────────────
# 所有 install() 必须写在顶层：sdk_core 是 add_subdirectory 进来的子项目，
# 在子目录里 install(TARGETS) 会与 ament 的 --symlink-install 冲突。

# sdk_core 动态库：可执行文件运行时需要能找到它
install(TARGETS sdk_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS kruisee_lidar_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY sdk_core/include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY sdk_core/config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
