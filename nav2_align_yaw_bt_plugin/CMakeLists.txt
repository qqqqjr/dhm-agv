cmake_minimum_required(VERSION 3.8)
project(nav2_align_yaw_bt_plugin)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaw_align_server REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

# 编译 BT 插件共享库
add_library(${PROJECT_NAME} SHARED
  src/align_yaw_service.cpp
)

# ★关键: 导出 BT_RegisterNodesFromPlugin 符号, 否则 bt_navigator 找不到插件
target_compile_definitions(${PROJECT_NAME} PRIVATE BT_PLUGIN_EXPORT)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  nav2_behavior_tree
  nav2_util
  geometry_msgs
  tf2
  tf2_geometry_msgs
  yaw_align_server
  behaviortree_cpp_v3
)

# 安装规则
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
