cmake_minimum_required(VERSION 3.8)
project(xy_pose_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclpy REQUIRED)

# ── 生成自定义 srv ──
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AlignPose.srv"
  DEPENDENCIES
)

# ── 安装 Python 节点 ──
install(PROGRAMS
  scripts/xy_pose_server_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME xy_pose_server
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
