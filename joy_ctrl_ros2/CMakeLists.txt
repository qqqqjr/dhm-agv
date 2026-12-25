cmake_minimum_required(VERSION 3.8)
project(joy_ctrl_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# ---------------------------------------------------------------------------
# C++ node: turtle (port of ROS1 src/turtle.cpp)
# ---------------------------------------------------------------------------
add_executable(turtle src/turtle.cpp)
ament_target_dependencies(turtle rclcpp sensor_msgs geometry_msgs)
install(TARGETS turtle DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------------------
# Python nodes (installed as standalone executable scripts)
# ---------------------------------------------------------------------------
install(PROGRAMS
  scripts/joy_turtlebot.py
  scripts/joy_turtlesim.py
  scripts/carcontrol.py
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# Launch files
# ---------------------------------------------------------------------------
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
