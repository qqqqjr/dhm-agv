cmake_minimum_required(VERSION 3.8)
project(corridor_task_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(corridor_follow_server REQUIRED)


# 生成自定义服务接口 (goal_adapter 预处理结果)
rosidl_generate_interfaces(${PROJECT_NAME}
  srv/AdaptGoal.srv
  DEPENDENCIES geometry_msgs
)


# Install resource directories
install(DIRECTORY
  bt_xml launch config
  DESTINATION share/${PROJECT_NAME}
)

# Install Python nodes / modules
install(PROGRAMS
  scripts/goal_adapter.py
  scripts/goal_adapter_node.py
  DESTINATION lib/${PROJECT_NAME}
)


# Install C++ behavior-tree node
set(CORRIDOR_BT_SOURCES
    src/corridor_behaviors.cpp
)
set(TARGET_DEPENDS
    ament_index_cpp rclcpp rclcpp_action
    nav2_msgs behaviortree_cpp tf2 tf2_ros tf2_geometry_msgs yaml-cpp
    corridor_follow_server ${PROJECT_NAME}
)
include_directories(include)
add_executable(corridor_task_bt_node src/corridor_task_bt_node.cpp ${CORRIDOR_BT_SOURCES})
install(TARGETS
    corridor_task_bt_node
    DESTINATION lib/${PROJECT_NAME}
)
ament_target_dependencies(corridor_task_bt_node ${TARGET_DEPENDS})
target_link_libraries(corridor_task_bt_node ${YAML_CPP_LIBRARIES})

ament_package()
