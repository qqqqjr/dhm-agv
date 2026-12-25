cmake_minimum_required(VERSION 3.8)
project(corridor_follow_action_server)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)  # [MOD srv->action] 原: 无此行(生成 action 接口需 action_msgs)

# 生成服务接口
rosidl_generate_interfaces(${PROJECT_NAME}
  action/FollowCorridor.action  # [MOD srv->action] 原: srv/FollowCorridor.srv
  msg/CorridorCenter.msg
  DEPENDENCIES geometry_msgs std_msgs action_msgs  # [MOD srv->action] 原: DEPENDENCIES geometry_msgs std_msgs
)

# 安装 python 节点 (srv 接口由 rosidl_generate_interfaces 自动安装导入)
install(PROGRAMS
  scripts/corridor_follow_server_node.py
  scripts/corridor_viz.py
  scripts/corridor_follower.py
  scripts/corridor_track.py
  scripts/corridor_pipeline.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
