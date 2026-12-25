cmake_minimum_required(VERSION 3.8)
project(corridor_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 生成服务接口
rosidl_generate_interfaces(${PROJECT_NAME}
  srv/FollowCorridor.srv
  srv/CorridorCommand.srv
  msg/CorridorCenter.msg
  DEPENDENCIES geometry_msgs std_msgs
)

# 安装 python 节点 (srv 接口由 rosidl_generate_interfaces 自动安装导入)
install(PROGRAMS
  scripts/corridor_server_node.py
  scripts/corridor_client.py
  scripts/corridor_viz.py
  scripts/corridor_follower.py
  scripts/corridor_track.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
