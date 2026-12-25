cmake_minimum_required(VERSION 3.8)
project(agv_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

# 生成自定义服务接口
rosidl_generate_interfaces(${PROJECT_NAME}
  srv/PlanPath.srv
  srv/PlanFromYaml.srv
  srv/AgvCommand.srv
  DEPENDENCIES geometry_msgs nav_msgs
)

# 安装 python 节点
install(PROGRAMS
  scripts/global_planner_node.py
  scripts/plan_path_client.py
  scripts/clicked_point_listener.py
  scripts/nav2_planner_client.py
  scripts/nav2_planner_server.py
  scripts/nav2_plan_from_yaml_client.py
  scripts/path_tracker.py
  scripts/teb_tracker.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装被 nav2_planner_client 依赖的 python 模块
# (必须与入口脚本同目录, 运行时脚本所在目录会在 sys.path 上)
install(PROGRAMS
  scripts/path_smoother.py
  scripts/nav_executor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
