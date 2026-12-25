cmake_minimum_required(VERSION 3.8)
project(auto_dock_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# 自定义 msg: DockPose (顶点/轴方向/半角/置信度)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/DockPose.msg
  DEPENDENCIES geometry_msgs std_msgs
)

# 安装 python 节点
# scripts/ 下所有 .py 都会被安装为可执行节点(新增/拷回的节点无需再改这里).
# 同时把 CRLF 行尾统一改成 LF: Windows 拷过来的脚本 shebang 会变成 "python3\r",
# 在 Linux 上 exec 直接失败 (ros2run 报 127).
file(GLOB _dock_py_scripts ${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py)
foreach(_script IN LISTS _dock_py_scripts)
  file(READ "${_script}" _script_content)
  if(_script_content MATCHES "\r")
    string(REGEX REPLACE "\r\n" "\n" _script_content "${_script_content}")
    string(REGEX REPLACE "\r" "\n" _script_content "${_script_content}")
    file(WRITE "${_script}" "${_script_content}")
    message(STATUS "[auto_dock_vision] 行尾已修正为 LF: ${_script}")
  endif()
endforeach()

install(PROGRAMS
  ${_dock_py_scripts}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()