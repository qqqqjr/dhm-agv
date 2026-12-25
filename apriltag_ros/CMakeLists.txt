cmake_minimum_required(VERSION 3.8)
project(apriltag_ros)

find_package(ament_cmake REQUIRED)

# ===== Python 节点脚本 =====
# scripts/ 下所有 .py 都会被安装为可执行节点(新增脚本无需再改这里).
# 同时把 CRLF 行尾统一改成 LF: 从 Windows 拷过来的脚本 shebang 会变成 "python3\r",
# 在 Linux 上 exec 直接失败 (ros2 run 报 127).
file(GLOB _py_scripts ${CMAKE_CURRENT_SOURCE_DIR}/scripts/*.py)
foreach(_script IN LISTS _py_scripts)
  file(READ "${_script}" _script_content)
  if(_script_content MATCHES "\r")
    string(REGEX REPLACE "\r\n" "\n" _script_content "${_script_content}")
    string(REGEX REPLACE "\r" "\n" _script_content "${_script_content}")
    file(WRITE "${_script}" "${_script_content}")
    message(STATUS "[apriltag_ros] 行尾已修正为 LF: ${_script}")
  endif()
endforeach()

install(PROGRAMS
  ${_py_scripts}
  DESTINATION lib/${PROJECT_NAME}
)

# 纯 Python 检测库: 与节点安装在同一目录, 节点可直接 import apriltag_python
install(DIRECTORY scripts/apriltag_python
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
