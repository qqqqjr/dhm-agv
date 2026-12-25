#!/usr/bin/env bash
# =============================================================
# AGV 开机自启启动脚本
# 用途：source ROS 环境后聚合启动 base + car_control 两个 launch
# 部署路径（请按实际修改）：
#   ROS_DISTRO : /opt/ros/humble
#   WORKSPACE  : /home/ztl/agv_robot
# =============================================================
set -e

# --- 可配置项 ---
ROS_DISTRO="${ROS_DISTRO:-humble}"
WORKSPACE="/home/ztl/agv_robot"
LAUNCH_PACKAGE="agv_bringup"
LAUNCH_FILE="bringup.launch.py"
# ----------------

# 启动前是否等待几秒，等待网卡/串口就绪（按需开启）
# sleep 5

echo "[start_agv] sourcing ROS ${ROS_DISTRO} ..."
source "/opt/ros/${ROS_DISTRO}/setup.bash"

echo "[start_agv] sourcing workspace ${WORKSPACE} ..."
source "${WORKSPACE}/install/setup.bash"

echo "[start_agv] launching ${LAUNCH_PACKAGE}/${LAUNCH_FILE} ..."
ros2 launch "${LAUNCH_PACKAGE}" "${LAUNCH_FILE}"
