"""
run_ascamera.launch.py
替代 run_ascamera_node.sh, 自动设置 SDK 库路径并启动 ascamera 相机节点

用法:
  cd ~/ros2_ws
  source install/setup.bash
  ros2 launch ascamera run_ascamera.launch.py

原理: 获取当前平台的 GCC 目标架构, 将对应的 SDK 库目录加入 LD_LIBRARY_PATH
      (等价于 run_ascamera_node.sh 中 export LD_LIBRARY_PATH=... 的操作)
"""
import os
import subprocess
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def _get_gcc_target():
    """获取 GCC 目标架构, 例如 aarch64-linux-gnu 或 x86_64-linux-gnu"""
    try:
        out = subprocess.check_output(
            "gcc -v 2>&1 | grep 'Target:' | sed 's/Target: //g'",
            shell=True, timeout=5
        ).decode().strip()
        return out
    except Exception:
        return ""


def _find_pkg_src_dir():
    """
    定位 ascamera 源码目录(包含 libs/ 与 configurationfiles/):
    1. 环境变量 ASCAMERA_DIR
    2. 从 COLCON_PREFIX_PATH 推导 workspace 根 -> 顶层 ascamera/
    3. 从当前 launch 文件位置反推
    """
    env_dir = os.environ.get("ASCAMERA_DIR", "")
    if env_dir and os.path.isdir(os.path.join(env_dir, "libs")):
        return env_dir

    # COLCON_PREFIX_PATH = <ws>/install, workspace 根在其上一级
    colcon_prefix = os.environ.get("COLCON_PREFIX_PATH", "")
    if colcon_prefix:
        ws_root = os.path.dirname(colcon_prefix.split(os.pathsep)[0])
        # ascamera 可能位于顶层、src/ 下、或嵌套在 dy_pointcloud_to_laserscan 下
        for cand in (os.path.join(ws_root, "ascamera"),
                     os.path.join(ws_root, "src", "ascamera"),
                     os.path.join(ws_root, "src", "dy_pointcloud_to_laserscan",
                                  "ascamera")):
            if os.path.isdir(os.path.join(cand, "libs")):
                return cand

    # 兜底: 从源码目录反推
    # launch 文件位于 <pkg_root>/launch/ 下, 向上"一"级即 ascamera 包根目录(包含 libs/).
    # 无论包位于 src/ascamera 还是嵌套在其他包中, 该推导均成立(原先向上三级是错的).
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_root = os.path.normpath(os.path.join(launch_dir, ".."))
    if os.path.isdir(os.path.join(pkg_root, "libs")):
        return pkg_root

    return ""


def generate_launch_description():
    pkg_src_dir = _find_pkg_src_dir()

    # 设置 SDK 库路径
    gcc_target = _get_gcc_target()
    lib_dir = os.path.join(pkg_src_dir, "libs", "lib", gcc_target)
    ld_path = os.environ.get("LD_LIBRARY_PATH", "")
    if os.path.isdir(lib_dir):
        ld_path = f"{lib_dir}:{ld_path}" if ld_path else lib_dir
    else:
        print(f"[run_ascamera] 警告: SDK 库目录不存在: {lib_dir}")

    # 配置文件路径
    config_dir = os.path.join(pkg_src_dir, "configurationfiles")

    return LaunchDescription([
        SetEnvironmentVariable(name="LD_LIBRARY_PATH", value=ld_path),
        Node(
            namespace="ascamera",
            package="ascamera",
            executable="ascamera_node",
            respawn=True,
            output="both",
            parameters=[{"confiPath": config_dir}]
        ),
    ])
