"""一键启动: 相机 + AprilTag 回环校正。

用法:
  ros2 launch apriltag_ros apriltag_relocalize.launch.py

  # 若相机已由其它 launch 启动(避免重复启动冲突):
  ros2 launch apriltag_ros apriltag_relocalize.launch.py start_camera:=false

参数集中在 config/apriltag_localizer.yaml
(自动校正开关 auto_correct 也在那里)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('apriltag_ros')
    params_file = os.path.join(pkg_share, 'config', 'apriltag_localizer.yaml')

    start_camera = LaunchConfiguration('start_camera')

    # 相机: 直接复用 ascamera 自己的 launch(它会自动设置 SDK 库路径与配置文件路径)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ascamera'),
                         'launch', 'run_ascamera.launch.py')),
        condition=IfCondition(start_camera),
    )

    localizer = Node(
        package='apriltag_ros',
        executable='apriltag_localizer_node.py',
        name='apriltag_localizer_node',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_camera', default_value='true',
            description='是否同时启动相机(true/false)'),
        camera_launch,
        localizer,
    ])
