"""启动 AprilTag 回环校正节点。

参数集中在 config/apriltag_localizer.yaml。

用法:
  ros2 launch apriltag_ros apriltag_localizer.launch.py

任务完成后触发一次校正:
  ros2 service call /apriltag_localizer_node/relocalize std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('apriltag_ros')
    params_file = os.path.join(pkg_share, 'config', 'apriltag_localizer.yaml')

    # 可选: 顺便把相机拉起来(相机已在别处运行时不要开, 会重复启动)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ascamera'),
            'launch', 'run_ascamera.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_camera', default_value='false',
            description='是否同时启动 ascamera 相机(相机已在跑时保持 false)'),
        camera_launch,
        # 话题名默认与 ascamera(run_ascamera.launch.py, namespace=ascamera) 一致。
        # 若你的相机命名空间不同, 用 ros2 topic list | grep ascamera 查一下再覆盖:
        #   ros2 launch apriltag_ros apriltag_localizer.launch.py \
        #       image_topic:=<实际的 rgb 图话题>
        DeclareLaunchArgument(
            'image_topic',
            default_value='/ascamera/camera_publisher/rgb0/image'),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/ascamera/camera_publisher/rgb0/camera_info'),
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/ascamera/camera_publisher/depth0/image_raw'),
        DeclareLaunchArgument(
            'once', default_value='false',
            description='一次性回环校正: 校正 -> 复测验证 -> 自动退出(不常驻)。'
                        '用于"任务完成后校正好就结束", 无需另开终端和 Ctrl+C'),
        Node(
            package='apriltag_ros',
            executable='apriltag_localizer_node.py',
            name='apriltag_localizer_node',
            output='screen',
            parameters=[
                params_file,
                {'image_topic': LaunchConfiguration('image_topic'),
                 'camera_info_topic': LaunchConfiguration('camera_info_topic'),
                 'depth_topic': LaunchConfiguration('depth_topic'),
                 'once_mode': ParameterValue(LaunchConfiguration('once'),
                                             value_type=bool)},
            ],
            # 节点退出后连 launch 一起结束 -> once 模式下"验证通过自动退出"
            on_exit=Shutdown(),
        ),
    ])
