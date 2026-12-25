import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # 启动 lslidar (lsn10p) 雷达，frame_id: lidar2_link
    # lslidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             get_package_share_directory('lslidar_driver'),
    #             'launch',
    #             'lsn10p_launch.py'
    #         )
    #     )
    # )

    # 启动 ydlidar (TG) 雷达，使用默认参数 TG.yaml，frame_id: lidar1_link
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ydlidar_ros2_driver'),
                'launch',
                'ydlidar_launch.py'
            )
        )
    )
    # ydlidar2_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(
    #             get_package_share_directory('ydlidar_ros2_driver'),
    #             'launch',
    #             'ydlidar.py'
    #         )
    #     )
    # )
    return LaunchDescription([
        # lslidar_launch,
        ydlidar_launch,
        # ydlidar2_launch,
    ])
