import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # 聚合 robot_mapping/base.launch.py
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('robot_mapping'),
                'launch',
                'base.launch.py'
            )
        )
    )

    # 聚合 joy_ctrl_ros2/car_control.launch.py
    car_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('joy_ctrl_ros2'),
                'launch',
                'car_control.launch.py'
            )
        )
    )

    return LaunchDescription([
        base_launch,
        car_control_launch,
    ])
