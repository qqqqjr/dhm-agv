#!/usr/bin/env python3
# 速度平滑节点 launch
# 作用: 订阅 /cmd_vel (Nav2 controller输出), 平滑限速后转发为 /cmd_vel_smoothed
# 底盘控制器应订阅 /cmd_vel_smoothed
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('nav2_bringup')
    param_file = os.path.join(pkg_share, 'config', 'velocity_smoother_params.yaml')

    velocity_smoother_node = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[param_file],
        remappings=[
            # 输入: controller_server 发布的速度
            ('cmd_vel', '/cmd_vel'),
            # 输出: 平滑后的速度 (底盘订阅这个)
            ('cmd_vel_smoothed', '/cmd_vel_smoothed'),
        ]
    )

    return LaunchDescription([velocity_smoother_node])
