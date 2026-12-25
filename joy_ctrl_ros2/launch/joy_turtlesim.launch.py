from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 小乌龟仿真节点
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim_node',
            output='screen',
        ),
        # 手柄驱动节点
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
        ),
        # 控制节点
        Node(
            package='joy_ctrl_ros2',
            executable='joy_turtlesim.py',
            name='joy_turtlesim',
            output='screen',
            parameters=[{
                'linear_speed_limit': 1.0,
                'angular_speed_limit': 2.0,
            }],
        ),
    ])
