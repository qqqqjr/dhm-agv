from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='agv_nav',
            executable='nav2_planner_server.py',
            name='nav2_planner_server',
            output='screen',
            parameters=[{
                'planner_action': 'compute_path_through_poses',
                'global_frame': 'map',
                'use_start': True,
            }],
        )
    ])
