from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('turn_enable', default_value='true'),
        DeclareLaunchArgument('turn_deg', default_value='90.0'),
        DeclareLaunchArgument('turn_speed', default_value='0.35'),
        DeclareLaunchArgument('turn_tolerance_deg', default_value='2.0'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('finish_distance', default_value='0.0'),
        DeclareLaunchArgument('child_log_interval', default_value='1.0'),

        Node(
            package='corridor_nav',
            executable='corridor_server_node.py',
            name='corridor_follow_server',
            output='screen',
            parameters=[{
                'turn_enable': LaunchConfiguration('turn_enable'),
                'turn_deg': LaunchConfiguration('turn_deg'),
                'turn_speed': LaunchConfiguration('turn_speed'),
                'turn_tolerance_deg': LaunchConfiguration('turn_tolerance_deg'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'finish_distance': LaunchConfiguration('finish_distance'),
                'child_log_interval': LaunchConfiguration('child_log_interval'),
            }],
        ),
    ])
