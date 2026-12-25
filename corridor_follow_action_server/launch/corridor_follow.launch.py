from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('robot_frame', default_value='base_link'),
        DeclareLaunchArgument('cmd_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('cmd_rate', default_value='50.0'),
        DeclareLaunchArgument('approach_speed', default_value='0.12'),
        DeclareLaunchArgument('follow_speed', default_value='0.06'),
        DeclareLaunchArgument('margin_safe', default_value='0.010'),
        DeclareLaunchArgument('margin', default_value='0.015'),
        DeclareLaunchArgument('kp', default_value='8.0'),
        DeclareLaunchArgument('ktheta', default_value='1.0'),
        DeclareLaunchArgument('k_head', default_value='0.8'),
        DeclareLaunchArgument('w_max', default_value='0.3'),
        DeclareLaunchArgument('max_wall_range', default_value='3.0'),
        DeclareLaunchArgument('min_points', default_value='8'),
        DeclareLaunchArgument('confirm_frames', default_value='5'),
        DeclareLaunchArgument('timeout', default_value='60.0'),
        DeclareLaunchArgument('barcode_topic', default_value='/barcode'),  # [MOD srv->action] 原: 无此行
        DeclareLaunchArgument('feedback_rate', default_value='10.0'),  # [MOD srv->action] 原: 无此行

        Node(
            package='corridor_follow_action_server',
            executable='corridor_follow_server_node.py',
            name='corridor_follow_action_server',
            output='screen',
            parameters=[{
                'scan_topic': LaunchConfiguration('scan_topic'),
                'robot_frame': LaunchConfiguration('robot_frame'),
                'cmd_topic': LaunchConfiguration('cmd_topic'),
                'cmd_rate': LaunchConfiguration('cmd_rate'),
                'approach_speed': LaunchConfiguration('approach_speed'),
                'follow_speed': LaunchConfiguration('follow_speed'),
                'margin_safe': LaunchConfiguration('margin_safe'),
                'margin': LaunchConfiguration('margin'),
                'kp': LaunchConfiguration('kp'),
                'ktheta': LaunchConfiguration('ktheta'),
                'k_head': LaunchConfiguration('k_head'),
                'w_max': LaunchConfiguration('w_max'),
                'max_wall_range': LaunchConfiguration('max_wall_range'),
                'min_points': LaunchConfiguration('min_points'),
                'confirm_frames': LaunchConfiguration('confirm_frames'),
                'timeout': LaunchConfiguration('timeout'),
                'barcode_topic': LaunchConfiguration('barcode_topic'),
                'feedback_rate': LaunchConfiguration('feedback_rate'),
            }],
        ),
    ])
