from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_length', default_value='0.80'),
        DeclareLaunchArgument('vehicle_width', default_value='0.57'),
        DeclareLaunchArgument('footprint_padding', default_value='0.03'),
        DeclareLaunchArgument('inflation_radius', default_value='0.35'),
        DeclareLaunchArgument('obstacle_threshold', default_value='200'),
        DeclareLaunchArgument('enable_vehicle_inflation', default_value='true'),
        DeclareLaunchArgument('spline_resolution', default_value='0.05'),
        Node(
            package='agv_nav',
            executable='global_planner_node.py',
            name='global_planner_node',
            output='screen',
            parameters=[{
                'costmap_topic': '/global_costmap/costmap_raw',
                'global_frame': 'map',
                'vehicle_length': LaunchConfiguration('vehicle_length'),
                'vehicle_width': LaunchConfiguration('vehicle_width'),
                'footprint_padding': LaunchConfiguration('footprint_padding'),
                'inflation_radius': LaunchConfiguration('inflation_radius'),
                'obstacle_threshold': LaunchConfiguration('obstacle_threshold'),
                'enable_vehicle_inflation': LaunchConfiguration('enable_vehicle_inflation'),
                'spline_resolution': LaunchConfiguration('spline_resolution'),
            }],
        )
    ])
