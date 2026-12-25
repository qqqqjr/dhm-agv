#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('front_topic', default_value='/scan'),
        DeclareLaunchArgument('back_topic', default_value='/scan2'),
        DeclareLaunchArgument('fused_topic', default_value='/scan3'),
        DeclareLaunchArgument('fused_frame', default_value='base_link'),
        DeclareLaunchArgument('output_resolution', default_value='0.0035'),
        DeclareLaunchArgument('range_min', default_value='0.05'),
        DeclareLaunchArgument('range_max', default_value='30.0'),
        DeclareLaunchArgument('slop', default_value='0.2'),

        Node(
            package='dual_scan_fusion',
            executable='scan_fusion_node',
            name='scan_fusion_node',
            output='screen',
            parameters=[{
                'scan_front_topic': LaunchConfiguration('front_topic'),
                'scan_back_topic': LaunchConfiguration('back_topic'),
                'fused_topic': LaunchConfiguration('fused_topic'),
                'fused_frame': LaunchConfiguration('fused_frame'),
                'output_resolution': LaunchConfiguration('output_resolution'),
                'range_min': LaunchConfiguration('range_min'),
                'range_max': LaunchConfiguration('range_max'),
                'slop': LaunchConfiguration('slop'),
            }],
        ),
    ])
