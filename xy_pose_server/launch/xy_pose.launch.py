#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Launch xy_pose_server 节点。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('robot_frame', default_value='rot_center_link'),
        DeclareLaunchArgument('pos_tolerance', default_value='0.01'),
        DeclareLaunchArgument('lin_speed_max', default_value='0.2'),
        DeclareLaunchArgument('ang_speed_max', default_value='0.3'),
        DeclareLaunchArgument('ang_speed_min', default_value='0.04'),
        DeclareLaunchArgument('turn_gate', default_value='0.26'),
        DeclareLaunchArgument('kv', default_value='0.3'),
        DeclareLaunchArgument('kp_turn', default_value='1.0'),
        DeclareLaunchArgument('kw', default_value='0.5'),

        Node(
            package='xy_pose_server',
            executable='xy_pose_server',
            name='xy_pose_server',
            output='screen',
            parameters=[{
                'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
                'map_frame': LaunchConfiguration('map_frame'),
                'robot_frame': LaunchConfiguration('robot_frame'),
                'pos_tolerance': LaunchConfiguration('pos_tolerance'),
                'lin_speed_max': LaunchConfiguration('lin_speed_max'),
                'ang_speed_max': LaunchConfiguration('ang_speed_max'),
                'ang_speed_min': LaunchConfiguration('ang_speed_min'),
                'turn_gate': LaunchConfiguration('turn_gate'),
                'kv': LaunchConfiguration('kv'),
                'kp_turn': LaunchConfiguration('kp_turn'),
                'kw': LaunchConfiguration('kw'),
            }],
        ),
    ])
