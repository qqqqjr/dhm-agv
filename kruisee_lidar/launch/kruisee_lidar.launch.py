#!/usr/bin/env python3
#
# Copyright (c) 2022 ECOVACS
#
# Use of this source code is governed by a MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT
#

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('kruisee_lidar')

    # Parameters
    params = {
        'sdk_core_path': pkg_share,
        'topic': 'scan',
        'queue_size': 10,
        'frame_id': 'lidar_link',
        # Point cloud type (choose one):
        'use_polar_coordinates': True,   # LaserScan format
        'use_cartesian_cooridnates': False,  # PointCloud format
    }

    kruisee_lidar_node = Node(
        package='kruisee_lidar',
        executable='kruisee_lidar_node',
        name='kruisee_lidar_node',
        output='screen',
        parameters=[params],
    )

    return LaunchDescription([
        kruisee_lidar_node,
    ])
