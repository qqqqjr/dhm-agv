import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 引入 ascamera 相机节点(发布深度点云) 与 点云转激光节点
    scan_launch_path = os.path.join(
        get_package_share_directory('dy_pointcloud_to_laserscan'),
        'launch',
        'dy_scan_launch.py',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(scan_launch_path),
        ),
        # 发布 base_link -> ascamera1 静态 TF,
        # 让旧版 corridor_viz 的 marker 能在 RViz 的 base_link/map/odom 视图里显示
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_ascamera1',
            output='screen',
            arguments=['0.43', '0.0', '0.40', '0.0', '0.0', '0.0',
                       'base_link', 'ascamera1'],
        ),
        Node(
            package='dy_pointcloud_to_laserscan',
            executable='corridor_viz.py',
            name='corridor_viz',
            output='screen',
            parameters=[{
                # 订阅相机转出的伪激光
                'scan_topic': '/scan_camera',
                # 点云已转到 ascamera1 且角度为雷达约定,
                # 直接用该 frame 当机器人系, 避免 base_link TF 问题
                'robot_frame': 'ascamera1',
                'viz_topic': 'corridor_viz',
                'merged_topic': 'corridor_viz_merged',
                'center_topic': 'corridor_center',
                'viz_rate': 10.0,
                # ===== 窄道几何参数 =====
                'corridor_width': 0.60,
                'width_tolerance': 0.20,
                'max_single_wall_dist': 0.80,
                'max_wall_angle_deg': 25.0,
                'max_parallel_diff_deg': 30.0,
                'min_points': 3,
                'min_segment_length': 0.02,
                'max_wall_range': 5.0,
                # ===== 平滑 =====
                'smooth_alpha': 0.4,
                'max_track_dist': 0.30,
                'max_miss': 15,
            }],
        ),
    ])
