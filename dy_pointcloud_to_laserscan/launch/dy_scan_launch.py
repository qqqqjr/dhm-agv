import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 引入 ascamera 相机节点(发布深度点云)
    ascamera_launch_path = os.path.join(
        get_package_share_directory('ascamera'),
        'launch',
        'run_ascamera.launch.py',
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ascamera_launch_path),
        ),
        Node(
            package='dy_pointcloud_to_laserscan',
            executable='dy_pointcloud_to_laserscan_node',
            name='dy_pointcloud_to_laserscan',
            output='screen',
            parameters=[{
                'target_frame': 'ascamera1',
                'transform_tolerance': 0.1,
                # 投影面: depth (深度相机光学坐标系 x右/y下/z前),
                # 内部转成雷达角度约定: angle=atan2(-x,z), 前向0°, 左正右负,
                # 和 corridor_viz 的 front_min/max=±90° 完全匹配, 左右对称。
                'ground_plane': 'depth',
                # ===== 高度过滤: depth 模式高度轴是 y(相机垂直方向) =====
                # 放宽高度范围, 让更多点进来
                'min_height': -2.0,
                'max_height': 2.0,
                # 前方半圆: 前向0°±90°, 覆盖左/右两侧墙
                'angle_min': -1.5708,
                'angle_max': 1.5708,
                'angle_increment': 0.003,    # 高角度分辨率(约1000点), 窄道分辨两侧墙
                'scan_time': 0.167,
                'range_min': 0.0,
                'range_max': 3.0,   # 聚焦中近距离, 减少远距离影响
                'intensity_min': 0.0,
                'intensity_max': 1e9,
                'always_subscribe': True,
                # 点云单帧约 4.9MB, 队列保持最小(默认=CPU核数会缓存 8 帧≈40MB)
                'queue_size': 2,
                # ===== 稳定性优化(抑制抖动/乱跳) =====
                'smooth_enable': True,
                'filter_percentile': 0.25,   # 每扇区取最近25%代表
                'smooth_alpha': 0.25,        # EMA平滑系数, 调低更平滑
                'jump_threshold': 0.5,       # 帧间跳变抑制阈值(m), 调大抑制大跳变
                # ===== 窄道清晰度优化(提升窄道成像清晰度) =====
                'narrow_enhance_enable': True,  # 窄道增强总开关
                'sector_stat': 'median',        # 扇区取中位数, 抗前方单点近障干扰
                'neighbor_window': 3,           # 角度邻域窗口(3/5), 消除两侧锯齿, 0=关闭
                'neighbor_stat': 'median',      # 邻域统计方式: median 或 mean
            }],
            remappings=[
                ('cloud_in', '/ascamera/camera_publisher/depth0/points'),
                # 注意: /scan 已被 "双雷达融合 -> pointcloud_to_laserscan" 占用(Nav2/SLAM 输入),
                # 这里必须发到独立话题, 否则同一话题两个发布者(frame_id/角度量程都不同),
                # 会导致 dual_scan_fusion 时间同步失败、costmap/SLAM 报 TF 错误。
                ('scan', '/scan_camera'),
            ]
        ),
        # ===== 窄道识别 + 可视化节点 (订阅 /scan, 画墙线/中心线) =====
        Node(
            package='dy_pointcloud_to_laserscan',
            executable='corridor_viz.py',
            name='corridor_viz',
            output='screen',
            parameters=[{
                # 订阅相机转出的伪激光(与上面 dy_pointcloud_to_laserscan 节点
                # remap 到 /scan_camera 一致)
                'scan_topic': '/scan_camera',
                # 点云已转到 ascamera1 且角度为雷达约定, 直接用该 frame 当机器人系
                'robot_frame': 'ascamera1',
                'viz_topic': 'corridor_viz',
                'merged_topic': 'corridor_viz_merged',
                'center_topic': 'corridor_center',
                'viz_rate': 10.0,
                # ===== 窄道几何参数(按现场实际窄道宽度调整) =====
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
