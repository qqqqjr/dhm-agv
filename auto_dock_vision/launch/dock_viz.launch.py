from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # ---- 识别节点参数 (仅感知, 不发控制) ----
    max_range = LaunchConfiguration('max_range', default='1.5')
    arm_pick_dist = LaunchConfiguration('arm_pick_dist', default='0.30')
    sym_tol_deg = LaunchConfiguration('sym_tol_deg', default='8.0')
    viz_topic = LaunchConfiguration('viz_topic', default='dock_viz')
    pose_topic = LaunchConfiguration('pose_topic', default='dock_pose')
    search_center_deg = LaunchConfiguration('search_center_deg', default='0.0')

    dock_viz = Node(
        package='auto_dock_vision',
        executable='dock_viz.py',
        name='dock_viz',
        output='screen',
        parameters=[{
            'max_range': max_range,
            'arm_pick_dist': arm_pick_dist,
            'sym_tol_deg': sym_tol_deg,
            'viz_topic': viz_topic,
            'pose_topic': pose_topic,
            'search_center_deg': search_center_deg,   # 0=正前(雷达在前), 180=正后
        }],
    )

    # ---- dock_align 对齐节点 (延迟 3 秒启动, 让识别节点先跑起来) ----
    dock_align = Node(
        package='auto_dock_vision',
        executable='dock_align.py',
        name='dock_align',
        output='screen',
        parameters=[{
            'dock_topic': pose_topic,
            'odom_topic': '/odom',
            'cmd_topic': '/cmd_vel',
            'aligned_topic': 'dock_aligned',
        }],
    )

    # 用 TimerAction 延迟启动 dock_align
    dock_align_delayed = TimerAction(
        period=3.0,          # 延迟 3 秒
        actions=[dock_align],
    )

    return LaunchDescription([dock_viz, dock_align_delayed])
