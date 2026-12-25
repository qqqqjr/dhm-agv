import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    map_save_path = '/home/ztl/agv_robot/src/robot_mapping/map/'

    map_file_name_arg = DeclareLaunchArgument(
        'map_file_name',
        default_value='16',
        description='Map file name to save'
    )
    map_file_name = LaunchConfiguration('map_file_name')

    make_dir = ExecuteProcess(
        cmd=['mkdir', '-p', map_save_path],
        shell=True
    )

    map_file_path = PathJoinSubstitution([map_save_path, map_file_name])

    map_saver_node = Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        name='map_saver',
        output='screen',
        # --free 0.196: 未知像素 205 对应占用概率 0.196;
        # 若用默认 0.25, 未知区会被判成"空闲区"(导航时误以为可通行)
        arguments=['-f', map_file_path, '-t', '/map', '--free', '0.196']
    )

    # 注: map_saver_cli 自身会完成 lifecycle 转换(Creating->Configuring->Saving),
    # 不需要外部 `ros2 lifecycle set` 激活(原写法会报 "Node not found", 已移除).

    return LaunchDescription([
        map_file_name_arg,
        make_dir,
        map_saver_node,
    ])
