import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    carto_config_dir = os.path.join(
        get_package_share_directory('robot_mapping'), 'config')

    # 出图分辨率: 必须和 b2_2d.lua 里 grid_options_2d.resolution 一致,
    # 否则只是把内部地图插值/下采样, 不会更精细。
    # 修正记录: 原 0.03 与 b2_2d.lua 的 0.04 不一致(出图上采样), 已统一为 0.04
    resolution = LaunchConfiguration('resolution')
    # 仿真时间: 在线真机建图用 false; 回放 bag 测试建图用 true
    # 修正记录: 原默认 true, 真机建图无 /clock 时会导致时间戳错乱, 已改为 false
    use_sim_time = LaunchConfiguration('use_sim_time')

    print("Cartographer config dir:", carto_config_dir)

    return LaunchDescription([
        DeclareLaunchArgument(
            'resolution',
            default_value='0.04',
            description='地图分辨率 m/栅格(需与 b2_2d.lua 的 grid_options_2d.resolution 一致)'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='是否用仿真时间. 在线真机建图 false; 回放 bag 测建图 true'),
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                f'--configuration_directory={carto_config_dir}',
                '--configuration_basename=b2_2d.lua',
                '--ros-args',
                '--log-level', 'info',
            ],
            remappings=[
                ('imu', 'imu_data_raw'),
            ],
        ),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-resolution', resolution,
                '-publish_period_sec', '1.0',
            ],
        ),
    ])
