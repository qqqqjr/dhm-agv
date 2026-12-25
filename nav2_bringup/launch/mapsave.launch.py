import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 地图保存路径（文件名前缀）
    map_save_path = os.path.expanduser('~/ros2_ws/src/nav2_bringup/maps/map2')

    map_saver_cli_node = Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        name='map_saver_cli',
        output='screen',
        arguments=['-f', map_save_path],
        # 如果需要传参数文件，可以加 parameters=[params_file]
    )

    return LaunchDescription([map_saver_cli_node])
