import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 配置目录由本 launch 文件位置推导(<pkg_root>/configurationfiles), 不依赖当前工作目录
    config_dir = os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "configurationfiles")
    )
    ascamera_node = Node(
        namespace= "ascamera_kunlunA",
        package='ascamera',
        executable='ascamera_node',
        respawn=True,
        output='both',
        parameters=[
            {"depth_width": -1},
            {"depth_height": -1},
            {"peak_width": -1},
            {"peak_height": -1},
            {"fps": -1},
            {"usb_bus_no": -1},
            {"usb_path": "null"},
            {"confiPath": config_dir},
            {"color_pcl": False},
        ],
        remappings=[]
    )

    return LaunchDescription([ascamera_node])

