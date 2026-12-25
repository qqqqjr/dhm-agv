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
        namespace= "ascamera_nuwa",
        package='ascamera',
        executable='ascamera_node',
        respawn=True,
        output='both',
        parameters=[
            {"usb_bus_no": -1},
            {"usb_path": "null"},
            {"confiPath": config_dir},
            {"color_pcl": False},
            # {"depth_width": 640},
            # {"depth_height": 400},
            # {"fps": 30},
        ],
        remappings=[]
    )

    return LaunchDescription([ascamera_node])

