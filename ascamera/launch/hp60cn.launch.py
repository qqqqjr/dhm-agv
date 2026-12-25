import os

from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    # 配置目录由本 launch 文件位置推导(<pkg_root>/configurationfiles), 不依赖当前工作目录
    config_dir = os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "configurationfiles")
    )
    return LaunchDescription([
        launch_ros.actions.Node(
            namespace= "ascamera_hp60cn",
            package='ascamera',
            executable='ascamera_node',
            respawn=True,
            output='both',
            parameters=[
                {"confiPath": config_dir},
				{"pub_tfTree": True},
                {"color_pcl": False}
            ]
        ),
    ])
