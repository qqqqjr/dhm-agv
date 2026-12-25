from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 启动手柄驱动节点
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
        ),
        # 启动 carcontrol 节点
        Node(
            package='joy_ctrl_ros2',
            executable='carcontrol.py',
            name='car_controller',
            output='screen',
        ),
    ])
