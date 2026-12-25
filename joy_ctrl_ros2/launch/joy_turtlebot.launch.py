import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    turtlebot3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')

    return LaunchDescription([
        # 可选：包含 turtlebot3_gazebo 的 house 场景（若无需仿真可注释掉）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(turtlebot3_gazebo_dir, 'launch', 'turtlebot3_house.launch.py')),
            launch_arguments={'use_sim_time': 'False'}.items(),
        ),
        # 手柄驱动节点
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
        ),
        # 控制节点
        Node(
            package='joy_ctrl_ros2',
            executable='joy_turtlebot.py',
            name='joy_turtlebot',
            output='screen',
            parameters=[{
                'linear_speed_limit': 0.22,
                'angular_speed_limit': 2.0,
            }],
        ),
    ])
