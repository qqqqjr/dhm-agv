from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    # 声明配置文件路径参数，方便外部传入
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')

    return LaunchDescription([
        DeclareLaunchArgument(
            'configuration_directory',
            default_value='/home/ztl/ros2_ws/src/robot_mapping/config',
            description='Path to the directory containing the configuration files.'
        ),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='cartographer.lua',
            description='Name of the Lua configuration file.'
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
            }],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
            ],
        ),

        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='occupancy_grid_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
            }],
            arguments=[
                '-resolution', '0.05',
                '-publish_period_sec', '1.0',
            ],
        ),
    ])
