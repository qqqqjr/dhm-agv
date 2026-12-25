from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    # 关节状态发布器
    joint_state_publisher_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('my_robot_description'),
                'launch',
                'joint_state_publisher.launch.py'
            ])
        ])
    )

    # 激光雷达驱动启动
    uart_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bluesea2'),
                'launch',
                'uart_lidar.launch'  # 请确认文件名和路径
            ])
        ])
    )

    # 里程计节点
    odom_node = Node(
        package='serial_control',
        executable='odom_node',
        name='odom_node',
        output='screen'
    )

    # 电机控制节点
    motor_controller_node = Node(
        package='serial_control',
        executable='motor_controller_node',
        name='motor_controller_node',
        output='screen'
    )

    # gmapping节点
    gmapping_node = Node(
        package='slam_gmapping',
        executable='slam_gmapping',
        name='slam_gmapping',
        output='screen',
        parameters=[{
            'base_frame': 'base_link',
            'odom_frame': 'odom',
            'map_update_interval': 5.0,
            # 你可以根据需要添加更多参数
        }]
    )

    return LaunchDescription([
        joint_state_publisher_launch,
        uart_lidar_launch,
        odom_node,
        motor_controller_node,
        gmapping_node,
    ])
