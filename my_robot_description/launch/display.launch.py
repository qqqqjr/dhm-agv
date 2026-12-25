from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    urdf_file = PathJoinSubstitution([
        FindPackageShare('my_robot_description'),
        'urdf',
        'diff_drive_robot.urdf.xacro'
    ])

    # rviz_config_file = PathJoinSubstitution([
    #     FindPackageShare('my_robot_description'),
    #     'rviz',
    #     'my_robot.rviz'
    # ])

    robot_description = {'robot_description': Command([
        FindExecutable(name='xacro'),
        ' ',
        urdf_file
    ])}

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description]
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            # arguments=['--gui']  # 如果需要GUI调节关节角度，取消注释
        ),
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     output='screen',
        #     arguments=['-d', rviz_config_file]
        # )
    ])
