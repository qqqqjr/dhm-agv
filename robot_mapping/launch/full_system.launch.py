from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration

def generate_launch_description():
    map_id_arg = DeclareLaunchArgument(
        'map_id',
        default_value='16',
        description='地图文件名(不含扩展名)，例如 16'
    )
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('robot_mapping'),
                'launch',
                'base.launch.py'
            ])
        ])
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'nav_launch.py'
            ])
        ]),
        launch_arguments={'map_id': LaunchConfiguration('map_id')}.items()
    )

    corridor_viz_node = Node(
        package='corridor_follow_server',
        executable='corridor_viz.py',
        name='corridor_viz',
        output='screen'
    )

    return LaunchDescription([
        map_id_arg,
        base_launch,
        nav_launch,
        corridor_viz_node,
    ])
