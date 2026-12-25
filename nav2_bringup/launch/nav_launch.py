from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.substitutions import PythonExpression
def generate_launch_description():
    map_id_arg = DeclareLaunchArgument(
        'map_id',
        default_value='15.yaml',
        description='µØÍ¼ÎÄ¼þÃû£¬´øÀ©Õ¹Ãû£¬ÀýÈç 11.yaml'
    )

    map_id = LaunchConfiguration('map_id')

    map_dir = '/home/ztl/agv_robot/src/robot_mapping/map'

    map_yaml_path = PathJoinSubstitution([
        map_dir,
        PythonExpression(["'", map_id, ".yaml'"])
    ])

    amcl_params_file = '/home/ztl/agv_robot/src/nav2_bringup/config/amcl.yaml'
    nav2_params_file = '/home/ztl/agv_robot/src/nav2_bringup/config/nav2_params4.yaml'

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_yaml_path, 'use_sim_time': False}]
    )
    # keepout_process = ExecuteProcess(
    #     cmd=['ros2', 'run', 'b2_nav', 'keepout3', map_id, '1'],
    #     output='screen'
    # )
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[amcl_params_file, {'use_sim_time': False}],
    )

    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': False}],
    )

    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': False}],
    )

    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': False}],
    )

    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params_file, {'use_sim_time': False}],
    )

    lifecycle_manager_localization_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server', 'amcl']
        }]
    )

    lifecycle_manager_navigation_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': [
                'planner_server',
                'controller_server',
                'behavior_server',
                'bt_navigator'
            ]
        }]
    )

    # yaw_align_server: 出发前原地旋转对准服务 (/align_yaw)
    # robot_frame 使用 base_link (融合雷达/旋转中心在底盘中心), 非默认 rot_center_link
    yaw_align_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('yaw_align_server'),
                'launch', 'yaw_align.launch.py',
            ]),
        ]),
        launch_arguments={
            'cmd_vel_topic': '/cmd_vel',
            'map_frame': 'map',
            'robot_frame': 'base_link',
            'max_angular_speed': '0.2',
            'min_angular_speed': '0.05',
            'yaw_tolerance': '0.0262',
        }.items(),
    )

    return LaunchDescription([
        map_id_arg,
        map_server_node,
        amcl_node,
        planner_server_node,
        controller_server_node,
        behavior_server_node,
        bt_navigator_node,
        lifecycle_manager_localization_node,
        lifecycle_manager_navigation_node,
        yaw_align_launch,
    ])
