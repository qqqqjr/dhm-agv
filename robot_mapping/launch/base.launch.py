from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    joint_state_publisher_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('agv_robot'),
                'launch',
                'display.launch.py'
            ])
        ])
    )

    uart_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bluesea2'),
                'launch',
                'uart_lidar.launch'
            ])
        ])
    )

    odom_node = Node(
        package='serial_control',
        executable='odom_node',
        name='odom_node',
        output='screen',
    )

    motor_controller_node = Node(
        package='serial_control',
        executable='motor_controller_node',
        name='motor_controller_node',
        output='screen'
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bluesea2'),
                'launch',
                'uart_lidar.launch'
            ])
        ])
    )

    # kruisee_lidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('kruisee_lidar'),
    #             'launch',
    #             'kruisee_lidar.launch.py'
    #         ])
    #     ])
    # )

    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('wt61_imu'),
                'launch',
                'imu.launch.py'
            ])
        ])
    )

    # 双雷达: lslidar(lidar2_link) + ydlidar(lidar1_link)
    # dual_lidar_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('agv_bringup'),
    #             'launch',
    #             'dual_lidar_launch.py'
    #         ])
    #     ])
    # )

    # 双 ydlidar: 前雷达(TG.yaml, lidar1_link) + 后雷达(TG2.yaml, lidar2_link)
    # 直接定义两个独立 Node(不同 name), 避免两个 ydlidar 节点同名导致话题/服务冲突
    # 后雷达延时启动, 避免两个雷达同时初始化导致串口/USB 竞争
    ydlidar_front_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_front',
        output='screen',
        emulate_tty=True,
        parameters=[PathJoinSubstitution([
            FindPackageShare('ydlidar_ros2_driver'),
            'params', 'TG.yaml'
        ])],
    )

    ydlidar_back_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_back',
        output='screen',
        emulate_tty=True,
        parameters=[PathJoinSubstitution([
            FindPackageShare('ydlidar_ros2_driver'),
            'params', 'TG2.yaml'
        ])],
    )

    # 后雷达延时启动 (5秒后), 避免两个雷达同时初始化竞争
    ydlidar_back_delayed = TimerAction(
        period=5.0,
        actions=[ydlidar_back_node],
    )

    # 双雷达合并 -> /scan (融合后的激光)
    scan_merger_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ros2_laser_scan_merger'),
                'launch',
                'merge_2_scan.launch.py'
            ])
        ])
    )

    # 手柄控制
    car_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('joy_ctrl_ros2'),
                'launch',
                'car_control.launch.py'
            ])
        ])
    )

    # 速度平滑: 订阅 /cmd_vel(Nav2 controller输出), 平滑限速后转发为 /cmd_vel_smoothed
    velocity_smoother_node = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'config',
                'velocity_smoother_params.yaml'
            ])
        ],
        remappings=[
            ('cmd_vel', '/cmd_vel'),           # 输入: Nav2 controller 输出
            ('cmd_vel_smoothed', '/cmd_vel_smoothed'),  # 输出: 底盘订阅这个
        ]
    )

    # 独立生命周期管理: 底盘启动时自动激活 velocity_smoother (不依赖 Nav2)
    velocity_smoother_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_velocity_smoother',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['velocity_smoother']
        }]
    )

    return LaunchDescription([
        odom_node,
        motor_controller_node,
        joint_state_publisher_launch,
        # kruisee_lidar_launch,
        imu_launch,
        # ydlidar_front_node,
        # ydlidar_back_delayed,
        # dual_lidar_launch,
        scan_merger_launch,
        car_control_launch,
        # uart_lidar_launch,
        velocity_smoother_node,
        velocity_smoother_lifecycle_manager,
    ])
