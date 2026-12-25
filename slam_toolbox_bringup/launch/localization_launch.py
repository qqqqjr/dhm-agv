import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, LogInfo
from launch_ros.actions import LifecycleNode
from launch_ros.events.lifecycle import ChangeState
from launch_ros.event_handlers import OnStateTransition
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('slam_toolbox_bringup'), 'config')
    slam_params_file = os.path.join(config_dir, 'mapper_params_localization.yaml')

    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    autostart = DeclareLaunchArgument('autostart', default_value='true')

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': False}],
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=lambda n: n == slam_node,
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
    )

    activate_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=lambda n: n == slam_node,
            transition_id=Transition.TRANSITION_ACTIVATE,
        ),
    )

    configure_handler = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[LifecycleLaunch] Slamtoolbox configured, activating...'),
                activate_event,
            ],
        )
    )

    return LaunchDescription([
        use_sim_time,
        autostart,
        slam_node,
        configure_event,
        configure_handler,
    ])
