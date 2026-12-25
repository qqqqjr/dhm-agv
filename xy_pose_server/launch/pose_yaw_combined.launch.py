from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # xy_pose_server: 位置到点服务 /align_xy
    xy_pose_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('xy_pose_server'),
                'launch', 'xy_pose.launch.py',
            ]),
        ]),
    )

    # yaw_align_server: 角度对准服务 /align_yaw
    yaw_align_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('yaw_align_server'),
                'launch', 'yaw_align.launch.py',
            ]),
        ]),
    )

    return LaunchDescription([
        xy_pose_launch,
        yaw_align_launch,
    ])
