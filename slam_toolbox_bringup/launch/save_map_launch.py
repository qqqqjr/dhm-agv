from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    map_name = LaunchConfiguration('map_name', default='map')
    map_dir = '/home/ztl/agv_robot/src/slam_toolbox_bringup/map'

    save_cmd = PythonExpression([
        '"ros2 service call /slam_toolbox/save_map '
        'slam_toolbox/srv/SaveMap '
        "'{name: {data: ", map_dir, "/", map_name, "}}'", '"'])
    serial_cmd = PythonExpression([
        '"ros2 service call /slam_toolbox/serialize_map '
        'slam_toolbox/srv/SerializePoseGraph '
        "'{filename: ", map_dir, "/", map_name, "}'", '"'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_name', default_value='map',
            description='地图文件名（不含后缀）'),

        LogInfo(msg=['保存地图到: ', map_dir, '/', map_name]),

        ExecuteProcess(
            cmd=[save_cmd],
            output='screen', shell=True, name='save_map'),

        # ExecuteProcess(
        #     cmd=[serial_cmd],
        #     output='screen', shell=True, name='save_posegraph'),
    ])
