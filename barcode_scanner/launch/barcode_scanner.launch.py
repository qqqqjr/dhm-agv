import launch
import launch_ros.actions

def generate_launch_description():
    # 扫码枪设备路径 (根据板子上 find_barcode_scanner.sh 的结果修改)
    device_path = "/dev/input/event9"

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            "device_path",
            default_value=device_path,
            description="扫码枪 evdev 设备路径"
        ),
        launch.actions.DeclareLaunchArgument(
            "publish_topic",
            default_value="/barcode",
            description="发布条码的话题名"
        ),
        launch_ros.actions.Node(
            package="barcode_scanner",
            executable="barcode_scanner_node",
            name="barcode_scanner",
            output="screen",
            parameters=[{
                "device_path": launch.substitutions.LaunchConfiguration("device_path"),
                "publish_topic": launch.substitutions.LaunchConfiguration("publish_topic"),
            }]
        ),
    ])
