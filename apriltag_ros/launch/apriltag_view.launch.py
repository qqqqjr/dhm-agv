"""启动 AprilTag 检测节点(仅检测 + 可视化, 不做位姿解算)。

用法:
  ros2 launch apriltag_ros apriltag_view.launch.py
  ros2 launch apriltag_ros apriltag_view.launch.py family:=tag36h11 minarea:=200
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')
    family = LaunchConfiguration('family')
    minarea = LaunchConfiguration('minarea')

    return LaunchDescription([
        DeclareLaunchArgument(
            'image_topic',
            default_value='/ascamera/camera_publisher/rgb0/image',
            description='相机 RGB 图像话题'),
        DeclareLaunchArgument(
            'family',
            default_value='tag36h11',
            description='AprilTag 家族: tag36h11 / tag25h9 / tag16h5'),
        DeclareLaunchArgument(
            'minarea',
            default_value='400',
            description='候选四边形最小像素面积(画面里 tag 越小, 该值要调得越小)'),
        Node(
            package='apriltag_ros',
            executable='apriltag_detector_node.py',
            name='apriltag_detector_node',
            output='screen',
            parameters=[{
                'image_topic': image_topic,
                'family': family,
                'minarea': minarea,
            }],
        ),
    ])
