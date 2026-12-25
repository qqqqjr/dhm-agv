from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def get_autonomy_node(context, *args, **kwargs):
    pkg = get_package_share_directory("corridor_task_manager")
    xml_file = LaunchConfiguration("tree_xml_file").perform(context) or \
        f"{pkg}/bt_xml/nav_tree.xml"
    task_file = LaunchConfiguration("task_file").perform(context) or \
        f"{pkg}/config/tasks.yaml"

    return [
        Node(
            package="corridor_task_manager",
            executable="corridor_task_bt_node",
            name="corridor_task_bt_node",
            output="screen",
            emulate_tty=True,
            parameters=[
                {
                    "task_file": task_file,
                    "tree_xml_file": xml_file,
                }
            ],
        ),
        # goal_adapter 服务节点(Phase B 方形边缘预处理)：给 AdaptGoal 行为树节点提供 /adapt_goal
        Node(
            package="corridor_task_manager",
            executable="goal_adapter_node.py",
            name="goal_adapter",
            output="screen",
            emulate_tty=True,
        ),
    ]


def generate_launch_description():
    pkg = get_package_share_directory("corridor_task_manager")
    default_task_file = f"{pkg}/config/tasks.yaml"
    default_xml = f"{pkg}/bt_xml/nav_tree.xml"

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "task_file",
                default_value=TextSubstitution(text=default_task_file),
                description="YAML 任务队列 (任务名 -> [x,y,theta])",
            ),
            DeclareLaunchArgument(
                "tree_xml_file",
                default_value=TextSubstitution(text=default_xml),
                description="BehaviorTree.CPP XML 文件",
            ),
            OpaqueFunction(function=get_autonomy_node),
        ]
    )
