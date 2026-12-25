#!/usr/bin/env python3
"""
Nav2 多点规划服务端 (供跟踪算法调用)

功能:
  - 提供服务 plan_from_yaml: 外部传入路点 yaml 文件路径
  - 读取 yaml 路点 → 调用 Nav2 planner_server 的 compute_path_through_poses action
  - 把规划出的平滑路径发布到 /path (nav_msgs/Path, frame=map)

用法 (作为服务端, 常驻):
  ros2 run agv_nav nav2_planner_server.py

客户端调用示例:
  ros2 run agv_nav nav2_plan_from_yaml_client /path/to/waypoints.yaml

之后跟踪算法可订阅 /path 进行轨迹跟踪。
"""

import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathThroughPoses
from nav2_msgs.srv import ClearEntireCostmap

from agv_nav.srv import PlanFromYaml


class Nav2PlannerServer(Node):
    def __init__(self):
        super().__init__('nav2_planner_server')

        self.declare_parameter('planner_action', 'compute_path_through_poses')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('use_start', True)

        planner_action = self.get_parameter('planner_action').get_parameter_value().string_value
        self.global_frame = self.get_parameter('global_frame').get_parameter_value().string_value
        self.use_start = self.get_parameter('use_start').get_parameter_value().bool_value

        # Nav2 多点规划 action client
        self._planner_client = ActionClient(self, ComputePathThroughPoses, planner_action)
        self.get_logger().info(f'等待 Nav2 规划服务: {planner_action}')
        if not self._planner_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'无法连接 Nav2 规划服务: {planner_action}, 请先启动 nav_launch.py')
            raise RuntimeError(f'planner not available: {planner_action}')
        self.get_logger().info(f'已连接 Nav2 规划服务: {planner_action}')

        # 清空全局 costmap 障碍 (规划前清理, 避免旧障碍/虚拟墙干扰)
        self._clear_global_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self._clear_global_client.wait_for_service(timeout_sec=5.0)

        # 发布路径 (供跟踪算法使用)
        self._path_pub = self.create_publisher(Path, '/path', 10)

        # 服务: 传入 yaml 路径, 返回规划路径
        self._srv = self.create_service(
            PlanFromYaml, 'plan_from_yaml', self.plan_from_yaml_callback)
        self.get_logger().info(
            'Nav2 规划服务已启动: plan_from_yaml (传入 yaml 路径), 结果发布到 /path')

    # ------------------------------------------------------------
    # 服务回调
    # ------------------------------------------------------------
    def plan_from_yaml_callback(self, request, response):
        yaml_path = request.yaml_path
        self.get_logger().info(f'收到规划请求, yaml: {yaml_path}')

        keypoints = self.load_keypoints_from_yaml(yaml_path)
        if not keypoints:
            response.success = False
            response.message = f'未从 {yaml_path} 读到路点'
            self.get_logger().error(response.message)
            return response

        # 规划前先清空全局 costmap 障碍
        self.get_logger().info('规划前清空全局 costmap 障碍...')
        self.clear_global_costmap()

        self.get_logger().info(f'读取 {len(keypoints)} 个路点, 调 Nav2 规划...')
        path = self.plan_through_poses(keypoints)
        if path is None or not path.poses:
            response.success = False
            response.message = 'Nav2 规划失败: 未生成路径'
            self.get_logger().error(response.message)
            return response

        # 发布到 /path
        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        self._path_pub.publish(path)

        response.success = True
        response.message = f'规划成功, {len(path.poses)} 个路径点, 已发布 /path'
        response.path = path
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------
    # 读取 yaml 路点
    # ------------------------------------------------------------
    def load_keypoints_from_yaml(self, filepath):
        """读取路点, 兼容 path_points 结构 或 顶层列表"""
        try:
            with open(filepath, 'r') as f:
                data = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f'读取 yaml 失败: {e}')
            return []

        points = data.get('path_points', data) if isinstance(data, dict) else data
        if not isinstance(points, list):
            self.get_logger().error('yaml 里没有路点列表')
            return []

        keypoints = []
        for item in points:
            if isinstance(item, dict):
                pos = item.get('position', {})
                ori = item.get('orientation', {})
                keypoints.append({
                    'position': {
                        'x': float(pos.get('x', 0.0)),
                        'y': float(pos.get('y', 0.0)),
                        'z': float(pos.get('z', 0.0)),
                    },
                    'orientation': {
                        'x': float(ori.get('x', 0.0)),
                        'y': float(ori.get('y', 0.0)),
                        'z': float(ori.get('z', 0.0)),
                        'w': float(ori.get('w', 1.0)),
                    }
                })
        return keypoints

    def create_pose_from_keypoint(self, kp):
        p = PoseStamped()
        p.header.frame_id = self.global_frame
        p.pose.position.x = kp['position']['x']
        p.pose.position.y = kp['position']['y']
        p.pose.position.z = kp['position']['z']
        p.pose.orientation.x = kp['orientation']['x']
        p.pose.orientation.y = kp['orientation']['y']
        p.pose.orientation.z = kp['orientation']['z']
        p.pose.orientation.w = kp['orientation']['w']
        return p

    # ------------------------------------------------------------
    # 清空全局 costmap 障碍
    # ------------------------------------------------------------
    def clear_global_costmap(self):
        try:
            req = ClearEntireCostmap.Request()
            future = self._clear_global_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.result() is not None:
                self.get_logger().info('全局 costmap 障碍已清空')
                return True
            else:
                self.get_logger().warn('清空全局 costmap 失败')
                return False
        except Exception as e:
            self.get_logger().warn(f'清空全局 costmap 异常: {e}')
            return False

    # ------------------------------------------------------------
    # 调用 Nav2 多点规划 (阻塞等待结果)
    # ------------------------------------------------------------
    def plan_through_poses(self, keypoints):
        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.start = self.create_pose_from_keypoint(keypoints[0])
        goal_msg.goals = [self.create_pose_from_keypoint(kp) for kp in keypoints[1:]]
        goal_msg.use_start = self.use_start

        self.get_logger().info(
            f'发送 Nav2 多点规划: start + {len(goal_msg.goals)} 个途经点')

        send_future = self._planner_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
        if not send_future.done() or not send_future.result():
            self.get_logger().error('规划 goal 未在 5s 内被接受')
            return None

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('规划 goal 被拒绝')
            return None

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=15.0)
        if not result_future.done():
            self.get_logger().error('规划在 15s 内未完成')
            return None

        status = result_future.result().status
        if status != 4:  # SUCCEEDED
            self.get_logger().error(f'规划失败, status={status}')
            return None

        path = result_future.result().result.path
        return path


def main(args=None):
    rclpy.init(args=args)
    node = Nav2PlannerServer()
    # 必须用多线程 executor: 服务回调里会阻塞等待 action 结果,
    # 单线程 executor 会被卡死, 导致 goal 永远不被接受
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        node.get_logger().error(f'初始化失败: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
