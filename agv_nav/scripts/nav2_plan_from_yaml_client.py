#!/usr/bin/env python3
"""
测试客户端: 调用 nav2_planner_server 的 plan_from_yaml 服务 (传 yaml 路径)

用法:
  ros2 run agv_nav nav2_plan_from_yaml_client.py /path/to/waypoints.yaml
"""

import sys
import rclpy
from rclpy.node import Node
from agv_nav.srv import PlanFromYaml


class Nav2PlanFromYamlClient(Node):
    def __init__(self):
        super().__init__('nav2_plan_from_yaml_client')
        self.client = self.create_client(PlanFromYaml, 'plan_from_yaml')
        if not self.client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('plan_from_yaml 服务不可用, 请先启动 nav2_planner_server')
            raise SystemExit(1)

    def call(self, yaml_path):
        req = PlanFromYaml.Request()
        req.yaml_path = yaml_path
        self.get_logger().info(f'调用 plan_from_yaml, yaml: {yaml_path}')
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        if not future.done():
            self.get_logger().error('服务调用超时 (30s)')
            return
        resp = future.result()
        if resp.success:
            self.get_logger().info(f'成功: {resp.message}')
            n = len(resp.path.poses)
            self.get_logger().info(f'路径 {n} 个点, 已发布到 /path')
            for i, pose in enumerate(resp.path.poses):
                if i < 3 or i >= n - 3:
                    self.get_logger().info(
                        f'  [{i}] x={pose.pose.position.x:.2f} y={pose.pose.position.y:.2f}')
        else:
            self.get_logger().error(f'失败: {resp.message}')


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]
    if not argv:
        print(__doc__)
        return
    node = Nav2PlanFromYamlClient()
    node.call(argv[0])
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
