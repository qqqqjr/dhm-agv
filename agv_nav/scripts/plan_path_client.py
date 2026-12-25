#!/usr/bin/env python3
"""
测试客户端: 调用 agv_nav 的 plan_path 服务, 一次传多个路点

用法 (从 yaml 读路点):
  ros2 run agv_nav plan_path_client /path/to/waypoints.yaml

或直接传命令行坐标 (每 3 个一组: x y yaw_deg):
  ros2 run agv_nav plan_path_client 0 0 0 1 0 0 2 0 0
  # 上面表示 3 个路点: (0,0,0°) (1,0,0°) (2,0,0°)

路点 yaml 格式 (与 path_sender 的 recorded_path 一致):
  path_points:
    - position: {x: 1.0, y: 2.0, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
"""

import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from agv_nav.srv import PlanPath
import yaml


class PlanPathClient(Node):
    def __init__(self):
        super().__init__('plan_path_client')
        self.client = self.create_client(PlanPath, 'plan_path')
        if not self.client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('plan_path 服务不可用, 请先启动 global_planner_node')
            raise SystemExit(1)

    def build_request(self, waypoints):
        req = PlanPath.Request()
        for (x, y, yaw_deg) in waypoints:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x = float(x)
            p.pose.position.y = float(y)
            p.pose.position.z = 0.0
            # 四元数 (仅绕 z 旋转)
            import math
            half = math.radians(yaw_deg) / 2.0
            p.pose.orientation.x = 0.0
            p.pose.orientation.y = 0.0
            p.pose.orientation.z = math.sin(half)
            p.pose.orientation.w = math.cos(half)
            req.waypoints.append(p)
        return req

    def call(self, waypoints):
        req = self.build_request(waypoints)
        self.get_logger().info(f'发送 {len(req.waypoints)} 个路点')
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        if not future.done():
            self.get_logger().error('服务调用超时 (60s)')
            return
        resp = future.result()
        if resp.success:
            self.get_logger().info(f'成功: {resp.message}')
            self.get_logger().info(f'路径点数量: {len(resp.path.poses)}')
            # 打印首尾几个点
            for i, pose in enumerate(resp.path.poses):
                if i < 3 or i >= len(resp.path.poses) - 3:
                    self.get_logger().info(
                        f'  [{i}] x={pose.pose.position.x:.2f} y={pose.pose.position.y:.2f}')
        else:
            self.get_logger().error(f'失败: {resp.message}')


def load_from_yaml(path):
    """从 yaml 加载路点, 兼容 path_points 或顶层列表两种格式"""
    with open(path, 'r') as f:
        data = yaml.safe_load(f)

    points = data.get('path_points', data) if isinstance(data, dict) else data
    waypoints = []
    for item in points:
        pos = item.get('position', {})
        waypoints.append((float(pos.get('x', 0.0)),
                          float(pos.get('y', 0.0)),
                          0.0))  # yaw 取 0, 如需精确朝向请用 yaml 里的 orientation
    return waypoints


def main(args=None):
    rclpy.init(args=args)
    node = PlanPathClient()

    argv = sys.argv[1:]
    if not argv:
        print(__doc__)
        return

    # 优先判断是否 yaml 文件
    if argv[0].endswith('.yaml') or argv[0].endswith('.yml'):
        waypoints = load_from_yaml(argv[0])
    else:
        # 命令行: 每 3 个一组 (x y yaw_deg)
        if len(argv) % 3 != 0:
            print('命令行路点必须是 3 的倍数 (x y yaw_deg)')
            return
        nums = [float(a) for a in argv]
        waypoints = list(zip(nums[0::3], nums[1::3], nums[2::3]))

    node.call(waypoints)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
