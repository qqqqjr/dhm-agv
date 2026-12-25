#!/usr/bin/env python3
"""
goal_adapter_node.py  —— goal_adapter 的 ROS 服务封装（Phase B / 方形边缘处理）

对外提供服务 AdaptGoal：
  请求: 原始任务目标 geometry_msgs/PoseStamped (map系)
  响应:
    in_block       目标是否落在某货架方块内
    nav_goal       交给 NavigateToPose 的目标 (命中时=方形边缘外移入口点; 未命中=原目标)
    entry_pose     入口侧外移点(-dir 端)
    exit_pose      出口侧外移点(+dir 端)
    block_id / corridor_dir / approach_margin / slots_yaml  窄道段参数

内部复用 goal_adapter.adapt()（纯几何，先判点在多边形内，命中才处理）。
本节点是"加法"，不修改 nav2_bringup 任何文件；nav2 运行时只收到一个普通入口 pose。

运行: ros2 run corridor_task_manager goal_adapter_node.py
"""
import math
import os

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Quaternion
import yaml

# 复用同包内的纯几何模块
import goal_adapter as ga

# 服务接口随本包(corridor_task_manager)生成
from corridor_task_manager.srv import AdaptGoal


def yaw_to_quat(yaw):
    out = Quaternion()
    out.z = math.sin(yaw / 2.0)
    out.w = math.cos(yaw / 2.0)
    return out


def _default_shelf_table():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory('corridor_task_manager'),
            'config', 'shelf_table.yaml')
    except Exception:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(here, '..', 'config', 'shelf_table.yaml')


class GoalAdapterNode(Node):
    def __init__(self):
        super().__init__('goal_adapter')

        # 货架表路径（默认同包 config/shelf_table.yaml，实际部署可改参数）
        self.declare_parameter('shelf_table', _default_shelf_table())
        table_path = self.get_parameter('shelf_table').value
        try:
            self.table = ga.load_shelf_table(table_path)
            self.get_logger().info(
                'goal_adapter 载入货架表: %s (%d 方块)'
                % (table_path, len(self.table.get('blocks', []))))
        except Exception as e:
            self.get_logger().error('货架表载入失败: %s' % e)
            self.table = {'blocks': []}

        # 服务
        self.srv = self.create_service(
            AdaptGoal, 'adapt_goal',
            self._adapt_cb)
        self.get_logger().info('goal_adapter 就绪, 服务 /adapt_goal')

    def _adapt_cb(self, req, resp):
        x = req.target.pose.position.x
        y = req.target.pose.position.y
        r = ga.adapt((x, y), self.table)

        resp.in_block = r.in_block
        # nav_goal
        ng = PoseStamped()
        ng.header.frame_id = 'map'
        ng.pose.position.x = r.nav_goal[0]
        ng.pose.position.y = r.nav_goal[1]
        ng.pose.orientation = yaw_to_quat(r.nav_goal[2])
        resp.nav_goal = ng

        if r.corridor_params is not None:
            cp = r.corridor_params
            # entry_pose
            ep = PoseStamped()
            ep.header.frame_id = 'map'
            ep.pose.position.x = cp.entrance_pose['x']
            ep.pose.position.y = cp.entrance_pose['y']
            ep.pose.orientation = yaw_to_quat(cp.entrance_pose['yaw'])
            resp.entry_pose = ep
            # exit_pose
            xp = PoseStamped()
            xp.header.frame_id = 'map'
            xp.pose.position.x = cp.exit_pose['x']
            xp.pose.position.y = cp.exit_pose['y']
            xp.pose.orientation = yaw_to_quat(cp.exit_pose['yaw'])
            resp.exit_pose = xp

            resp.block_id = cp.block_id
            resp.corridor_dir = Point(x=cp.corridor_dir[0], y=cp.corridor_dir[1], z=0.0)
            resp.approach_margin = cp.approach_margin
            resp.slots_yaml = yaml.safe_dump(cp.slots)
            self.get_logger().info(
                'adapt: 命中方块 %s -> 入口(%.2f,%.2f,yaw=%.2f)'
                % (cp.block_id, cp.entrance_pose['x'], cp.entrance_pose['y'],
                   cp.entrance_pose['yaw']))
        else:
            resp.block_id = ''
            resp.corridor_dir = Point(x=0.0, y=0.0, z=0.0)
            resp.approach_margin = 0.0
            resp.slots_yaml = ''
            resp.entry_pose = ng
            resp.exit_pose = ng
            self.get_logger().info('adapt: 开放区目标 -> 直通(%.2f,%.2f)' % (x, y))
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = GoalAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
