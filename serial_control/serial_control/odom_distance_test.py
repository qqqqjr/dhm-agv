#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
里程计精度测试节点:
  以 0.05 m/s 线速度向前走 1m (按 /odom 累计位移), 然后停止.
  之后用尺子量实际走的距离, 对比 /odom 的 1m 求误差.

用法:
  ros2 run serial_control odom_distance_test

参数:
  odom_topic  订阅的里程计话题 (默认 /odom)
  speed       前进线速度 m/s (默认 0.05)
  target_dist 目标位移 m (默认 1.0)
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class OdomDistanceTest(Node):
    def __init__(self):
        super().__init__('odom_distance_test')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('speed', 0.05)
        self.declare_parameter('target_dist', 1.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.speed = float(self.get_parameter('speed').value)
        self.target = float(self.get_parameter('target_dist').value)

        self.start_x = None
        self.start_y = None
        self.start_th = None
        self.dist = 0.0
        self.state = 'waiting'   # waiting -> moving -> done

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.get_logger().info(
            '测试就绪: 以 %.2f m/s 前进 %.2f m (订阅 %s)' %
            (self.speed, self.target, self.odom_topic))
        self.get_logger().info('请确认机器人前方无障碍, 5 秒后开始...')
        self.timer = self.create_timer(1.0, self.wait_tick)
        self._count = 0

    def wait_tick(self):
        self._count += 1
        if self._count >= 5:
            self.timer.cancel()
            self.state = 'moving'
            # 记录起始位姿
            self.get_logger().info('>>> 开始前进!')
            self._send(0.0)

    def odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.state == 'waiting':
            return

        if self.state == 'moving':
            if self.start_x is None:
                self.start_x = x
                self.start_y = y
                self.get_logger().info('起始 odom = (%.3f, %.3f)' % (x, y))
                self._send(self.speed)
                return

            # 累计位移 (欧氏距离)
            dx = x - self.start_x
            dy = y - self.start_y
            self.dist = math.hypot(dx, dy)

            self.get_logger().info(
                '位移 = %.3f m (目标 %.2f m)' % (self.dist, self.target))

            if self.dist >= self.target:
                self.state = 'done'
                self._send(0.0)
                self.get_logger().info('')
                self.get_logger().info('=' * 50)
                self.get_logger().info('✅ 已前进 %.3f m (按 /odom), 已停止' % self.dist)
                self.get_logger().info('   请用尺子测量机器人实际走过的距离!')
                self.get_logger().info('   实际距离 与 1.000 m 之差即为里程计误差')
                self.get_logger().info('=' * 50)

    def _send(self, vx):
        t = Twist()
        t.linear.x = vx
        t.angular.z = 0.0
        self.cmd_pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDistanceTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('测试中断')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
