#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
里程计标定测试节点:
  以 0.05 m/s 线速度向前走 2m (按 /wheel_odom 累计位移), 然后停止.
  之后用尺子量机器人实际走的距离, 反推 mm_per_count 校准系数.

用法:
  ros2 run serial_control odom_calib_test

参数:
  odom_topic   订阅的里程计话题 (默认 /wheel_odom)
  speed        前进线速度 m/s (默认 0.05)
  target_dist  目标位移 m (默认 2.0)

标定方法:
  机器人停止后, 用卷尺量机器人实际走的距离 L_actual.
  日志会给出 odom 显示距离 (约 target_dist).
  则新的 mm_per_count = 当前 mm_per_count × (L_actual / target_dist)
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class OdomCalibTest(Node):
    def __init__(self):
        super().__init__('odom_calib_test')

        self.declare_parameter('odom_topic', '/wheel_odom')
        self.declare_parameter('speed', 0.05)
        self.declare_parameter('target_dist', 5.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.speed = float(self.get_parameter('speed').value)
        self.target = float(self.get_parameter('target_dist').value)

        self.start_x = None
        self.start_y = None
        self.dist = 0.0
        self.state = 'waiting'   # waiting -> moving -> done

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.get_logger().info(
            '标定就绪: 以 %.2f m/s 前进 %.2f m (订阅 %s)' %
            (self.speed, self.target, self.odom_topic))
        self.get_logger().info('请确认机器人前方无障碍、地面平整, 5 秒后开始...')
        self.timer = self.create_timer(1.0, self.wait_tick)
        self._count = 0

    def wait_tick(self):
        self._count += 1
        if self._count >= 5:
            self.timer.cancel()
            self.state = 'moving'
            self.get_logger().info('>>> 开始前进!')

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

            if self.dist < self.target:
                self._send(self.speed)          # 未到目标继续前进
            else:
                self._send(0.0)                 # 到目标, 停止
                self.state = 'done'
                self.get_logger().info('')
                self.get_logger().info('=' * 50)
                self.get_logger().info('✅ 已停止')
                self.get_logger().info('   机器人前进 2m 但 odom 显示 %.3f m' % self.dist)
                self.get_logger().info('')
                self.get_logger().info('   请用卷尺量机器人实际走过的距离 L_actual:')
                self.get_logger().info('   新 mm_per_count = 当前 mm_per_count × (L_actual / %.2f)' % self.target)
                self.get_logger().info('=' * 50)

    def _send(self, vx):
        t = Twist()
        t.linear.x = vx
        t.angular.z = 0.0
        self.cmd_pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomCalibTest()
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
