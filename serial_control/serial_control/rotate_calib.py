#!/usr/bin/env python3
"""原地旋转360度校准：里程计报360°时自动停下，对比实际转动角度，标定 angular_scale"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class RotateCalib(Node):
    def __init__(self):
        super().__init__('rotate_calib')

        self.declare_parameter('odom_topic', '/odom')  # 里程计话题
        self.declare_parameter('speed', 0.1)                 # 旋转角速度 rad/s
        self.declare_parameter('target_deg', 360.0)          # 目标角度(带符号)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.speed = self.get_parameter('speed').value
        self.target_rad = math.radians(self.get_parameter('target_deg').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)

        self.start_yaw = None
        self.total_yaw = 0.0
        self.last_yaw = None
        self.done = False

        self.get_logger().info(
            '旋转校准就绪: 角速度 %.2f rad/s, 目标 %s°, 订阅 %s' %
            (self.speed, self.get_parameter('target_deg').value, self.odom_topic))
        self.get_logger().info('请确认机器人周围无障碍, 5 秒后开始...')
        self.timer = self.create_timer(1.0, self.wait_tick)
        self._count = 0

    def wait_tick(self):
        self._count += 1
        if self._count >= 5:
            self.timer.cancel()
            self.get_logger().info('>>> 开始旋转!')

    def odom_cb(self, msg):
        if self.done:
            return

        ox = msg.pose.pose.orientation.x
        oy = msg.pose.pose.orientation.y
        oz = msg.pose.pose.orientation.z
        ow = msg.pose.pose.orientation.w
        siny = 2.0 * (ow * oz + ox * oy)
        cosy = 1.0 - 2.0 * (oy * oy + oz * oz)
        yaw = math.atan2(siny, cosy)

        if self.start_yaw is None:
            self.start_yaw = yaw
            self.last_yaw = yaw
            self.get_logger().info(f"起点 yaw={math.degrees(yaw):.1f}°")
            return

        # 累积角度（处理跳变）
        dyaw = yaw - self.last_yaw
        if dyaw > math.pi:
            dyaw -= 2 * math.pi
        elif dyaw < -math.pi:
            dyaw += 2 * math.pi
        self.total_yaw += dyaw
        self.last_yaw = yaw

        self.get_logger().info(f"累计转角: {math.degrees(self.total_yaw):.1f}°")

        if abs(self.total_yaw) >= abs(self.target_rad):
            self.stop()

    def stop(self):
        self.done = True
        stop_msg = Twist()
        self.cmd_pub.publish(stop_msg)
        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info('已停止')
        self.get_logger().info('   odom 累计转角 = %.1f°' % math.degrees(self.total_yaw))
        self.get_logger().info('')
        self.get_logger().info('   请观察机器人实际转了多少度 A_actual:')
        self.get_logger().info('   新 angular_scale = 当前 angular_scale × (%.1f / A_actual)' % math.degrees(self.total_yaw))
        self.get_logger().info('=' * 50)


def main():
    rclpy.init()
    node = RotateCalib()
    target = node.get_parameter('target_deg').value
    speed = node.speed

    # 发旋转指令
    twist = Twist()
    if target > 0:
        twist.angular.z = abs(speed)
    else:
        twist.angular.z = -abs(speed)

    # 前 5 秒等待(不发送), 之后持续发旋转指令直到 done
    while rclpy.ok() and not node.done:
        if node._count >= 5:
            node.cmd_pub.publish(twist)
        rclpy.spin_once(node, timeout_sec=0.02)

    node.cmd_pub.publish(Twist())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
