#!/usr/bin/env python3
"""
corridor_track.py  (中线跟随程序 —— 仅微调前进版)
-----------------------------------------------------------
订阅 corridor_viz 发布的 /corridor_center (CorridorCenter),
沿走廊中线前进, 但只允许"微调":

  * 前进速度恒定(limit_v_forward), 中心线丢失/超阈值则停车
  * 航偏 phi 与横偏 e 被限制在上限内(limit_phi / limit_e):
    超出则拒绝大角度修正, 直接停车等待, 不允许出现大角度转弯
  * 角速度限幅 max_omega, 避免急转
  * 中心线无效或超时 -> 立即停车, 绝不盲走

运行(需先 ros2 run corridor_follow_action_server corridor_viz.py):
    ros2 run corridor_follow_action_server corridor_track.py
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from corridor_follow_action_server.msg import CorridorCenter


class CorridorTrack(Node):
    def __init__(self):
        super().__init__('corridor_track')

        # ---- 参数 ----
        self.declare_parameter('center_topic', 'corridor_center')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('v_forward', 0.05)          # 前进速度 m/s
        self.declare_parameter('max_omega', 0.3)           # 角速度限幅 rad/s
        self.declare_parameter('limit_phi', 0.12)          # 允许的最大航偏 rad (~6.9°), 超过视为大角度, 停车
        self.declare_parameter('limit_e', 0.18)            # 允许的最大横偏 m, 超过视为偏离过大, 停车
        self.declare_parameter('lost_timeout', 0.4)        # 中心线无效超时 s -> 停车
        # 微调闭环增益
        self.declare_parameter('k_phi', 1.2)               # 航偏修正增益 (omega = k_phi * phi)
        self.declare_parameter('k_e', 0.6)                 # 横偏修正增益 (omega += k_e * e)

        p = lambda n: self.get_parameter(n).value
        self.center_topic = p('center_topic')
        self.cmd_topic = p('cmd_topic')
        self.control_rate = float(p('control_rate'))
        self.v_forward = float(p('v_forward'))
        self.max_omega = float(p('max_omega'))
        self.limit_phi = float(p('limit_phi'))
        self.limit_e = float(p('limit_e'))
        self.lost_timeout = float(p('lost_timeout'))
        self.k_phi = float(p('k_phi'))
        self.k_e = float(p('k_e'))

        self.get_logger().info(
            'corridor_track(微调跟随) 就绪: 仅微调, 大角度/丢失即停车')

        # ---- 接口 ----
        self.center_sub = self.create_subscription(
            CorridorCenter, self.center_topic, self._center_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)

        # ---- 状态 ----
        self.e = 0.0
        self.phi = 0.0
        self.dist_l = -1.0
        self.dist_r = -1.0
        self.margin = -1.0
        self.has_center = False
        self.last_center_time = None

        self.create_timer(1.0 / self.control_rate, self._control_tick)

    def _center_cb(self, msg: CorridorCenter):
        self.last_center_time = self.get_clock().now()
        self.has_center = bool(msg.valid)
        if not msg.valid:
            return
        self.e = float(msg.e)
        self.phi = float(msg.phi)
        self.dist_l = float(msg.dist_l)
        self.dist_r = float(msg.dist_r)
        self.margin = float(msg.margin)

    def _control_tick(self):
        twist = Twist()

        # 1) 完全没收到过消息: 检查运行/话题/domain 配置
        if self.last_center_time is None:
            self.cmd_pub.publish(twist)
            self.get_logger().info(
                '[停车] 未收到任何 %s 消息 (检查两端是否运行 / ROS_DOMAIN_ID / 话题名)'
                % self.center_topic)
            return

        # 2) 中心线无效 或 超时 -> 停车
        if not self.has_center:
            self.cmd_pub.publish(twist)
            self.get_logger().info('[停车] 中心线无效 (valid=false), 等待检测恢复')
            return
        dt = (self.get_clock().now() - self.last_center_time).nanoseconds / 1e9
        if dt > self.lost_timeout:
            self.cmd_pub.publish(twist)
            self.get_logger().info('[停车] 中心线超时 %.2fs, 等待恢复' % dt)
            return

        # 3) 大角度 / 大横偏 -> 不允许大转弯, 直接停车等待检测/手动介入
        aphi = abs(self.phi)
        aep = abs(self.e)
        if aphi > self.limit_phi or aep > self.limit_e:
            self.cmd_pub.publish(twist)
            self.get_logger().warn(
                '[停车] 偏差过大, 拒绝大角度修正: phi=%.1f deg(限%.1f) e=%.3f m(限%.3f)'
                % (math.degrees(self.phi), math.degrees(self.limit_phi),
                   self.e, self.limit_e))
            return

        # 4) 仅微调: omega = k_phi*phi + k_e*e, 限幅, 恒定前进
        omega = self.k_phi * self.phi + self.k_e * self.e
        omega = max(-self.max_omega, min(self.max_omega, omega))
        twist.linear.x = self.v_forward
        twist.angular.z = omega

        self.cmd_pub.publish(twist)
        self.get_logger().info(
            '[微调] e=%.3f m  phi=%.1f deg  -> v=%.2f omega=%.2f'
            % (self.e, math.degrees(self.phi), twist.linear.x, twist.angular.z))


def main(args=None):
    rclpy.init(args=args)
    node = CorridorTrack()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
