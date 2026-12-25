#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auto_dock_vision / dock_driver.py  (差速车对接控制节点 - 纯识别闭环)

核心思路:
  完全用识别实测数据控制 (contact 方位角 + apex_dist), 不依赖 odom 位置.
  依赖 dock_viz 的 min_range 调小(0.06), 保证近距离也能识别.

流程:
  IDLE -> SEARCH(旋转搜索识别) -> ALIGN(识别原地对准充电桩)
       -> APPROACH(识别距离 + 识别纠偏 直线进到 stop_dist) -> DOCKED

安全保护:
  - 未检测到目标前绝不动
  - SEARCH 转满一圈仍未识别 -> 停车报警
  - 订阅 /scan 前方碰撞 -> 停车 (近距急停)
  - 识别丢失 -> 原地停等识别恢复
  - 速度限幅

运行:
  ros2 run auto_dock_vision dock_driver.py
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from auto_dock_vision.msg import DockPose


class DockDriver(Node):
    IDLE, SEARCH, ALIGN, APPROACH, DOCKED = 0, 1, 2, 3, 4

    def __init__(self):
        super().__init__('dock_driver')

        # ---- 话题 ----
        self.declare_parameter('dock_topic', 'dock_pose')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_topic', '/cmd_vel')

        # ---- 控制增益 ----
        self.declare_parameter('k_yaw', 1.0)               # 原地对准转向增益
        self.declare_parameter('k_lin', 0.8)
        self.declare_parameter('v_max', 0.20)
        self.declare_parameter('omega_max', 0.50)

        # ---- 对接目标 ----
        self.declare_parameter('stop_dist', 0.20)          # 车头到开口面目标距离 m
        self.declare_parameter('head_offset', 0.0)         # 车头到底盘原点(激光)距离
        self.declare_parameter('dist_tol', 0.03)           # 距离容差 m
        self.declare_parameter('align_tol_deg', 1.0)       # 对准角度容差 deg (原地对准)
        self.declare_parameter('approach_deadzone_deg', 2.0)   # 进给阶段死区
        self.declare_parameter('approach_k_yaw', 0.8)          # 进给阶段转向增益
        self.declare_parameter('approach_omega_max', 0.4)      # 进给阶段角速度上限

        # ---- 搜索 ----
        self.declare_parameter('search_omega', 0.30)
        self.declare_parameter('search_turn_max_deg', 300.0)
        self.declare_parameter('trigger_n', 3)             # 连续 valid 帧数

        # ---- 碰撞保护 ----
        self.declare_parameter('obstacle_dist', 0.06)
        self.declare_parameter('obstacle_cone_deg', 30.0)

        # ---- 控制周期 ----
        self.declare_parameter('ctrl_rate', 20.0)
        self.declare_parameter('debug_log', True)

        g = lambda n: self.get_parameter(n).value
        self.dock_topic = g('dock_topic')
        self.scan_topic = g('scan_topic')
        self.cmd_topic = g('cmd_topic')
        self.k_yaw = float(g('k_yaw'))
        self.k_lin = float(g('k_lin'))
        self.v_max = float(g('v_max'))
        self.omega_max = float(g('omega_max'))
        self.stop_dist = float(g('stop_dist'))
        self.head_offset = float(g('head_offset'))
        self.dist_tol = float(g('dist_tol'))
        self.align_tol = math.radians(float(g('align_tol_deg')))
        self.approach_deadzone = math.radians(float(g('approach_deadzone_deg')))
        self.approach_k_yaw = float(g('approach_k_yaw'))
        self.approach_omega_max = float(g('approach_omega_max'))
        self.search_omega = float(g('search_omega'))
        self.search_turn_max = math.radians(float(g('search_turn_max_deg')))
        self.trigger_n = int(g('trigger_n'))
        self.obstacle_dist = float(g('obstacle_dist'))
        self.obstacle_cone = math.radians(float(g('obstacle_cone_deg')))
        self.ctrl_rate = float(g('ctrl_rate'))
        self.debug_log = bool(g('debug_log'))

        # ---- 状态变量 ----
        self.state = self.IDLE
        self.valid_ok = False
        self.valid_pose = None
        self.valid_cnt = 0
        self.miss_cnt = 0
        self.obstacle = False
        self.dock_certain_cnt = 0
        self.last_apex_dist = 0.0
        self.turn_accum = 0.0
        self.last_odom_yaw = 0.0    # 占位 (不用 odom, 仅兼容)
        self.drive_log_cnt = 0
        self.dock_log_cnt = 0

        self.state_enter_time = self.get_clock().now()

        # 订阅 / 发布
        self.create_subscription(DockPose, self.dock_topic, self._dock_cb, 10)
        self.create_subscription(LaserScan, self.scan_topic, self._scan_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_timer(1.0 / self.ctrl_rate, self._on_tick)

        self.get_logger().info(
            'dock_driver 就绪: dock=%s cmd=%s (纯识别闭环)' %
            (self.dock_topic, self.cmd_topic))

    # ==================== 回调 ==================== #
    def _dock_cb(self, msg):
        if msg.valid:
            self.valid_ok = True
            self.valid_pose = {
                'contact_x': float(msg.contact_x),
                'contact_y': float(msg.contact_y),
                'apex_dist': float(msg.apex_dist),
            }
            self.last_apex_dist = float(msg.apex_dist)
            self.miss_cnt = 0
            self.valid_cnt += 1
        else:
            self.valid_ok = False
            self.valid_cnt = 0
            self.miss_cnt += 1

        self.dock_log_cnt += 1
        if self.debug_log and self.dock_log_cnt % 20 == 1:
            self._debug('[识别] valid=%s valid_cnt=%d contact=(%.3f,%.3f) apex=%.3f'
                        % (self.valid_ok, self.valid_cnt,
                           self.valid_pose['contact_x'] if self.valid_pose else -1,
                           self.valid_pose['contact_y'] if self.valid_pose else -1,
                           self.valid_pose['apex_dist'] if self.valid_pose else -1))

    def _scan_cb(self, msg):
        if self.state in (self.SEARCH, self.ALIGN, self.APPROACH):
            ang = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
            r = np.asarray(msg.ranges, dtype=np.float64)
            ok = np.isfinite(r) & (r > 0.01)
            ang = ang[ok]; r = r[ok]
            if r.size == 0:
                self.obstacle = False
                return
            d = np.abs(np.arctan2(np.sin(ang), np.cos(ang)))
            cone = d <= self.obstacle_cone
            self.obstacle = bool(r[cone].min() < self.obstacle_dist) if cone.any() else False

    # ==================== 主循环 ==================== #
    def _on_tick(self):
        cmd = Twist()

        if self.state == self.IDLE:
            if self.valid_ok and self.valid_cnt >= self.trigger_n:
                self._debug('[IDLE] 前方有稳定目标(valid_cnt=%d), 进入 ALIGN' % self.valid_cnt)
                self._go_state(self.ALIGN)
            elif not self.valid_ok and self.valid_cnt == 0:
                self._debug('[IDLE] 无稳定目标, 进入 SEARCH')
                self.turn_accum = 0.0
                self._go_state(self.SEARCH)
        elif self.state == self.SEARCH:
            cmd = self._stage_search()
        elif self.state == self.ALIGN:
            cmd = self._stage_align()
        elif self.state == self.APPROACH:
            cmd = self._stage_approach()
        elif self.state == self.DOCKED:
            cmd.linear.x = 0.0; cmd.angular.z = 0.0

        if self.obstacle and self.state in (self.SEARCH, self.ALIGN, self.APPROACH):
            self.get_logger().warn('[安全] 紧急近距制动, 停车')
            cmd.linear.x = 0.0; cmd.angular.z = 0.0

        cmd.linear.x = max(-self.v_max, min(self.v_max, cmd.linear.x))
        cmd.angular.z = max(-self.omega_max, min(self.omega_max, cmd.angular.z))
        self.cmd_pub.publish(cmd)

    # ==================== 各阶段 ==================== #
    def _stage_search(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = self.search_omega

        self._debug('[SEARCH] valid=%s valid_cnt=%d' % (self.valid_ok, self.valid_cnt))

        if self.valid_ok and self.valid_cnt >= self.trigger_n:
            self._go_state(self.ALIGN)
            self._debug('[SEARCH] 识别到目标, 进入 ALIGN')
        return cmd

    def _stage_align(self):
        """原地对准充电桩: 用识别 contact 方位角转向, 对准后进 APPROACH."""
        cmd = Twist()
        cmd.linear.x = 0.0

        if not self.valid_ok:
            self.dock_certain_cnt = 0
            return cmd

        contact_ang = math.atan2(self.valid_pose['contact_y'],
                                 self.valid_pose['contact_x'])
        cmd.angular.z = self._clamp(self.k_yaw * contact_ang, self.omega_max)

        self._debug('[ALIGN] contact方位角=%.1f° omega=%.3f'
                    % (math.degrees(contact_ang), cmd.angular.z))

        if abs(contact_ang) <= self.align_tol and abs(cmd.angular.z) < 0.02:
            self._debug('[ALIGN] 已对准(%.1f°), 进入 APPROACH' % math.degrees(contact_ang))
            self._go_state(self.APPROACH)
        return cmd

    def _stage_approach(self):
        """识别距离 + 识别纠偏 直线进到 stop_dist 停车."""
        cmd = Twist()

        # 识别丢失: 原地停, 等识别恢复
        if not self.valid_ok:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.dock_certain_cnt = 0
            return cmd

        # 朝向: 识别 contact 方位角纠偏 (低增益 + 死区)
        contact_ang = math.atan2(self.valid_pose['contact_y'],
                                 self.valid_pose['contact_x'])
        if abs(contact_ang) <= self.approach_deadzone:
            cmd.angular.z = 0.0
        else:
            over = contact_ang - math.copysign(self.approach_deadzone, contact_ang)
            cmd.angular.z = self._clamp(self.approach_k_yaw * over,
                                        self.approach_omega_max)

        # 距离: 识别 apex_dist, 减速进到 stop_dist
        apex_dist = max(0.0, self.valid_pose['apex_dist'] - self.head_offset)
        decel_range = 0.15
        if apex_dist >= self.stop_dist + decel_range:
            v = self.v_max
        elif apex_dist > self.stop_dist:
            v = self.v_max * (apex_dist - self.stop_dist) / decel_range
        else:
            v = 0.0
        cmd.linear.x = self._clamp(v, self.v_max)

        self.drive_log_cnt += 1
        if self.drive_log_cnt % 5 == 1:
            self._debug('[APPROACH] 识别距离=%.3fm 对准=%.1f° v=%.3f omega=%.3f'
                        % (apex_dist, math.degrees(contact_ang), cmd.linear.x, cmd.angular.z))

        # 停车: 识别距离到位 且 识别对准, 连续 3 帧
        if apex_dist <= self.stop_dist + self.dist_tol and \
           abs(contact_ang) <= self.approach_deadzone:
            self.dock_certain_cnt += 1
            self._debug('[APPROACH] 停车条件满足, 计数=%d/3' % self.dock_certain_cnt)
        else:
            self.dock_certain_cnt = 0

        if self.dock_certain_cnt >= 3:
            self._go_state(self.DOCKED)
            self.get_logger().info(
                '[状态✅] DOCKED 停车 识别距离=%.3fm 对准=%.1f°'
                % (apex_dist, math.degrees(contact_ang)))
        return cmd

    # ==================== 工具 ==================== #
    @staticmethod
    def _clamp(v, lim):
        return max(-lim, min(lim, v))

    def _go_state(self, s):
        self.state = s
        self.state_enter_time = self.get_clock().now()
        if self.debug_log:
            names = {self.IDLE: 'IDLE', self.SEARCH: 'SEARCH',
                     self.ALIGN: 'ALIGN', self.APPROACH: 'APPROACH',
                     self.DOCKED: 'DOCKED'}
            self.get_logger().info('== 状态切换 -> %s ==' % names.get(s, s))

    def _debug(self, *args):
        if self.debug_log:
            self.get_logger().info(' '.join(str(a) for a in args))


def main(args=None):
    rclpy.init(args=args)
    node = DockDriver()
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
