#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auto_dock_vision / dock_align.py  (差速车对齐节点 - 用里程计闭环)

流程 (差速车不能横移, 用"旋转->直行->再旋转"实现横向位移):
  1) IDLE       原地识别, 连续稳定 trigger_n(10) 帧后冻结充电桩 odom 绝对位姿
                (充电桩位置 + 中轴方向). 因之后旋转雷达读不到, 位置只在此记录一次.
  2) ALIGN_ROT  用 /odom 闭环原地旋转, 使车头方向 = 充电桩中轴垂线方向 (θ+90°)
  3) DRIVE_LAT  用 /odom 闭环直线前进, 前进距离 = 车底盘中心到充电桩中轴线的
                垂直距离(横向偏差), 使底盘中心落到充电桩中轴线上
  4) ALIGN_FWD  用 /odom 闭环原地旋转, 使车头方向正对充电桩 (θ+π)
  5) APPROACH   前进: 边进边用识别 contact 方位角微调, 距开口面 stop_dist 停车
  6) ALIGN_FINAL 停车后原地微调对准充电桩
  7) DONE       对齐完成, 发布 /dock_aligned=True

运行:
  ros2 run auto_dock_vision dock_align.py
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from auto_dock_vision.msg import DockPose


def quat_to_yaw(q):
    """四元数(x,y,z,w) -> yaw (弧度, [-pi, pi])."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DockAlign(Node):
    IDLE, ALIGN_ROT, DRIVE_LAT, ALIGN_FWD, APPROACH, ALIGN_FINAL, DONE = 0, 1, 2, 3, 4, 5, 6

    def __init__(self):
        super().__init__('dock_align')

        # ---- 话题 ----
        self.declare_parameter('dock_topic', 'dock_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('aligned_topic', 'dock_aligned')

        # ---- 识别冻结 ----
        self.declare_parameter('trigger_n', 10)      # 连续稳定帧数 -> 冻结充电桩

        # ---- 控制 ----
        self.declare_parameter('k_yaw', 1.2)
        self.declare_parameter('k_lin', 0.8)
        self.declare_parameter('v_max', 0.15)
        self.declare_parameter('omega_max', 0.50)

        # ---- 容差 ----
        self.declare_parameter('align_tol_deg', 1.0)     # 旋转对准角度容差
        self.declare_parameter('dist_tol', 0.02)         # 直行距离容差

        # ---- 前进停车 + 最终对准 (识别闭环) ----
        self.declare_parameter('stop_dist', 0.20)        # 前进停车距离(距开口面) m
        self.declare_parameter('head_offset', 0.0)       # 车头到底盘原点(激光)距离
        self.declare_parameter('appr_k_yaw', 0.8)        # 进给微调转向增益
        self.declare_parameter('appr_deadzone_deg', 2.0) # 进给死区
        self.declare_parameter('final_tol_deg', 1.0)     # 最终对准角度容差

        # ---- 横向缩放/偏移 ----
        self.declare_parameter('lat_scale', 0.76)        # 横向直行距离缩放
        self.declare_parameter('angle_offset', 0.0)      # 旋转目标角度偏移(度)

        # ---- 控制周期 ----
        self.declare_parameter('ctrl_rate', 20.0)
        self.declare_parameter('debug_log', True)

        g = lambda n: self.get_parameter(n).value
        self.dock_topic = g('dock_topic')
        self.odom_topic = g('odom_topic')
        self.cmd_topic = g('cmd_topic')
        self.aligned_topic = g('aligned_topic')
        self.trigger_n = int(g('trigger_n'))
        self.k_yaw = float(g('k_yaw'))
        self.k_lin = float(g('k_lin'))
        self.v_max = float(g('v_max'))
        self.omega_max = float(g('omega_max'))
        self.align_tol = math.radians(float(g('align_tol_deg')))
        self.dist_tol = float(g('dist_tol'))
        self.stop_dist = float(g('stop_dist'))
        self.head_offset = float(g('head_offset'))
        self.appr_k_yaw = float(g('appr_k_yaw'))
        self.appr_deadzone = math.radians(float(g('appr_deadzone_deg')))
        self.final_tol = math.radians(float(g('final_tol_deg')))
        self.lat_scale = float(g('lat_scale'))
        self.angle_offset = math.radians(float(g('angle_offset')))
        self.ctrl_rate = float(g('ctrl_rate'))
        self.debug_log = bool(g('debug_log'))

        # ---- 状态 ----
        self.state = self.IDLE
        self.valid_ok = False
        self.valid_cnt = 0
        self.valid_pose = None
        self.odom_ok = False
        self.odom_pos = np.zeros(2)
        self.odom_yaw = 0.0

        # 充电桩冻结位姿 (odom 绝对)
        self.P_dock = np.zeros(2)       # 充电桩位置
        self.theta_dock = 0.0           # 充电桩中轴方向 (axis 指向机器人)

        # 阶段目标
        self.rot_target = 0.0
        self.lat_dist = 0.0
        self.lat_start_pos = np.zeros(2)
        self.final_certain_cnt = 0

        self.drive_log_cnt = 0
        self.dock_log_cnt = 0
        self.state_enter_time = self.get_clock().now()

        # 订阅 / 发布
        self.create_subscription(DockPose, self.dock_topic, self._dock_cb, 10)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.aligned_pub = self.create_publisher(Bool, self.aligned_topic, 10)
        self.create_timer(1.0 / self.ctrl_rate, self._on_tick)

        self.get_logger().info(
            'dock_align 就绪: dock=%s odom=%s cmd=%s, 状态 IDLE'
            % (self.dock_topic, self.odom_topic, self.cmd_topic))

    # ==================== 回调 ==================== #
    def _dock_cb(self, msg):
        if msg.valid:
            self.valid_ok = True
            self.valid_pose = {
                'contact_x': float(msg.contact_x),
                'contact_y': float(msg.contact_y),
                'axis_x': float(msg.axis_x),
                'axis_y': float(msg.axis_y),
                'apex_dist': float(msg.apex_dist),
            }
            self.valid_cnt += 1
        else:
            self.valid_ok = False
            self.valid_cnt = 0

    def _odom_cb(self, msg):
        self.odom_ok = True
        self.odom_pos = np.array([msg.pose.pose.position.x,
                                  msg.pose.pose.position.y])
        self.odom_yaw = quat_to_yaw(msg.pose.pose.orientation)

    # ==================== 主循环 ==================== #
    def _on_tick(self):
        cmd = Twist()

        if self.state == self.IDLE:
            cmd = self._stage_idle()
        elif self.state == self.ALIGN_ROT:
            cmd = self._stage_align_rot()
        elif self.state == self.DRIVE_LAT:
            cmd = self._stage_drive_lat()
        elif self.state == self.ALIGN_FWD:
            cmd = self._stage_align_fwd()
        elif self.state == self.APPROACH:
            cmd = self._stage_approach()
        elif self.state == self.ALIGN_FINAL:
            cmd = self._stage_align_final()
        elif self.state == self.DONE:
            cmd.linear.x = 0.0; cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)

    # ==================== 各阶段 ==================== #
    def _stage_idle(self):
        """原地识别, 连续稳定后冻结充电桩位姿, 计算阶段目标, 进 ALIGN_ROT."""
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        if not (self.valid_ok and self.valid_cnt >= self.trigger_n and self.odom_ok):
            return cmd

        p = self.valid_pose
        rel = np.array([p['contact_x'], p['contact_y']])
        theta_robot_rel = math.atan2(p['axis_y'], p['axis_x'])
        self.theta_dock = self._wrap(self.odom_yaw + theta_robot_rel)

        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        R = np.array([[c, -s], [s, c]])
        self.P_dock = R @ rel + self.odom_pos

        n_dock = np.array([math.cos(self.theta_dock), math.sin(self.theta_dock)])
        v = self.P_dock - self.odom_pos
        n_perp = np.array([-n_dock[1], n_dock[0]])
        self.lat_dist = float(np.dot(v, n_perp))

        if self.lat_dist >= 0:
            self.rot_target = self._wrap(self.theta_dock + math.pi / 2.0)
        else:
            self.rot_target = self._wrap(self.theta_dock - math.pi / 2.0)
        self.rot_target = self._wrap(self.rot_target + self.angle_offset)
        self.lat_dist = abs(self.lat_dist) * self.lat_scale

        self._debug('[冻结] contact相对车=(%.3f,%.3f)' % (p['contact_x'], p['contact_y']))
        self._debug('[冻结] 充电桩odom=(%.3f,%.3f) 中轴方向=%.1f°' %
                    (self.P_dock[0], self.P_dock[1], math.degrees(self.theta_dock)))
        self._debug('[冻结] 横向偏差=%.3fm, 旋转目标=%.1f°' %
                    (self.lat_dist, math.degrees(self.rot_target)))
        self._go_state(self.ALIGN_ROT)
        return cmd

    def _stage_align_rot(self):
        """用 odom 原地旋转到中轴垂线方向."""
        cmd = Twist()
        cmd.linear.x = 0.0
        err = self._wrap(self.rot_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)

        self._debug('[ALIGN_ROT] 目标=%.1f° 当前=%.1f° 误差=%.1f°' %
                    (math.degrees(self.rot_target), math.degrees(self.odom_yaw),
                     math.degrees(err)))

        if abs(err) < self.align_tol and abs(cmd.angular.z) < 0.02:
            self.lat_start_pos = self.odom_pos.copy()
            self._debug('[ALIGN_ROT] 已到垂线方向, 记录直行起点')
            self._go_state(self.DRIVE_LAT)
        return cmd

    def _stage_drive_lat(self):
        """用 odom 闭环直线前进, 距离 = 横向偏差."""
        cmd = Twist()
        moved = math.hypot(self.odom_pos[0] - self.lat_start_pos[0],
                           self.odom_pos[1] - self.lat_start_pos[1])
        remain = self.lat_dist - moved

        err = self._wrap(self.rot_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)

        decel = 0.08
        if remain >= decel:
            v = self.v_max
        elif remain > 0:
            v = self.v_max * remain / decel
        else:
            v = 0.0
        cmd.linear.x = self._clamp(v, self.v_max)

        self._debug('[DRIVE_LAT] 已走=%.3fm 剩余=%.3fm 目标=%.3fm' %
                    (moved, remain, self.lat_dist))

        if remain <= self.dist_tol:
            self._debug('[DRIVE_LAT] 已到中心线, 进入 ALIGN_FWD')
            self._go_state(self.ALIGN_FWD)
        return cmd

    def _stage_align_fwd(self):
        """用 odom 原地旋转正对充电桩 (axis 反方向)."""
        cmd = Twist()
        cmd.linear.x = 0.0
        fwd_target = self._wrap(self.theta_dock + math.pi)
        err = self._wrap(fwd_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)

        self._debug('[ALIGN_FWD] 正对目标=%.1f° 当前=%.1f° 误差=%.1f°' %
                    (math.degrees(fwd_target), math.degrees(self.odom_yaw),
                     math.degrees(err)))

        if abs(err) < self.align_tol and abs(cmd.angular.z) < 0.02:
            self._debug('[ALIGN_FWD] 已正对充电桩, 进入 APPROACH(前进)')
            self._go_state(self.APPROACH)
        return cmd

    def _stage_approach(self):
        """前进: 边进边用识别 contact 方位角微调, 距开口面 stop_dist 停车."""
        cmd = Twist()

        if not self.valid_ok:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return cmd

        contact_ang = math.atan2(self.valid_pose['contact_y'],
                                 self.valid_pose['contact_x'])
        if abs(contact_ang) <= self.appr_deadzone:
            cmd.angular.z = 0.0
        else:
            over = contact_ang - math.copysign(self.appr_deadzone, contact_ang)
            cmd.angular.z = self._clamp(self.appr_k_yaw * over, self.omega_max)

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
            self._debug('[APPROACH] 距离=%.3fm 对准=%.1f° v=%.3f' %
                        (apex_dist, math.degrees(contact_ang), cmd.linear.x))

        if apex_dist <= self.stop_dist + self.dist_tol and \
           abs(contact_ang) <= self.appr_deadzone:
            self._debug('[APPROACH] 已到 %.0fcm, 进入 ALIGN_FINAL(微调)' % (self.stop_dist * 100))
            self._go_state(self.ALIGN_FINAL)
        return cmd

    def _stage_align_final(self):
        """停车后微调方向, 对准充电桩 (用识别 contact 方位角)."""
        cmd = Twist()
        cmd.linear.x = 0.0

        if not self.valid_ok:
            cmd.angular.z = 0.0
            return cmd

        contact_ang = math.atan2(self.valid_pose['contact_y'],
                                 self.valid_pose['contact_x'])
        cmd.angular.z = self._clamp(self.appr_k_yaw * contact_ang, self.omega_max)

        self._debug('[ALIGN_FINAL] 对准偏差=%.1f° omega=%.3f' %
                    (math.degrees(contact_ang), cmd.angular.z))

        if abs(contact_ang) <= self.final_tol and abs(cmd.angular.z) < 0.02:
            self.final_certain_cnt += 1
        else:
            self.final_certain_cnt = 0

        if self.final_certain_cnt >= 3:
            self._debug('[ALIGN_FINAL] 已对准, 完成')
            self._go_state(self.DONE)
        return cmd

    # ==================== 工具 ==================== #
    @staticmethod
    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def _clamp(v, lim):
        return max(-lim, min(lim, v))

    def _go_state(self, s):
        self.state = s
        self.state_enter_time = self.get_clock().now()
        if self.debug_log:
            names = {self.IDLE: 'IDLE', self.ALIGN_ROT: 'ALIGN_ROT',
                     self.DRIVE_LAT: 'DRIVE_LAT', self.ALIGN_FWD: 'ALIGN_FWD',
                     self.APPROACH: 'APPROACH', self.ALIGN_FINAL: 'ALIGN_FINAL',
                     self.DONE: 'DONE'}
            self.get_logger().info('== 状态切换 -> %s ==' % names.get(s, s))
        if s == self.DONE:
            msg = Bool()
            msg.data = True
            self.aligned_pub.publish(msg)
            self.get_logger().info('对齐完成, 已发布 /%s=True' % self.aligned_topic)

    def _debug(self, *args):
        if self.debug_log:
            self.get_logger().info(' '.join(str(a) for a in args))


def main(args=None):
    rclpy.init(args=args)
    node = DockAlign()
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
