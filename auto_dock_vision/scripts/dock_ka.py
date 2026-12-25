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
  4) VERIFY_ALIGN 转回正对充电桩, 重新连续识别充电桩计算剩余横向偏差:
                 - 偏差 > align_lat_tol: 重新冻结位姿, 回 ALIGN_ROT 再对齐
                   (最多 max_retries 次)
                 - 偏差达标: 进 ALIGN_FWD 做角度对准
  5) ALIGN_FWD  停车静止后自己重新识别充电桩, 用本阶段新识别结果算正对角度并闭环微调
                (只转角度, 不调位置), 车头平行中轴、正对充电桩
  6) APPROACH   前进 (边进边用识别 contact 方位角微调, 距开口面 stop_dist 停车)
  7) ALIGN_FINAL 停车后微调方向 -> DONE 发布 /dock_aligned=True

说明:
  - 全程靠 /odom 闭环, 不依赖雷达实时识别 (旋转后雷达读不到充电桩)
  - 停车后不要求精确距离, 由后续节点继续前进到充电桩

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
    IDLE, ALIGN_ROT, DRIVE_LAT, VERIFY_ALIGN, ALIGN_FWD, APPROACH, ALIGN_FINAL, DONE = \
        0, 1, 2, 3, 4, 5, 6, 7

    def __init__(self):
        super().__init__('dock_align')

        # ---- 话题 ----
        self.declare_parameter('dock_topic', 'dock_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('aligned_topic', 'dock_aligned')

        # ---- 识别冻结 ----
        self.declare_parameter('trigger_n', 10)      # 连续稳定帧数 -> 冻结充电桩
        self.declare_parameter('min_recog_angle_deg', 5.0)  # 识别到目标的方位角容差(确保可冻结)

        # ---- 控制 ----
        self.declare_parameter('k_yaw', 1.2)
        self.declare_parameter('k_lin', 0.8)
        self.declare_parameter('v_max', 0.15)
        self.declare_parameter('omega_max', 0.50)
        self.declare_parameter('lat_scale', 0.75)       # 横向直行距离缩放 (调小<1 缩短前进距离)

        # ---- 容差 ----
        self.declare_parameter('align_tol_deg', 1.0)     # 旋转对准角度容差
        self.declare_parameter('dist_tol', 0.02)         # 直行距离容差
        self.declare_parameter('align_lat_tol', 0.02)    # 对齐中线校验容忍误差 (横向偏差) m
        self.declare_parameter('max_retries', 3)         # 对齐中线最大重试次数

        # ---- 校验/稳定 ----
        self.declare_parameter('verify_stable_n', 5)     # 静止后稳定识别帧数(校验用)
        self.declare_parameter('settle_lin_thr', 0.01)   # 判定车身静止的线速度阈值 m/s
        self.declare_parameter('settle_ang_thr', 0.02)   # 判定车身静止的角速度阈值 rad/s
        self.declare_parameter('settle_time_s', 1.5)     # 车身静止后再稳定延时, 满后才开始识别(s)
        self.declare_parameter('align_retry_n', 3)       # ALIGN_FWD 角度校验最大微调次数
        self.declare_parameter('verify_timeout_s', 6.0)  # 校验阶段等待识别超时(s)

        # ---- 前进停车 + 最终对准 (识别闭环) ----
        self.declare_parameter('stop_dist', 0.20)        # 前进停车距离(距开口面) m
        self.declare_parameter('head_offset', 0.0)       # 车头到底盘原点(激光)距离
        self.declare_parameter('appr_k_yaw', 0.8)        # 进给微调转向增益
        self.declare_parameter('appr_deadzone_deg', 2.0) # 进给死区
        self.declare_parameter('final_tol_deg', 1.0)     # 最终对准角度容差

        # ---- 控制周期 ----
        self.declare_parameter('ctrl_rate', 20.0)
        self.declare_parameter('debug_log', True)

        g = lambda n: self.get_parameter(n).value
        self.dock_topic = g('dock_topic')
        self.odom_topic = g('odom_topic')
        self.cmd_topic = g('cmd_topic')
        self.aligned_topic = g('aligned_topic')
        self.trigger_n = int(g('trigger_n'))
        self.min_recog_angle = math.radians(float(g('min_recog_angle_deg')))
        self.k_yaw = float(g('k_yaw'))
        self.k_lin = float(g('k_lin'))
        self.v_max = float(g('v_max'))
        self.omega_max = float(g('omega_max'))
        self.lat_scale = float(g('lat_scale'))
        self.align_tol = math.radians(float(g('align_tol_deg')))
        self.dist_tol = float(g('dist_tol'))
        self.align_lat_tol = float(g('align_lat_tol'))
        self.max_retries = int(g('max_retries'))
        self.verify_stable_n = int(g('verify_stable_n'))
        self.settle_lin_thr = float(g('settle_lin_thr'))
        self.settle_ang_thr = float(g('settle_ang_thr'))
        self.settle_time = float(g('settle_time_s'))
        self.align_retry_n = int(g('align_retry_n'))
        self.verify_timeout = float(g('verify_timeout_s'))
        self.stop_dist = float(g('stop_dist'))
        self.head_offset = float(g('head_offset'))
        self.appr_k_yaw = float(g('appr_k_yaw'))
        self.appr_deadzone = math.radians(float(g('appr_deadzone_deg')))
        self.final_tol = math.radians(float(g('final_tol_deg')))
        self.ctrl_rate = float(g('ctrl_rate'))
        self.debug_log = bool(g('debug_log'))

        # ---- 状态 ----
        self.state = self.IDLE
        self.valid_ok = False
        self.valid_cnt = 0
        self.valid_pose = None      # 冻结用 (首次稳定识别)
        self.odom_ok = False
        self.odom_pos = np.zeros(2)
        self.odom_yaw = 0.0
        self.odom_lin = 1.0             # 里程计线速度 (初始视为运动中)
        self.odom_ang = 1.0             # 里程计角速度

        # 充电桩冻结位姿 (odom 绝对)
        self.P_dock = np.zeros(2)       # 充电桩位置
        self.theta_dock = 0.0           # 充电桩中轴方向 (车最终要正对它)

        # 阶段目标
        self.rot_target = 0.0           # 旋转目标朝向
        self.fwd_target = 0.0           # 正对充电桩朝向 (ALIGN_FWD, 由最新识别计算)
        self.lat_dist = 0.0             # 直行横向距离
        self.lat_start_pos = np.zeros(2)  # 直行起点
        self.final_certain_cnt = 0      # 最终对准判稳计数
        self.verify_certain_cnt = 0     # 中线校验判稳计数
        self.retry_cnt = 0              # 对齐中线重试次数
        self.align_fwd_retry = 0        # ALIGN_FWD 角度微调次数
        self.wait_start = None          # 校验阶段等待起点 (超时判断用)
        self.settle_start = None        # 车身开始静止的时刻 (识别稳定计时起点)
        self.settle_ok = False          # 静止稳定满 settle_time_s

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
        self.odom_lin = msg.twist.twist.linear.x
        self.odom_ang = msg.twist.twist.angular.z

    # ==================== 主循环 ==================== #
    def _on_tick(self):
        cmd = Twist()

        if self.state == self.IDLE:
            cmd = self._stage_idle()
        elif self.state == self.ALIGN_ROT:
            cmd = self._stage_align_rot()
        elif self.state == self.DRIVE_LAT:
            cmd = self._stage_drive_lat()
        elif self.state == self.VERIFY_ALIGN:
            cmd = self._stage_verify_align()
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
        """原地识别, 连续稳定后冻结充电桩位姿, 计算阶段目标, 进 ALIGN_ROT.

        识别前先等车身静止并稳定 settle_time_s (移动后识别会抖动, 稳定期间帧不计).
        """
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        # 等待车身静止并稳定 settle_time_s, 稳定期间识别帧清零
        if not self._car_settled():
            self.valid_cnt = 0
            return cmd

        # 稳定后累计识别 trigger_n 帧再冻结
        if not (self.valid_ok and self.valid_cnt >= self.trigger_n and self.odom_ok):
            return cmd

        self.retry_cnt = 0
        self._refreeze()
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
        """用 odom 闭环直线前进, 距离 = 横向偏差, 使底盘中心到充电桩中轴线."""
        cmd = Twist()
        # 已走距离 = 起点到当前的距离 (沿垂线方向)
        moved = math.hypot(self.odom_pos[0] - self.lat_start_pos[0],
                           self.odom_pos[1] - self.lat_start_pos[1])
        remain = self.lat_dist - moved

        # 保持车头方向 (垂线方向) 不偏
        err = self._wrap(self.rot_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)

        # 直行减速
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
            self._debug('[DRIVE_LAT] 已到中心线, 进入 VERIFY_ALIGN(校验)')
            self._go_state(self.VERIFY_ALIGN)
        return cmd

    def _stage_verify_align(self):
        """校验是否真的对齐中线.

        直行结束后车头仍朝中轴垂线方向, 此时识别读不到/不准确, 无法判断横向偏差.
        因此先把车头转回正对充电桩 (theta_dock+π), 然后:
          1) 停车, 用里程计速度判定车身完全静止 (避免运动中识别不准);
          2) 静止状态下连续稳定识别 verify_stable_n 帧 (运动期间的帧一律不算);
          3) 用最新识别计算实际剩余横向偏差:
             - |偏差| <= align_lat_tol: 对齐成功 -> ALIGN_FWD (用最新识别做角度对准)
             - |偏差| >  align_lat_tol 且未超过重试上限: 重新冻结位姿, 回 ALIGN_ROT 再对齐
             - 超过重试上限: 记录并强制角度对准 (避免死循环)
        """
        cmd = Twist()
        cmd.linear.x = 0.0

        # 阶段A: 先用里程计转回正对充电桩
        fwd_target = self._wrap(self.theta_dock + math.pi)
        err = self._wrap(fwd_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)
        self._debug('[VERIFY_ALIGN] 转回正对 目标=%.1f° 当前=%.1f° 误差=%.1f°' %
                    (math.degrees(fwd_target), math.degrees(self.odom_yaw),
                     math.degrees(err)))

        # 还在转: 旋转中识别帧不可靠, 清空等待计时与识别计数
        if abs(err) > self.align_tol or abs(cmd.angular.z) >= 0.02:
            self.wait_start = None
            self.verify_certain_cnt = 0
            self.valid_cnt = 0
            return cmd

        # 已转到位: 停车, 开始等待车身静止
        cmd.angular.z = 0.0
        if self.wait_start is None:
            self.wait_start = self.get_clock().now()

        # 等待车身静止并稳定 settle_time_s (移动后识别会抖动, 稳定期间识别帧不计)
        if not self._car_settled():
            self.valid_cnt = 0
            self.verify_certain_cnt = 0
            self._debug('[VERIFY_ALIGN] 等待静止/稳定 %.1fs lin=%.3f ang=%.3f' %
                        (self.settle_time, self.odom_lin, self.odom_ang))
            return cmd

        # 静止后等待连续稳定识别 verify_stable_n 帧
        if not self._stable_recog():
            self.verify_certain_cnt = 0
            if self._wait_timeout():
                self._debug('[VERIFY_ALIGN] 等待识别超时, 按里程计方向进入角度对准')
                self._go_state(self.ALIGN_FWD)
                return cmd
            self._debug('[VERIFY_ALIGN] 静止等待稳定识别 %d/%d' %
                        (self.valid_cnt, self.verify_stable_n))
            return cmd

        # 用当前识别重新计算剩余横向偏差与角度误差 (不覆盖冻结位姿, 只判断)
        p = self.valid_pose
        rel = np.array([p['contact_x'], p['contact_y']])
        theta_rel = math.atan2(p['axis_y'], p['axis_x'])
        theta_now = self._wrap(self.odom_yaw + theta_rel)
        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        P_now = np.array([[c, -s], [s, c]]) @ rel + self.odom_pos
        n_dock = np.array([math.cos(theta_now), math.sin(theta_now)])
        n_perp = np.array([-n_dock[1], n_dock[0]])
        lat_err = float(np.dot(P_now - self.odom_pos, n_perp))
        ang_err = self._wrap((theta_now + math.pi) - self.odom_yaw)
        self._debug('[VERIFY_ALIGN] 静止识别: 横向偏差=%.3fm(容忍%.3fm) 角度误差=%.2f°' %
                    (lat_err, self.align_lat_tol, math.degrees(ang_err)))

        # 判稳 (连续稳定识别多帧且偏差一致小)
        if abs(lat_err) <= self.align_lat_tol:
            self.verify_certain_cnt += 1
        else:
            self.verify_certain_cnt = 0

        if abs(lat_err) <= self.align_lat_tol and self.verify_certain_cnt >= 3:
            # 位置已达标: 进 ALIGN_FWD 做角度对准 (它会在停车静止后自己重新识别来校准)
            self._debug('[VERIFY_ALIGN] 对齐成功(偏差%.3f<=%.3f), 进 ALIGN_FWD 角度对准' %
                        (lat_err, self.align_lat_tol))
            self._go_state(self.ALIGN_FWD)
            return cmd

        # 偏差超容忍 -> 尝试重新对齐
        if abs(lat_err) > self.align_lat_tol:
            if self.retry_cnt < self.max_retries:
                self.retry_cnt += 1
                self._refreeze()
                self._debug('[VERIFY_ALIGN] 偏差超容忍(%.3f>%.3f), 第%d次重新对齐' %
                            (lat_err, self.align_lat_tol, self.retry_cnt))
                self._go_state(self.ALIGN_ROT)
            else:
                self._debug('[VERIFY_ALIGN] 已达最大重试次数(%d), 强制角度对准后前进' %
                            self.max_retries)
                self._go_state(self.ALIGN_FWD)
        return cmd

    def _refreeze(self):
        """用当前识别结果重新冻结充电桩位姿并计算阶段目标 (IDLE 和重试共用)."""
        p = self.valid_pose
        # 充电桩相对车位置 (contact, 车系)
        rel = np.array([p['contact_x'], p['contact_y']])
        # 充电桩中轴方向: 用 axis (指向机器人侧)
        theta_robot_rel = math.atan2(p['axis_y'], p['axis_x'])
        # 充电桩中轴的 odom 绝对方向
        self.theta_dock = self._wrap(self.odom_yaw + theta_robot_rel)
        # 充电桩的 odom 绝对位置
        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        R = np.array([[c, -s], [s, c]])
        self.P_dock = R @ rel + self.odom_pos
        # 横向偏差 (有符号): v 在垂线方向上的投影
        n_dock = np.array([math.cos(self.theta_dock), math.sin(self.theta_dock)])
        v = self.P_dock - self.odom_pos
        n_perp = np.array([-n_dock[1], n_dock[0]])
        self.lat_dist = float(np.dot(v, n_perp))
        # 旋转目标: 中轴垂线方向 (消除横向偏差)
        if self.lat_dist >= 0:
            self.rot_target = self._wrap(self.theta_dock + math.pi / 2.0)
        else:
            self.rot_target = self._wrap(self.theta_dock - math.pi / 2.0)
        # 直行距离取正并缩放
        self.lat_dist = abs(self.lat_dist) * self.lat_scale
        self._debug('[重冻结] 充电桩odom=(%.3f,%.3f) 中轴=%.1f° 横向偏差=%.3fm' %
                    (self.P_dock[0], self.P_dock[1], math.degrees(self.theta_dock),
                     self.lat_dist))

    def _stage_align_fwd(self):
        """停车静止后自己重新识别来校准角度: 车头平行中轴、正对充电桩 (只转角度, 不调位置).

        本阶段不沿用上一阶段的识别结果, 每轮都:
          1) 停车, 等待车身完全静止并稳定 settle_time_s (移动后识别会抖动);
          2) 稳定后自己重新识别 verify_stable_n 帧 (进状态时识别计数已清零, 只用本阶段新帧);
          3) 用这套新识别结果计算正对目标 (axis 反方向, 指向充电桩) 与角度误差;
          4) 误差 <= align_tol_deg: 识别确认对准, 进 APPROACH 前进;
             误差超容忍: 用新识别结果更新目标再转 (最多 align_retry_n 次);
             识别不到超时: 按里程计兜底角度继续前进.
        """
        cmd = Twist()
        cmd.linear.x = 0.0

        # 阶段A: 按当前目标角度旋转 (目标由本阶段识别算出, 兜底为 theta_dock+π)
        err = self._wrap(self.fwd_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)
        self._debug('[ALIGN_FWD] 转角度 目标=%.1f° 当前=%.1f° 误差=%.1f°' %
                    (math.degrees(self.fwd_target), math.degrees(self.odom_yaw),
                     math.degrees(err)))

        # 还在转: 旋转中识别帧不可靠, 清零, 转完再自己重新识别
        if abs(err) > self.align_tol or abs(cmd.angular.z) >= 0.02:
            self.wait_start = None
            self.valid_cnt = 0
            return cmd

        # 已转到位: 停车, 开始等待车身静止
        cmd.angular.z = 0.0
        if self.wait_start is None:
            self.wait_start = self.get_clock().now()

        # 等待车身静止并稳定 settle_time_s (移动后识别会抖动, 稳定期间识别帧不计)
        if not self._car_settled():
            self.valid_cnt = 0
            self._debug('[ALIGN_FWD] 等待静止/稳定 %.1fs lin=%.3f ang=%.3f' %
                        (self.settle_time, self.odom_lin, self.odom_ang))
            return cmd

        # 静止后自己重新识别 verify_stable_n 帧 (进状态时 valid_cnt 已清零)
        if not self._stable_recog():
            if self._wait_timeout():
                self._debug('[ALIGN_FWD] 重新识别超时, 按里程计角度继续前进')
                self._go_state(self.APPROACH)
                return cmd
            self._debug('[ALIGN_FWD] 静止后自己重新识别 %d/%d' %
                        (self.valid_cnt, self.verify_stable_n))
            return cmd

        # 用这套自己重新识别到的结果计算角度误差并校准
        p = self.valid_pose
        theta_rel = math.atan2(p['axis_y'], p['axis_x'])
        theta_now = self._wrap(self.odom_yaw + theta_rel)
        ang_err = self._wrap((theta_now + math.pi) - self.odom_yaw)
        self._debug('[ALIGN_FWD] 重新识别校准: 角度误差=%.2f° (容忍=%.1f°), 已微调%d次' %
                    (math.degrees(ang_err), math.degrees(self.align_tol),
                     self.align_fwd_retry))

        # 识别确认对准 -> 前进
        if abs(ang_err) <= self.align_tol:
            self._debug('[ALIGN_FWD] 识别确认已正对充电桩, 进入 APPROACH(前进)')
            self._go_state(self.APPROACH)
            return cmd

        # 还没对准: 用本次重新识别的结果更新目标再转, 限制次数防死循环
        if self.align_fwd_retry < self.align_retry_n:
            self.align_fwd_retry += 1
            self.fwd_target = self._wrap(theta_now + math.pi)
            self.wait_start = None
            self.valid_cnt = 0
            self._debug('[ALIGN_FWD] 角度偏差%.2f°超容忍, 第%d次重新旋转校准' %
                        (math.degrees(ang_err), self.align_fwd_retry))
            return cmd

        self._debug('[ALIGN_FWD] 角度微调达上限(%d次), 强制前进' % self.align_retry_n)
        self._go_state(self.APPROACH)
        return cmd

    def _stage_approach(self):
        """前进: 边进边用识别 contact 方位角微调保持中线, 距开口面 stop_dist 停车."""
        cmd = Twist()

        # 识别丢失: 原地停等恢复
        if not self.valid_ok:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return cmd

        # 微调朝向: 用识别 contact 方位角 (低增益+死区), 保持对准中线
        contact_ang = math.atan2(self.valid_pose['contact_y'],
                                 self.valid_pose['contact_x'])
        if abs(contact_ang) <= self.appr_deadzone:
            cmd.angular.z = 0.0
        else:
            over = contact_ang - math.copysign(self.appr_deadzone, contact_ang)
            cmd.angular.z = self._clamp(self.appr_k_yaw * over, self.omega_max)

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

        self._debug('[APPROACH] 距离=%.3fm 对准=%.1f° v=%.3f' %
                    (apex_dist, math.degrees(contact_ang), cmd.linear.x))

        # 到 stop_dist 且对准 -> 进 ALIGN_FINAL (停车后微调)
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

        # 连续 3 帧对准 -> 完成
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

    def _car_stopped(self):
        """用里程计速度判定车身是否已完全静止."""
        return (abs(self.odom_lin) <= self.settle_lin_thr and
                abs(self.odom_ang) <= self.settle_ang_thr)

    def _car_settled(self):
        """车身静止且稳定满 settle_time_s (移动后识别会抖动, 识别前必须等这段时间)."""
        if not self._car_stopped():
            self.settle_start = None
            self.settle_ok = False
            return False
        now = self.get_clock().now()
        if self.settle_start is None:
            self.settle_start = now
            self.settle_ok = False
            return False
        if (now - self.settle_start).nanoseconds / 1e9 >= self.settle_time:
            self.settle_ok = True
            return True
        return False

    def _stable_recog(self):
        """车身静止稳定满 settle_time_s 后, 累计识别 verify_stable_n 帧."""
        return (self._car_settled() and self.valid_ok and self.odom_ok and
                self.valid_cnt >= self.verify_stable_n)

    def _wait_timeout(self):
        """校验阶段等待识别是否超时 (防止死等)."""
        if self.wait_start is None:
            return False
        dt = (self.get_clock().now() - self.wait_start).nanoseconds / 1e9
        return dt > self.verify_timeout

    def _go_state(self, s):
        self.state = s
        self.state_enter_time = self.get_clock().now()
        if s == self.ALIGN_FWD:
            self.align_fwd_retry = 0
            self.valid_cnt = 0                  # 自己重新识别: 本阶段识别帧从0开始
            self.fwd_target = self._wrap(self.theta_dock + math.pi)  # 兜底目标(识别不到时用)
        if s in (self.VERIFY_ALIGN, self.ALIGN_FWD):
            self.wait_start = None
            self.settle_start = None    # 重新走静止稳定延时再识别
            self.settle_ok = False
        if self.debug_log:
            names = {self.IDLE: 'IDLE', self.ALIGN_ROT: 'ALIGN_ROT',
                     self.DRIVE_LAT: 'DRIVE_LAT', self.VERIFY_ALIGN: 'VERIFY_ALIGN',
                     self.ALIGN_FWD: 'ALIGN_FWD',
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