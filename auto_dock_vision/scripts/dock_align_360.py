#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auto_dock_vision / dock_align_360.py  (差速车 车尾对接节点: 侧身对准 -> 倒车入桩)

配套识别节点: dock_viz_360.py (360° 内凹梯形桩识别, 输出 dock_pose).
与旧 dock_align.py (车头对接) 的差异:
  1) 识别语义按 dock_viz_360:
       - apex_x/apex_y   = 槽心 (开口中心), 不是旧 V 形顶点
       - axis            = 开口法向, 已做 180° 消歧, 由桩指向机器人
       - contact         = 槽心沿 axis 外移 offset_m(默认 5cm) 的对接目标点
       - apex_dist       = 机器人原点到"槽心"的距离 (不是到 contact 的距离)
     => 本节点一律用 contact_x/contact_y 自己算距离和方位, 不用 apex_dist, 避免语义混淆.
  2) 对接体变了: 侧身对准(把底盘中心摆到桩的中轴线上) 之后, 原地转 90° 让车尾正对桩,
     再用识别闭环慢慢倒进去 (默认 0.10 m/s), 直到车尾触点到达 contact 点.

流程:
  1) IDLE          原地识别, 连续稳定 trigger_n 帧后冻结 contact 点 odom 绝对位姿 + 中轴方向
  2) ALIGN_ROT     用 /odom 闭环原地旋转, 使车头 = 中轴垂线方向 (θ ± 90°)
  3) DRIVE_LAT     用 /odom 闭环直行, 走完横向偏差, 底盘中心落到中轴线上
  4) ALIGN_BACK    用 /odom 闭环原地转 90°, 使车尾正对充电桩 (车头 = 中轴方向 θ, 即背对桩)
  5) BACK_APPROACH 倒车: 车尾坐标系下用识别 contact 闭环 (方位角纠偏 + 距离), 慢速倒到 contact
  6) ALIGN_FINAL   停车后原地微调车尾朝向 -> DONE 发布 /dock_aligned=True

倒车阶段坐标约定 (车尾坐标系):
  车尾坐标系 = 车体坐标系绕 z 转 180°:  x_rear = -contact_x, y_rear = -contact_y
  方位角 beta = atan2(y_rear, x_rear)  (contact 相对"车尾朝向"的方位, 正=偏左)
  倒车时等价于一台以车尾为车头、以 u = -v 前进的独轮车:
      d_dot = -u*cos(beta),  beta_dot = u*sin(beta)/d - omega
  故控制律取 omega = +k*beta (k>0), 线性速度 cmd.linear.x = -u.

运行:
  ros2 run auto_dock_vision dock_align_360.py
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


class DockAlign360(Node):
    IDLE, ALIGN_ROT, DRIVE_LAT, ALIGN_BACK, BACK_APPROACH, ALIGN_FINAL, DONE = \
        0, 1, 2, 3, 4, 5, 6

    def __init__(self):
        super().__init__('dock_align_360')

        # ---- 话题 ----
        self.declare_parameter('dock_topic', 'dock_pose')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('aligned_topic', 'dock_aligned')

        # ---- 识别冻结 ----
        self.declare_parameter('trigger_n', 10)      # 连续稳定帧数 -> 冻结充电桩

        # ---- 控制 (旋转/横向直行, 同旧逻辑) ----
        self.declare_parameter('k_yaw', 1.2)
        self.declare_parameter('v_max', 0.15)
        self.declare_parameter('omega_max', 0.50)

        # ---- 容差 (旋转/直行) ----
        self.declare_parameter('align_tol_deg', 1.0)     # 旋转对准角度容差
        self.declare_parameter('dist_tol', 0.02)         # 直行距离容差

        # ---- 横向缩放/偏移 (同旧逻辑) ----
        self.declare_parameter('lat_scale', 0.76)        # 横向直行距离缩放
        self.declare_parameter('angle_offset', 0.0)      # ALIGN_ROT 目标角度偏移(度)
        self.declare_parameter('back_angle_offset', 0.0)  # ALIGN_BACK 目标角度偏移(度)

        # ---- 车尾对接 (倒车) ----
        self.declare_parameter('rear_offset', 0.40)      # base_link 原点到车尾充电触点的距离 m
        self.declare_parameter('stop_dist', 0.02)        # 车尾触点最终停在 contact 前的余量 m
        self.declare_parameter('back_v_max', 0.10)       # 倒车最大线速度 m/s (越慢越稳)
        self.declare_parameter('back_decel', 0.10)       # 倒车末端减速区间 m
        self.declare_parameter('back_k_yaw', 0.8)        # 倒车方位角纠偏增益
        self.declare_parameter('back_omega_max', 0.30)   # 倒车角速度上限
        self.declare_parameter('back_deadzone_deg', 2.0)  # 倒车纠偏死区
        self.declare_parameter('back_margin', 0.30)      # 倒车里程安全余量(相对规划值) m
        self.declare_parameter('back_dist_max', 3.0)     # 倒车里程硬上限 m (防识别异常撞桩)

        # ---- 最终对准 ----
        self.declare_parameter('final_tol_deg', 1.0)     # 最终车尾朝向容差
        self.declare_parameter('final_k_yaw', 0.6)       # 最终微调转向增益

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
        self.v_max = float(g('v_max'))
        self.omega_max = float(g('omega_max'))
        self.align_tol = math.radians(float(g('align_tol_deg')))
        self.dist_tol = float(g('dist_tol'))
        self.lat_scale = float(g('lat_scale'))
        self.angle_offset = math.radians(float(g('angle_offset')))
        self.back_angle_offset = math.radians(float(g('back_angle_offset')))
        self.rear_offset = float(g('rear_offset'))
        self.stop_dist = float(g('stop_dist'))
        self.back_v_max = float(g('back_v_max'))
        self.back_decel = max(1e-3, float(g('back_decel')))
        self.back_k_yaw = float(g('back_k_yaw'))
        self.back_omega_max = float(g('back_omega_max'))
        self.back_deadzone = math.radians(float(g('back_deadzone_deg')))
        self.back_margin = float(g('back_margin'))
        self.back_dist_max = float(g('back_dist_max'))
        self.final_tol = math.radians(float(g('final_tol_deg')))
        self.final_k_yaw = float(g('final_k_yaw'))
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
        self.P_dock = np.zeros(2)       # contact 点的 odom 位置
        self.theta_dock = 0.0           # 中轴方向 (由桩指向机器人)

        # 阶段目标
        self.rot_target = 0.0           # ALIGN_ROT 目标朝向 (中轴垂线)
        self.back_target = 0.0          # ALIGN_BACK 目标朝向 (中轴方向, 车尾朝桩)
        self.lat_dist = 0.0             # 横向直行距离
        self.lat_start_pos = np.zeros(2)
        self.back_start_pos = np.zeros(2)
        self.back_limit = self.back_dist_max   # 倒车里程上限(安全)
        self.final_certain_cnt = 0

        self.back_log_cnt = 0
        self.state_enter_time = self.get_clock().now()

        # 订阅 / 发布
        self.create_subscription(DockPose, self.dock_topic, self._dock_cb, 10)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.aligned_pub = self.create_publisher(Bool, self.aligned_topic, 10)
        self.create_timer(1.0 / self.ctrl_rate, self._on_tick)

        self.get_logger().info(
            'dock_align_360 就绪 (车尾对接): dock=%s odom=%s cmd=%s, '
            'rear_offset=%.2fm stop_dist=%.2fm 倒车速度<=%.2fm/s, 状态 IDLE'
            % (self.dock_topic, self.odom_topic, self.cmd_topic,
               self.rear_offset, self.stop_dist, self.back_v_max))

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
        elif self.state == self.ALIGN_BACK:
            cmd = self._stage_align_back()
        elif self.state == self.BACK_APPROACH:
            cmd = self._stage_back_approach()
        elif self.state == self.ALIGN_FINAL:
            cmd = self._stage_align_final()
        elif self.state == self.DONE:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)

    # ==================== 各阶段 ==================== #
    def _stage_idle(self):
        """原地识别, 连续稳定后冻结 contact 位姿 + 中轴方向, 计算阶段目标, 进 ALIGN_ROT."""
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        if not (self.valid_ok and self.valid_cnt >= self.trigger_n and self.odom_ok):
            return cmd

        self._refreeze()
        self._debug('[冻结] 横向偏差=%.3fm, 旋转目标=%.1f°, 车尾朝桩目标=%.1f°' %
                    (self.lat_dist, math.degrees(self.rot_target),
                     math.degrees(self.back_target)))
        self._go_state(self.ALIGN_ROT)
        return cmd

    def _stage_align_rot(self):
        """用 odom 原地旋转到中轴垂线方向 (为"侧身直行"做准备)."""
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
        """用 odom 闭环直线前进, 距离 = 横向偏差, 使底盘中心落到中轴线上."""
        cmd = Twist()
        moved = math.hypot(self.odom_pos[0] - self.lat_start_pos[0],
                           self.odom_pos[1] - self.lat_start_pos[1])
        remain = self.lat_dist - moved

        # 保持车头方向 (垂线方向) 不偏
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
            self._debug('[DRIVE_LAT] 已到中轴线(侧身对准完成), 进入 ALIGN_BACK(转车尾朝桩)')
            self._go_state(self.ALIGN_BACK)
        return cmd

    def _stage_align_back(self):
        """用 odom 原地转 90°, 使车尾正对充电桩 (车头 = 中轴方向, 背对桩)."""
        cmd = Twist()
        cmd.linear.x = 0.0
        err = self._wrap(self.back_target - self.odom_yaw)
        cmd.angular.z = self._clamp(self.k_yaw * err, self.omega_max)

        self._debug('[ALIGN_BACK] 车尾朝桩目标=%.1f° 当前=%.1f° 误差=%.1f°' %
                    (math.degrees(self.back_target), math.degrees(self.odom_yaw),
                     math.degrees(err)))

        if abs(err) < self.align_tol and abs(cmd.angular.z) < 0.02:
            self.back_start_pos = self.odom_pos.copy()
            self._debug('[ALIGN_BACK] 车尾已正对充电桩, 进入 BACK_APPROACH(倒车)')
            self._go_state(self.BACK_APPROACH)
        return cmd

    def _stage_back_approach(self):
        """倒车入桩: 车尾坐标系下用识别 contact 闭环, 慢速倒到 contact 点."""
        cmd = Twist()

        # 识别丢失: 原地停等恢复
        if not self.valid_ok or self.valid_pose is None:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return cmd

        d, beta = self._rear_err()
        if d is None:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return cmd

        # 保护: contact 不在车尾侧 (车尾朝向偏离超过 90°) -> 不倒, 只原地纠偏
        if math.cos(beta) <= 0.0:
            self.get_logger().warn(
                '[BACK] contact 不在车尾方向(%.1f°), 只原地纠偏不倒车' % math.degrees(beta))
            cmd.linear.x = 0.0
            cmd.angular.z = self._clamp(self.back_k_yaw * beta, self.back_omega_max)
            return cmd

        # 朝向: 车尾坐标系下的方位角纠偏 (低增益 + 死区)
        if abs(beta) <= self.back_deadzone:
            cmd.angular.z = 0.0
        else:
            over = beta - math.copysign(self.back_deadzone, beta)
            cmd.angular.z = self._clamp(self.back_k_yaw * over, self.back_omega_max)

        # 距离: 车尾触点要到达 contact 点 -> 原点距 contact = rear_offset + stop_dist
        remain = d - (self.rear_offset + self.stop_dist)
        if remain >= self.back_decel:
            u = self.back_v_max
        elif remain > 0:
            u = self.back_v_max * remain / self.back_decel
        else:
            u = 0.0
        u = max(0.0, min(u, self.back_v_max))

        # 里程安全上限 (识别异常时防撞桩)
        moved = math.hypot(self.odom_pos[0] - self.back_start_pos[0],
                           self.odom_pos[1] - self.back_start_pos[1])
        if moved >= self.back_limit:
            self.get_logger().warn('[BACK] 倒车里程已达上限 %.2fm, 停止倒车' % self.back_limit)
            u = 0.0

        cmd.linear.x = -u          # 后退: 车体 -x 方向

        self.back_log_cnt += 1
        if self.back_log_cnt % 5 == 1:
            self._debug('[BACK] contact距原点=%.3fm 剩余=%.3fm 尾向偏差=%.1f° v=%.3f' %
                        (d, remain, math.degrees(beta), cmd.linear.x))

        if remain <= self.dist_tol and abs(beta) <= self.back_deadzone:
            self._debug('[BACK] 已倒到 contact (余量%.0fcm), 进入 ALIGN_FINAL(微调)' %
                        (self.stop_dist * 100))
            self._go_state(self.ALIGN_FINAL)
        return cmd

    def _stage_align_final(self):
        """停车后原地微调车尾朝向, 对准 contact."""
        cmd = Twist()
        cmd.linear.x = 0.0

        if not self.valid_ok or self.valid_pose is None:
            cmd.angular.z = 0.0
            return cmd

        d, beta = self._rear_err()
        if d is None:
            cmd.angular.z = 0.0
            return cmd

        cmd.angular.z = self._clamp(self.final_k_yaw * beta, self.back_omega_max)

        self._debug('[ALIGN_FINAL] contact距原点=%.3fm 尾向偏差=%.1f° omega=%.3f' %
                    (d, math.degrees(beta), cmd.angular.z))

        if abs(beta) <= self.final_tol and abs(cmd.angular.z) < 0.02:
            self.final_certain_cnt += 1
        else:
            self.final_certain_cnt = 0

        if self.final_certain_cnt >= 3:
            self._debug('[ALIGN_FINAL] 车尾已对准充电桩, 完成')
            self._go_state(self.DONE)
        return cmd

    # ==================== 工具 ==================== #
    def _rear_err(self):
        """车尾坐标系下的 contact 距离与方位角.

        返回 (d, beta):
          d    : base_link 原点到 contact 点的距离 (m)
          beta : contact 相对"车尾朝向"的方位角 (rad, 正 = 偏左), 范围 [-pi, pi]
        车尾坐标系 = 车体坐标系绕 z 转 180°: x_rear = -contact_x, y_rear = -contact_y.
        """
        if self.valid_pose is None:
            return None, None
        cx = self.valid_pose['contact_x']
        cy = self.valid_pose['contact_y']
        x_rear = -cx
        y_rear = -cy
        return math.hypot(x_rear, y_rear), math.atan2(y_rear, x_rear)

    def _refreeze(self):
        """用当前识别结果冻结 contact 位姿, 并计算横向/旋转/倒车阶段目标."""
        p = self.valid_pose
        # contact 相对车位置 (车系) -- 用 contact_x/y, 不用 apex_dist (那是到槽心的距离)
        rel = np.array([p['contact_x'], p['contact_y']])
        # 中轴方向 (由桩指向机器人) 的 odom 绝对角度
        theta_robot_rel = math.atan2(p['axis_y'], p['axis_x'])
        self.theta_dock = self._wrap(self.odom_yaw + theta_robot_rel)
        # contact 点的 odom 绝对位置
        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        R = np.array([[c, -s], [s, c]])
        self.P_dock = R @ rel + self.odom_pos

        # 横向偏差 (有符号): 车 -> contact 在垂线方向上的投影
        n_dock = np.array([math.cos(self.theta_dock), math.sin(self.theta_dock)])
        v = self.P_dock - self.odom_pos
        n_perp = np.array([-n_dock[1], n_dock[0]])
        self.lat_dist = float(np.dot(v, n_perp))

        # ALIGN_ROT 目标: 中轴垂线方向 (沿此方向直行可消除横向偏差)
        if self.lat_dist >= 0:
            self.rot_target = self._wrap(self.theta_dock + math.pi / 2.0)
        else:
            self.rot_target = self._wrap(self.theta_dock - math.pi / 2.0)
        self.rot_target = self._wrap(self.rot_target + self.angle_offset)
        self.lat_dist = abs(self.lat_dist) * self.lat_scale

        # ALIGN_BACK 目标: 车头 = 中轴方向 (背对桩) -> 车尾正对桩
        self.back_target = self._wrap(self.theta_dock + self.back_angle_offset)

        # 倒车里程安全上限: 规划倒车距离 + 余量, 再用硬上限兜底
        along = float(np.dot(v, n_dock))          # 车 -> contact 在中轴上的投影(负值)
        plan_back = max(0.0, -along - self.rear_offset - self.stop_dist)
        self.back_limit = min(self.back_dist_max, plan_back + self.back_margin)

        self._debug('[冻结] contact(odom)=(%.3f,%.3f) 中轴=%.1f° 规划倒车=%.3fm 上限=%.3fm'
                    % (self.P_dock[0], self.P_dock[1], math.degrees(self.theta_dock),
                       plan_back, self.back_limit))

    @staticmethod
    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    @staticmethod
    def _clamp(v, lim):
        return max(-lim, min(lim, v))

    def _go_state(self, s):
        self.state = s
        self.state_enter_time = self.get_clock().now()
        if s == self.BACK_APPROACH:
            self.back_start_pos = self.odom_pos.copy()
            self.back_log_cnt = 0
        if s == self.ALIGN_FINAL:
            self.final_certain_cnt = 0
        if self.debug_log:
            names = {self.IDLE: 'IDLE', self.ALIGN_ROT: 'ALIGN_ROT',
                     self.DRIVE_LAT: 'DRIVE_LAT', self.ALIGN_BACK: 'ALIGN_BACK',
                     self.BACK_APPROACH: 'BACK_APPROACH',
                     self.ALIGN_FINAL: 'ALIGN_FINAL', self.DONE: 'DONE'}
            self.get_logger().info('== 状态切换 -> %s ==' % names.get(s, s))
        if s == self.DONE:
            msg = Bool()
            msg.data = True
            self.aligned_pub.publish(msg)
            self.get_logger().info('车尾对接完成, 已发布 /%s=True' % self.aligned_topic)

    def _debug(self, *args):
        if self.debug_log:
            self.get_logger().info(' '.join(str(a) for a in args))


def main(args=None):
    rclpy.init(args=args)
    node = DockAlign360()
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
