#!/usr/bin/env python3
"""
corridor_follower.py  (过窄道测试节点 —— 仅入口对中版)
-----------------------------------------------------------
订阅 corridor_viz 额外发布的 /corridor_center (CorridorCenter),
直接用里面的 e(横偏) 与 phi(航偏) 做"入口对中":

  当机器人到达入口跟前(两侧墙可见且 margin < enter_close)且尚未对齐时,
  启动一次入口对中动作(原地转 -> 横移 -> 转回走廊方向), 全程 odom 闭环。

  **本节点只负责"对到中线上", 不负责进入/前进。**
  对齐到位(误差满足 enter_*_thresh / wall_balance_thresh)后,
  发布最终 (e, phi, dist_l, dist_r) 与中线的差距值, 然后自动退出程序。
  前进由外部单独的控制逻辑触发。

一旦中心线无效(超 lost_timeout), 立即停车, 避免盲走撞墙。

运行(需先 ros2 run corridor_follow_action_server corridor_viz.py):
    ros2 run corridor_follow_action_server corridor_follower.py
"""
import math
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from corridor_follow_action_server.msg import CorridorCenter


class CorridorFollower(Node):
    def __init__(self):
        super().__init__('corridor_follower')

        # ---- 参数 ----
        self.declare_parameter('center_topic', 'corridor_center')  # corridor_viz 发布的结构化中心线
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('control_rate', 20.0)          # 控制频率 Hz
        self.declare_parameter('max_omega', 0.6)              # 角速度限幅 rad/s
        self.declare_parameter('lost_timeout', 0.4)          # 中心线无效超时 s -> 停车
        # 入口对中参数: 到了入口跟前仍未对齐, 一次性规划并执行对中动作
        self.declare_parameter('enter_phi_thresh', 0.05)      # 入口前允许的最大航偏 rad (~2.9°)
        self.declare_parameter('enter_e_thresh', 0.001)        # 入口前允许的最大横偏 m
        self.declare_parameter('wall_balance_thresh', 0.02)   # 左右墙距差阈值, 超过说明明显没在中线
        self.declare_parameter('enter_range', 0.8)            # 距最近墙 < 此值视为"在入口/窄道中", 启动对齐门
        self.declare_parameter('enter_close', 0.30)           # 距最近墙 < 此值且仍未对齐, 才启动入口对中
        self.declare_parameter('centering_yaw_tol', 0.05)     # 对中过程中航向到位容差 rad
        self.declare_parameter('centering_pos_tol', 0.009)      # 对中过程中位置到位容差 m (按地图分辨率 0.03 取 1/3 左右)
        self.declare_parameter('center_drive_v', 0.05)        # 横移到中线时的闭环速度上限 m/s (降速提精度)
        # 闭环增益(全靠 odom, 不依赖实时检测)
        self.declare_parameter('center_yaw_k', 1.2)           # 转动闭环增益 (omega = k * yaw_err)
        self.declare_parameter('center_pos_k', 0.9)           # 位置闭环增益 (v = k * 到目标剩余距离)
        self.declare_parameter('center_drive_gain', 0.75)      # 横移距离安全系数(<1 防过头)
        # 到位后停顿复测: 每次动作到位停 settle_time 秒让检测稳定, 打印误差,
        # 仍超阈值则基于最新检测重新规划该阶段目标, 最多重规划 recheck_retry 次
        self.declare_parameter('settle_time', 2.0)            # 到位后停顿复测时长 s
        self.declare_parameter('recheck_retry', 5)            # 单次阶段最多重规划次数

        p = lambda n: self.get_parameter(n).value
        self.center_topic = p('center_topic')
        self.cmd_topic = p('cmd_topic')
        self.control_rate = float(p('control_rate'))
        self.max_omega = float(p('max_omega'))
        self.lost_timeout = float(p('lost_timeout'))
        self.enter_phi_thresh = float(p('enter_phi_thresh'))
        self.enter_e_thresh = float(p('enter_e_thresh'))
        self.wall_balance_thresh = float(p('wall_balance_thresh'))
        self.enter_range = float(p('enter_range'))
        self.enter_close = float(p('enter_close'))
        self.centering_yaw_tol = float(p('centering_yaw_tol'))
        self.centering_pos_tol = float(p('centering_pos_tol'))
        self.center_drive_v = float(p('center_drive_v'))
        self.center_yaw_k = float(p('center_yaw_k'))
        self.center_pos_k = float(p('center_pos_k'))
        self.center_drive_gain = float(p('center_drive_gain'))
        self.settle_time = float(p('settle_time'))
        self.recheck_retry = int(p('recheck_retry'))

        self.get_logger().info(
            'corridor_follower(仅对中) 就绪: 对齐后发布差距并退出')

        # ---- 接口 ----
        self.center_sub = self.create_subscription(
            CorridorCenter, self.center_topic, self._center_cb, 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)

        # ---- 状态 ----
        self.e = 0.0          # 横偏(机器人相对中心线), m
        self.phi = 0.0        # 航偏(走廊方向在机器人系下的角度), rad
        self.dist_l = -1.0    # 左墙距离 m
        self.dist_r = -1.0    # 右墙距离 m
        self.margin = -1.0    # 最近墙余量 m
        self.has_center = False
        self.last_center_time = None

        self.odom = None      # (x, y, yaw) in odom frame

        # 状态机: 仅入口对中阶段
        # FOLLOW(等待入口对齐触发) / CENTER_ALIGN / CENTER_DRIVE /
        # CENTER_ROTATE_BACK / CENTER_SETTLE
        self.state = 'FOLLOW'
        self.maneuver = None  # 入口对中一次性目标
        # 对中一旦启动就"锁死", 期间检测端(转身后)必然丢失中心线,
        # 顶面"无效即停车"逻辑对此放行, 全程只靠 odom 闭环走完。
        self.centering_active = False
        # 对齐成功后退出标志
        self.aligned_and_exit = False

        self.create_timer(1.0 / self.control_rate, self._control_tick)

    # ------------------------------------------------------------------ #
    def _center_cb(self, msg: CorridorCenter):
        """直接读取结构化中心线, 提取 (e, phi)。"""
        # 只要收到任何消息就更新时间戳(便于区分"完全没消息"与"收到但无效")
        self.last_center_time = self.get_clock().now()
        self.has_center = bool(msg.valid)
        if not msg.valid:
            return
        self.e = float(msg.e)
        self.phi = float(msg.phi)
        self.dist_l = float(msg.dist_l)
        self.dist_r = float(msg.dist_r)
        self.margin = float(msg.margin)

    def _odom_cb(self, msg: Odometry):
        """保存 odom 位姿, 用于入口对中闭环。"""
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x,
                     msg.pose.pose.position.y,
                     yaw)

    # ------------------------------------------------------------------ #
    def _control_tick(self):
        twist = Twist()

        # 中心线超时/无效 -> 停车
        if self.last_center_time is None:
            # 从头到尾没收到过任何消息: 多半是没同时跑 / ROS_DOMAIN_ID 不一致 / 话题名不对
            self.cmd_pub.publish(twist)
            self.get_logger().info(
                '[状态] 未收到任何 %s 消息 (检查: 两端是否同时运行 / ROS_DOMAIN_ID / 话题名)'
                % self.center_topic)
            return
        if not self.has_center and not self.centering_active:
            # 收到消息但 valid=false: 检测端没识别到走廊
            # (对中期间 centering_active=True, 转身后检测必然丢失, 此处放行)
            self.cmd_pub.publish(twist)
            self.get_logger().info('[状态] 中心线无效 (valid=false, 检测端未识别到走廊), 停车')
            return
        dt = (self.get_clock().now() - self.last_center_time).nanoseconds / 1e9
        if dt > self.lost_timeout and not self.centering_active:
            self.cmd_pub.publish(twist)
            self.get_logger().info('[状态] 中心线超时, 停车')
            return

        # 入口对中触发: 到了入口跟前(距墙很近)仍未对齐, 启动一次性对中动作
        # (检测到入口的"这一帧"就完成全部几何计算, 之后完全不依赖实时检测)
        both_walls = self.dist_l > 0.0 and self.dist_r > 0.0
        at_gate = both_walls and 0.0 < self.margin < self.enter_range
        wall_balanced = abs(self.dist_l - self.dist_r) < self.wall_balance_thresh
        aligned = (abs(self.e) < self.enter_e_thresh) and \
                  (abs(self.phi) < self.enter_phi_thresh) and \
                  wall_balanced
        at_entrance = at_gate and (self.margin < self.enter_close)

        if self.state == 'FOLLOW':
            if at_entrance and not aligned:
                if self.odom is not None:
                    self.centering_active = True   # 锁死, 后续不再因检测丢失停车
                    self._start_centering()
                    self._execute_centering(twist)
                    tag = self.state
                else:
                    self.get_logger().warning('[对中] 已触发对中但无 /odom, 停车等待 odom')
                    tag = 'WAIT_ODOM'
            else:
                # 仅对中模式: 不做任何前进 / 跟随运动, 停车等待触发
                self.cmd_pub.publish(twist)
                tag = 'FOLLOW'
                return
        else:
            self._execute_centering(twist)
            tag = self.state

        self.cmd_pub.publish(twist)
        self.get_logger().info(
            '[%s] e=%.3f m  phi=%.1f deg  dL=%.2f dR=%.2f margin=%.2f -> v=%.2f omega=%.2f'
            % (tag, self.e, math.degrees(self.phi),
               self.dist_l, self.dist_r, self.margin,
               twist.linear.x, twist.angular.z))

    # ------------------------------------------------------------------ #
    def _normalize_angle(self, a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _yaw_error(self, target, current):
        return self._normalize_angle(target - current)

    def _start_centering(self):
        """根据当前机器人在 odom 中的位姿和中心线(e, phi), 一次性计算入口对中的
        三个目标: 指向中线的航向、中心线位置、走廊航向。"""
        x0, y0, yaw0 = self.odom
        phi = self.phi
        e = self.e
        s = 1.0 if e >= 0.0 else -1.0

        # 指向中线的方向 = 走廊方向 phi 再向中心线一侧转 90°
        # e>0 说明机器人在 perp 方向, 需沿 perp 方向走 |e| 到中线
        yaw_align = self._normalize_angle(yaw0 + phi + s * math.pi / 2.0)
        # 走廊方向在 odom 下的航向
        yaw_corridor = self._normalize_angle(yaw0 + phi)
        # 沿 yaw_align 走 |e| 到达中心线(乘安全系数, 先少走防过头, 之后闭环补)
        dist = abs(e) * self.center_drive_gain

        if dist < self.centering_pos_tol:
            # 横偏已很小, 跳过横移, 直接对齐走廊方向后进入口
            self.maneuver = {
                'start': (x0, y0, yaw0),
                'yaw_align': yaw_corridor,
                'yaw_corridor': yaw_corridor,
                'target_pos': (x0, y0),
                'enter_start': None,
            }
            self.state = 'CENTER_ROTATE_BACK'
            self.get_logger().info(
                '[对中] e 已很小(%.3f), 跳过横移, 直接对齐走廊方向后完成对中' % e)
            return

        target_x = x0 + dist * math.cos(yaw_align)
        target_y = y0 + dist * math.sin(yaw_align)

        self.maneuver = {
            'start': (x0, y0, yaw0),
            'yaw_align': yaw_align,
            'yaw_corridor': yaw_corridor,
            'target_pos': (target_x, target_y),
            'enter_start': None,
        }
        self.state = 'CENTER_ALIGN'
        self.get_logger().info(
            '[对中] 规划: e=%.3f phi=%.1f yaw0=%.1f -> align=%.1f corridor=%.1f dist=%.3f'
            % (e, math.degrees(phi), math.degrees(yaw0),
               math.degrees(yaw_align), math.degrees(yaw_corridor), dist))

    def _execute_centering(self, twist):
        """执行入口对中的四个阶段(全程 odom 闭环, 不依赖实时检测)。
        旋转阶段: 闭环到目标航向 yaw_* (omega = center_yaw_k * yaw_err)。
        横移阶段: 闭环到目标点 target_pos (实时算剩余距离与方向, v = center_pos_k * 剩余距离)。
        每一阶段到位后进入 CENTER_SETTLE: 停 settle_time 秒让检测稳定、打印误差,
        若满足对齐阈值则完成对中并发布差距值后退出; 否则基于最新检测重规划该阶段目标再调。
        即使转身后检测端丢失中心线, 也能靠 odom 精确走完。
        """
        if self.odom is None:
            self.get_logger().warning('[对中] odom 丢失, 中断对中, 停车')
            self.state = 'FOLLOW'
            self.maneuver = None
            self.centering_active = False
            return

        x, y, yaw = self.odom
        m = self.maneuver

        if self.state == 'CENTER_SETTLE':
            # 停车等待, 期间若检测到中心线则持续打印误差
            dt = (self.get_clock().now() - m['settle_t0']).nanoseconds / 1e9
            if self.has_center:
                self.get_logger().info(
                    '[复测] 停稳中: e=%.3f phi=%.1f dL=%.2f dR=%.2f'
                    % (self.e, math.degrees(self.phi), self.dist_l, self.dist_r))
            if dt >= self.settle_time:
                self._settle_decide()
            else:
                twist.linear.x = 0.0
                twist.angular.z = 0.0
            return

        if self.state == 'CENTER_ALIGN':
            err = self._yaw_error(m['yaw_align'], yaw)
            if abs(err) < self.centering_yaw_tol:
                self._enter_settle('CENTER_DRIVE')
            else:
                twist.linear.x = 0.0
                twist.angular.z = max(-self.max_omega,
                                      min(self.max_omega, self.center_yaw_k * err))

        elif self.state == 'CENTER_DRIVE':
            tx, ty = m['target_pos']
            dx = tx - x
            dy = ty - y
            remain = math.hypot(dx, dy)
            # 实时方向闭环: 期望航向 = 指向目标点的方向
            desired = math.atan2(dy, dx)
            heading_err = self._yaw_error(desired, yaw)
            if remain < self.centering_pos_tol:
                self._enter_settle('CENTER_ROTATE_BACK')
            else:
                v = min(self.center_drive_v, self.center_pos_k * remain)
                twist.linear.x = v
                twist.angular.z = max(-self.max_omega,
                                      min(self.max_omega, self.center_yaw_k * heading_err))

        elif self.state == 'CENTER_ROTATE_BACK':
            err = self._yaw_error(m['yaw_corridor'], yaw)
            if abs(err) < self.centering_yaw_tol:
                m['enter_start'] = (x, y)
                self._enter_settle('ALIGN_DONE')
            else:
                twist.linear.x = 0.0
                twist.angular.z = max(-self.max_omega,
                                      min(self.max_omega, self.center_yaw_k * err))

        elif self.state == 'ALIGN_DONE':
            # 对齐完成: 这里已不再做前进, 直接判定并退出
            self._finish_align(twist)

    def _enter_settle(self, next_state):
        """进入停顿复测状态, 记录下一阶段与重试计数。"""
        m = self.maneuver
        m['settle_next'] = next_state
        m['settle_t0'] = self.get_clock().now()
        m.setdefault('retry', 0)
        self.state = 'CENTER_SETTLE'
        self.get_logger().info('[对中] 阶段到位, 停 %.1fs 复测 (next=%s)'
                               % (self.settle_time, next_state))

    def _settle_decide(self):
        """停顿结束: 根据最新检测决定是否完成对中或重调。"""
        m = self.maneuver
        next_state = m['settle_next']
        phase = {
            'CENTER_DRIVE': '横移对齐',
            'CENTER_ROTATE_BACK': '转回走廊',
            'ALIGN_DONE': '对齐完成',
        }.get(next_state, next_state)

        # 复测判定: 检测恢复且误差超阈值才重调; 否则信任 odom 已到位
        if self.has_center:
            aligned_ok = (abs(self.e) < self.enter_e_thresh) and \
                         (abs(self.phi) < self.enter_phi_thresh) and \
                         (abs(self.dist_l - self.dist_r) < self.wall_balance_thresh)
        else:
            aligned_ok = True  # 检测未恢复(转身后预期内), 信任 odom 闭环结果

        if aligned_ok:
            if next_state == 'ALIGN_DONE':
                self._finish_align(Twist())
                return
            self.state = next_state
            self.get_logger().info('[复测] %s 误差满足, 进入 %s' % (phase, next_state))
            return

        # 误差仍大: 重规划该阶段目标, 再次执行(受重试上限约束)
        if m['retry'] >= self.recheck_retry:
            self.get_logger().warning(
                '[复测] %s 重试 %d 次仍超阈值, 强制 %s'
                % (phase, m['retry'], next_state))
            if next_state == 'ALIGN_DONE':
                self._finish_align(Twist())
                return
            self.state = next_state
            return

        m['retry'] += 1
        self._replan_phase(next_state)
        self.get_logger().info(
            '[复测] %s 误差仍大(e=%.3f phi=%.1f), 第%d次重规划并再调'
            % (phase, self.e, math.degrees(self.phi), m['retry']))

    def _finish_align(self, twist):
        """对齐完成: 停车、发布差距值, 然后退出程序。"""
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_pub.publish(twist)
        self.aligned_and_exit = True
        self.get_logger().info(
            '[完成] 已对齐到中心线, 与中线差距: '
            'e=%.4f m  phi=%.2f deg  dL=%.3f m  dR=%.3f m  '
            '|dL-dR|=%.3f m' % (
                self.e, math.degrees(self.phi),
                self.dist_l, self.dist_r,
                abs(self.dist_l - self.dist_r)))
        self.get_logger().info('[完成] 退出 corridor_follower(仅对中) 节点, 前进由外部控制触发')
        # 仅设置退出标志, 由 main 中的 spin 循环安全退出(不在回调里直接 shutdown)

    def _replan_phase(self, next_state):
        """基于当前 odom 与最新检测, 重算即将执行的阶段目标。"""
        x0, y0, yaw0 = self.odom
        m = self.maneuver
        if next_state == 'CENTER_DRIVE':
            # 横移阶段: 用最新 e 重算中心线目标点
            e = self.e if self.has_center else 0.0
            phi = self.phi if self.has_center else 0.0
            s = 1.0 if e >= 0.0 else -1.0
            yaw_align = self._normalize_angle(yaw0 + phi + s * math.pi / 2.0)
            m['yaw_align'] = yaw_align
            dist = max(self.centering_pos_tol, abs(e) * self.center_drive_gain)
            m['target_pos'] = (x0 + dist * math.cos(yaw_align),
                               y0 + dist * math.sin(yaw_align))
            self.state = 'CENTER_ALIGN'   # 先重新对齐方向再横移
        elif next_state == 'CENTER_ROTATE_BACK':
            # 转回走廊: 用最新 phi 重算走廊航向
            phi = self.phi if self.has_center else 0.0
            m['yaw_corridor'] = self._normalize_angle(yaw0 + phi)
            self.state = 'CENTER_ROTATE_BACK'
        elif next_state == 'ALIGN_DONE':
            self.state = 'ALIGN_DONE'


def main(args=None):
    rclpy.init(args=args)
    node = CorridorFollower()
    try:
        # 用 spin_once 轮询, 检测对齐完成标志后安全退出
        while rclpy.ok() and not node.aligned_and_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出时停车
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
