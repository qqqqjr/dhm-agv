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

走完自动结束(无需 Ctrl+C), 满足任一条件即停车并退出:
  * 行驶距离达到 finish_distance (>0 启用)
  * 已正常跟随后走廊消失(中心线持续无效)超过 finish_lost_time  -> 判定已走出窄道
  * 运行时间超过 max_run_time (>0 启用, 兜底)

运行(需先 ros2 run corridor_follow_server corridor_viz.py):
    ros2 run corridor_follow_server corridor_track.py
    # 自定义: 走 3.5 m 后自动结束
    ros2 run corridor_follow_server corridor_track.py --ros-args -p finish_distance:=3.5
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from corridor_follow_server.msg import CorridorCenter


class CorridorTrack(Node):
    def __init__(self):
        super().__init__('corridor_track')

        # ---- 参数 ----
        self.declare_parameter('center_topic', 'corridor_center')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('v_forward', 0.10)          # 前进速度 m/s                                      原0.2
        self.declare_parameter('max_omega', 0.2)           # 角速度限幅 rad/s                                  原0.3
        self.declare_parameter('limit_phi', 0.12)          # 允许的最大航偏 rad (~6.9°), 超过视为大角度, 停车
        self.declare_parameter('limit_e', 0.18)            # 允许的最大横偏 m, 超过视为偏离过大, 停车
        self.declare_parameter('lost_timeout', 0.4)        # 中心线无效超时 s -> 停车
        # 微调闭环增益
        self.declare_parameter('k_phi', 1.2)               # 航偏修正增益 (omega = k_phi * phi)
        self.declare_parameter('k_e', 0.6)                 # 横偏修正增益 (omega += k_e * e)

        # ---- 走完自动结束 ----
        self.declare_parameter('odom_topic', '/odom')      # 里程计话题(用于累计行驶距离)
        self.declare_parameter('finish_distance', 0.0)     # 行驶距离达到此值(m)即结束, 0=不启用
        self.declare_parameter('finish_lost_time', 3.0)    # 跟随后中心线持续失效超过此值(s)判定走出窄道, 0=不启用
        self.declare_parameter('lost_exit_min_dist', 1)  # 至少行驶这么远(m)才允许用"走廊消失"判定结束            原0.5   
        self.declare_parameter('max_run_time', 0.0)        # 最长运行时间(s)兜底, 0=不启用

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
        self.odom_topic = p('odom_topic')
        self.finish_distance = float(p('finish_distance'))
        self.finish_lost_time = float(p('finish_lost_time'))
        self.lost_exit_min_dist = float(p('lost_exit_min_dist'))
        self.max_run_time = float(p('max_run_time'))

        self.get_logger().info(
            'corridor_track(微调跟随) 就绪: 仅微调, 大角度/丢失即停车')
        self.get_logger().info(
            '走完自动结束: finish_distance=%.2f m | finish_lost_time=%.1f s '
            '(至少行驶 %.2f m 后生效) | max_run_time=%.1f s'
            % (self.finish_distance, self.finish_lost_time,
               self.lost_exit_min_dist, self.max_run_time))

        # ---- 接口 ----
        self.center_sub = self.create_subscription(
            CorridorCenter, self.center_topic, self._center_cb, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)

        # ---- 状态 ----
        self.e = 0.0
        self.phi = 0.0
        self.dist_l = -1.0
        self.dist_r = -1.0
        self.margin = -1.0
        self.has_center = False
        self.last_center_time = None

        # ---- 结束判定状态 ----
        self.odom = None              # 最近里程计位姿 (x, y)
        self.travelled = 0.0          # 累计行驶距离 m
        self.had_valid = False        # 是否曾经正常跟随过(用于区分"还没进窄道"和"已走出窄道")
        self.lost_since = None        # 中心线开始失效的时刻
        self.start_time = self.get_clock().now()
        self.finished = False         # 走完标志, 由 main 的 spin 循环检测后退出
        self.finish_reason = ''
        self._odom_warned = False

        self.create_timer(1.0 / self.control_rate, self._control_tick)

    def _odom_cb(self, msg: Odometry):
        """累计行驶距离(用于"走完多长就结束"判定)。"""
        pos = msg.pose.pose.position
        x, y = float(pos.x), float(pos.y)
        if self.odom is None:
            self.odom = (x, y)
            return
        px, py = self.odom
        self.travelled += math.hypot(x - px, y - py)
        self.odom = (x, y)

    def _center_ok(self, now):
        """中心线当前是否可用, 返回 (ok, reason)。"""
        if self.last_center_time is None:
            return False, 'no_msg'
        if not self.has_center:
            return False, 'invalid'
        dt = (now - self.last_center_time).nanoseconds / 1e9
        if dt > self.lost_timeout:
            return False, 'timeout'
        return True, ''

    def _check_finish(self, now):
        """判定是否已走完窄道; 走完则停车并置 finished 标志。返回 True 表示本 tick 结束。"""
        # 1) 行驶距离达标 (最直观: 已知窄道长度)
        if self.finish_distance > 0.0 and self.travelled >= self.finish_distance:
            self._finish('已行驶 %.2f m, 达到设定的窄道长度 %.2f m'
                         % (self.travelled, self.finish_distance))
            return True

        # 2) 运行时间兜底
        if self.max_run_time > 0.0:
            run_t = (now - self.start_time).nanoseconds / 1e9
            if run_t >= self.max_run_time:
                self._finish('运行达到最大时长 %.1f s' % run_t)
                return True

        # 3) 正常跟随过且确实在走, 之后走廊持续消失 -> 判定已走出窄道
        if self.finish_lost_time > 0.0 and self.had_valid:
            if self.odom is None and not self._odom_warned:
                self._odom_warned = True
                self.get_logger().warn(
                    '[结束判定] 无 %s 数据, 无法按距离屏蔽误判, 仅靠消失时长判定'
                    % self.odom_topic)
            moved_enough = (self.odom is None) or \
                (self.travelled >= self.lost_exit_min_dist)
            if moved_enough:
                ok, _ = self._center_ok(now)
                if not ok:
                    if self.lost_since is None:
                        self.lost_since = now
                    lost_t = (now - self.lost_since).nanoseconds / 1e9
                    if lost_t >= self.finish_lost_time:
                        self._finish(
                            '中心线已消失 %.1f s (阈值 %.1f s), 判定已走出窄道'
                            % (lost_t, self.finish_lost_time))
                        return True
                else:
                    self.lost_since = None
        return False

    def _finish(self, reason):
        """停车并把 finished 置位, 由 main 的 spin 循环安全退出(不在回调里 shutdown)。"""
        twist = Twist()
        for _ in range(3):
            self.cmd_pub.publish(twist)
        self.finish_reason = reason
        self.finished = True
        self.get_logger().info(
            '[完成] %s (共行驶 %.2f m) -> 停车并退出 corridor_track'
            % (reason, self.travelled))

    def _center_cb(self, msg: CorridorCenter):
        self.last_center_time = self.get_clock().now()
        self.has_center = bool(msg.valid)
        if not msg.valid:
            return
        self.had_valid = True
        self.e = float(msg.e)
        self.phi = float(msg.phi)
        self.dist_l = float(msg.dist_l)
        self.dist_r = float(msg.dist_r)
        self.margin = float(msg.margin)

    def _control_tick(self):
        if self.finished:
            return
        twist = Twist()
        now = self.get_clock().now()

        # 0) 走完判定: 满足即停车并结束节点(无需 Ctrl+C)
        if self._check_finish(now):
            return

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
        dt = (now - self.last_center_time).nanoseconds / 1e9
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
            '[微调] e=%.3f m  phi=%.1f deg  -> v=%.2f omega=%.2f  (已行驶 %.2f m)'
            % (self.e, math.degrees(self.phi), twist.linear.x, twist.angular.z,
               self.travelled))


def main(args=None):
    rclpy.init(args=args)
    node = CorridorTrack()
    try:
        # 用 spin_once 轮询, 检测到"走完"标志后自动安全退出 (与 corridor_follower 一致)
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
