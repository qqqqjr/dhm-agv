#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
XYPoseServer
============
位置矫正服务节点。服务 /align_xy (xy_pose_server/srv/AlignPose)
请求传入目标点 (target_x, target_y, 单位 m, 在 map 系),
读取 TF/AMCL 当前位姿, 用闭环控制驱动差速机器人准确到达该点。

控制策略（非全向/差速）:
  1) 先原地转向, 对准“机器人->目标点”的方位 (角速度限幅 0.04~0.3 rad/s)
  2) 朝向对准后直行到点 (线速度 = kv*距离, 限幅 0.0~0.2 m/s, 越近越慢防过冲)
  3) 到位后停车, 等定位稳定再复检, 防 AMCL 抖动误判

角速度 0.04~0.3 rad/s, 线速度 0.0~0.2 m/s (轮毂电机低速特性)。
用于导航初定位后, 对关键路口点做高精度位置精修; 最终朝向交给 yaw_align 单独处理。

用法：
  ros2 run xy_pose_server xy_pose_server

调用示例：
  ros2 service call /align_xy xy_pose_server/srv/AlignPose "{target_x: 1.0, target_y: 0.5}"
"""

import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from tf2_ros import TransformException, Buffer, TransformListener

from xy_pose_server.srv import AlignPose


def yaw_from_quaternion(qx, qy, qz, qw) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class XYPoseServerNode(Node):
    def __init__(self):
        super().__init__('xy_pose_server')

        # ── 参数 ──
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'rot_center_link')
        self.declare_parameter('pos_tolerance', 0.01)        # m 到点容差
        self.declare_parameter('lin_speed_max', 0.2)         # m/s 最大线速度
        self.declare_parameter('ang_speed_max', 0.3)         # rad/s 最大角速度
        self.declare_parameter('ang_speed_min', 0.04)        # rad/s 最小角速度(轮毂电机)
        self.declare_parameter('turn_gate', 0.26)            # rad ≈15° 超过先原地转
        self.declare_parameter('align_timeout', 60.0)        # s
        self.declare_parameter('tf_timeout', 0.2)            # s
        self.declare_parameter('use_tf', True)               # 优先用 TF 取位姿
        self.declare_parameter('cmd_rate', 20.0)             # Hz 发布 cmd_vel
        self.declare_parameter('kv', 0.3)                    # 距离->线速度 比例
        self.declare_parameter('kp_turn', 1.0)               # 角度误差->角速度(转向)
        self.declare_parameter('kw', 0.5)                    # 直行航向纠偏 比例

        self.cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.amcl_topic = self.get_parameter('amcl_pose_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.pos_tol = float(self.get_parameter('pos_tolerance').value)
        self.lin_max = float(self.get_parameter('lin_speed_max').value)
        self.ang_max = float(self.get_parameter('ang_speed_max').value)
        self.ang_min = float(self.get_parameter('ang_speed_min').value)
        self.turn_gate = float(self.get_parameter('turn_gate').value)
        self.align_timeout = float(self.get_parameter('align_timeout').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.use_tf = bool(self.get_parameter('use_tf').value)
        self.cmd_rate = float(self.get_parameter('cmd_rate').value)
        self.kv = float(self.get_parameter('kv').value)
        self.kp_turn = float(self.get_parameter('kp_turn').value)
        self.kw = float(self.get_parameter('kw').value)

        # ── 状态 ──
        self._pose = None            # (x, y, yaw) 来自 amcl
        self._align_lock = threading.Lock()
        self._aligning = False

        # ── TF ──
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ── 接口 ──
        cb_group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_topic, self._amcl_cb, 10,
            callback_group=cb_group)
        self.create_service(
            AlignPose, '/align_xy', self._align_cb, callback_group=cb_group)

        self.get_logger().info(
            f'XYPoseServer(闭环到点) 就绪: frame={self.map_frame}->{self.robot_frame}, '
            f'pos_tol={self.pos_tol*100:.1f}cm, '
            f'lin_max={self.lin_max}m/s, ang=[{self.ang_min},{self.ang_max}]rad/s'
        )

    # ──── AMCL 位姿回调 ────
    def _amcl_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    # ──── 获取当前位姿 (x, y, yaw) ────
    def _get_pose(self):
        if self.use_tf:
            try:
                t = self._tf_buffer.lookup_transform(
                    self.map_frame, self.robot_frame, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=self.tf_timeout))
                return (t.transform.translation.x,
                        t.transform.translation.y,
                        yaw_from_quaternion(t.transform.rotation.x,
                                            t.transform.rotation.y,
                                            t.transform.rotation.z,
                                            t.transform.rotation.w))
            except TransformException as e:
                self.get_logger().warn(
                    f'TF 获取失败，改用 amcl_pose: {e}', throttle_duration_sec=1.0)
        if self._pose is None:
            raise RuntimeError('无可用位姿（TF 与 /amcl_pose 均未就绪）')
        return self._pose

    # ──── 服务回调 ────
    def _align_cb(self, request, response):
        with self._align_lock:
            if self._aligning:
                response.success = False
                response.message = '已有到点任务正在执行'
                return response
            self._aligning = True

        try:
            ok, msg = self._go_to_point(float(request.target_x),
                                        float(request.target_y))
            response.success = ok
            response.message = msg
            return response
        finally:
            self._aligning = False
            self._publish_stop()

    # ──── 到点主循环（闭环）────
    def _go_to_point(self, tx: float, ty: float):
        # 先等定位收敛再读起始位姿, 避免 AMCL 未稳定算错
        SETTLE_TIME = 1.0
        self.get_logger().info(f'等待定位稳定 {SETTLE_TIME}s ...')
        self._wait_settle(SETTLE_TIME, 1.0 / self.cmd_rate)

        try:
            sx, sy, syaw = self._get_pose()
        except RuntimeError as e:
            return False, str(e)

        self.get_logger().info(
            f'开始闭环到点: 起始=({sx:.3f},{sy:.3f}), 目标=({tx:.3f},{ty:.3f})')

        t_start = self.get_clock().now()
        dt = 1.0 / self.cmd_rate
        last_log = 0.0

        while rclpy.ok():
            elapsed = (self.get_clock().now() - t_start).nanoseconds / 1e9
            if elapsed > self.align_timeout:
                self._publish_stop()
                try:
                    x, y, _ = self._get_pose()
                    dist = math.hypot(tx - x, ty - y)
                except RuntimeError:
                    dist = float('nan')
                return False, f'到点超时, 剩余距离={dist:.3f}m'

            try:
                x, y, yaw = self._get_pose()
            except RuntimeError as e:
                self.get_logger().warn(f'{e}', throttle_duration_sec=1.0)
                self._publish_stop()
                time.sleep(dt)
                continue

            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)

            # 到位判定: 进入容差后停车, 等定位稳定再复检, 防抖动误判
            if dist <= self.pos_tol:
                self._publish_stop()
                self._wait_settle(0.5, dt)
                try:
                    x2, y2, _ = self._get_pose()
                    dist2 = math.hypot(tx - x2, ty - y2)
                except RuntimeError:
                    dist2 = dist
                if dist2 <= self.pos_tol:
                    self._publish_stop()
                    return True, f'到点成功 误差={dist2*100:.1f}cm'
                # 复检仍超差 -> 继续闭环修正
                x, y = x2, y2
                dx = tx - x
                dy = ty - y
                dist = math.hypot(dx, dy)

            bearing = math.atan2(dy, dx)
            err = normalize_angle(bearing - yaw)

            cmd = Twist()
            if abs(err) > self.turn_gate:
                # 阶段1: 原地转向对准目标方位
                u = self.kp_turn * err
                mag = abs(u)
                if mag < self.ang_min:
                    mag = self.ang_min      # 低于最低转速则给最低转速, 避免停滞
                if mag > self.ang_max:
                    mag = self.ang_max
                cmd.angular.z = math.copysign(mag, err)
                # linear.x 保持 0
            else:
                # 阶段2: 朝向已对准, 直行到点(距离->线速度, 越近越慢)
                cmd.linear.x = min(self.kv * dist, self.lin_max)
                # 轻微航向纠偏(可为正负, 不强制最低转速, 允许直线)
                cmd.angular.z = max(min(self.kw * err, self.ang_max), -self.ang_max)

            self.cmd_pub.publish(cmd)

            now = time.monotonic()
            if now - last_log > 0.3:
                self.get_logger().info(
                    f'  到点: 距离={dist*100:.1f}cm, 方位误差={math.degrees(err):+.1f}°, '
                    f'v={cmd.linear.x:.3f}m/s, w={cmd.angular.z:.3f}rad/s')
                last_log = now

            time.sleep(dt)

    def _wait_settle(self, seconds: float, period: float):
        """持续发布停车指令，等待定位收敛"""
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < seconds:
            self.cmd_pub.publish(Twist())
            time.sleep(period)

    def _publish_stop(self):
        """多发3次停车指令确保底盘收到"""
        stop = Twist()
        for _ in range(3):
            self.cmd_pub.publish(stop)


def main(args=None):
    rclpy.init(args=args)
    node = XYPoseServerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
