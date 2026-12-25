#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YawAlignServer
==============
角度矫正服务节点。服务 /align_yaw (yaw_align_server/srv/AlignYaw)
请求传入 target_yaw（弧度），读取TF/AMCL当前yaw，用角度PID闭环原地旋转对准目标角度。
适用于轮毂电机(支持0.05~0.4rad/s低速)：误差直接映射为角速度并限幅[min,max]连续逼近，
取消原来的“恒速粗调+步进脉冲”逻辑。

用法：
  ros2 run yaw_align_server yaw_align_server

调用示例（命令行，传入弧度）：
  ros2 service call /align_yaw yaw_align_server/srv/AlignYaw "{target_yaw: -0.1314}"

调用方（Python）：
  from yaw_align_server.srv import AlignYaw
  req = AlignYaw.Request()
  req.target_yaw = math.radians(-7.5)
  res = client.call(req)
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

from yaw_align_server.srv import AlignYaw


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


class YawAlignServerNode(Node):
    def __init__(self):
        super().__init__('yaw_align_server')

        # ── 参数 ──
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'rot_center_link')
        self.declare_parameter('max_angular_speed', 0.4)        # rad/s 最大角速度(轮毂电机)
        self.declare_parameter('min_angular_speed', 0.05)       # rad/s 最小角速度(轮毂电机可低速)
        self.declare_parameter('yaw_tolerance', 0.0262)         # rad ≈ 1.5°
        self.declare_parameter('align_timeout', 60.0)           # s
        self.declare_parameter('tf_timeout', 0.2)               # s
        self.declare_parameter('use_tf', True)                  # 优先用 TF 取 yaw
        self.declare_parameter('cmd_rate', 20.0)                # Hz 发布 cmd_vel
        # PID 参数(角度闭环)
        self.declare_parameter('kp', 1.0)                       # 比例
        self.declare_parameter('ki', 0.0)                       # 积分
        self.declare_parameter('kd', 0.1)                       # 微分(阻尼,抑制过冲)
        self.declare_parameter('integral_limit', 0.5)           # 积分抗饱和限幅

        self.cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.amcl_topic = self.get_parameter('amcl_pose_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.max_speed = float(self.get_parameter('max_angular_speed').value)
        self.min_speed = float(self.get_parameter('min_angular_speed').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.align_timeout = float(self.get_parameter('align_timeout').value)
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.use_tf = bool(self.get_parameter('use_tf').value)
        self.cmd_rate = float(self.get_parameter('cmd_rate').value)
        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.kd = float(self.get_parameter('kd').value)
        self.integral_limit = float(self.get_parameter('integral_limit').value)

        # ── 状态 ──
        self._amcl_yaw = None
        self._align_lock = threading.Lock()
        self._aligning = False

        # ── TF ──
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ── 接口 ──
        cb_group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_topic, self._amcl_pose_cb, 10,
            callback_group=cb_group)
        self.create_service(
            AlignYaw, '/align_yaw', self._align_cb, callback_group=cb_group)

        self.get_logger().info(
            f'YawAlignServer(PID角度闭环) 就绪: frame={self.map_frame}->{self.robot_frame}, '
            f'max_speed={self.max_speed}rad/s, min_speed={self.min_speed}rad/s, '
            f'tol={math.degrees(self.yaw_tol):.1f}°, '
            f'PID kp={self.kp} ki={self.ki} kd={self.kd}'
        )

    # ──── AMCL 位姿回调（已移除负号，标准yaw） ────
    def _amcl_pose_cb(self, msg):
        q = msg.pose.pose.orientation
        self._amcl_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

    # ──── 获取当前 yaw（已移除负号，标准坐标系） ────
    def _get_current_yaw(self):
        """返回 (yaw, source)，yaw为标准map系原始偏航角"""
        if self.use_tf:
            try:
                t = self._tf_buffer.lookup_transform(
                    self.map_frame, self.robot_frame, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=self.tf_timeout))
                q = t.transform.rotation
                return yaw_from_quaternion(q.x, q.y, q.z, q.w), 'tf'
            except TransformException as e:
                self.get_logger().warn(
                    f'TF 获取失败，改用 amcl_pose: {e}', throttle_duration_sec=1.0)
        if self._amcl_yaw is None:
            raise RuntimeError('无可用 yaw 数据（TF 与 /amcl_pose 均未就绪）')
        return self._amcl_yaw, 'amcl'

    # ──── 服务回调 ────
    def _align_cb(self, request, response):
        with self._align_lock:
            if self._aligning:
                response.success = False
                response.message = '已有对准任务正在执行'
                return response
            self._aligning = True

        try:
            ok, msg = self._do_align(float(request.target_yaw))
            response.success = ok
            response.message = msg
            return response
        finally:
            self._aligning = False
            self._publish_stop()

    # ──── 对准主循环（角度PID闭环, 不再步进）────
    def _do_align(self, target_yaw: float):
        # 先等定位收敛再读起始 yaw, 避免 AMCL/TF 未稳定算错
        SETTLE_TIME = 1.5
        self.get_logger().info(f'等待定位稳定 {SETTLE_TIME}s ...')
        self._wait_settle(SETTLE_TIME, 1.0 / self.cmd_rate)

        try:
            start_yaw, src = self._get_current_yaw()
        except RuntimeError as e:
            return False, str(e)

        self.get_logger().info(
            f'开始PID角度对准 [来源={src}]: 起始={math.degrees(start_yaw):.2f}°, '
            f'目标={math.degrees(target_yaw):.2f}°')

        ok, final_yaw = self._pid_rotate(target_yaw)
        if ok:
            return True, f'对准成功 yaw={math.degrees(final_yaw):.2f}°'
        final_err = normalize_angle(target_yaw - final_yaw)
        return False, f'PID对准超时, 误差{math.degrees(final_err):.2f}°超容差'

    def _pid_rotate(self, target_yaw: float):
        """角度PID闭环: 误差->角速度, 限幅[min,max], 到位停。
        轮毂电机支持低速(0.05rad/s), 不再需要恒速粗调+步进,
        直接用误差比例输出并夹在[min,max]内连续逼近目标角度。"""
        integral = 0.0
        prev_err = 0.0
        last_log = 0.0
        t_start = self.get_clock().now()
        dt = 1.0 / self.cmd_rate

        while rclpy.ok():
            elapsed = (self.get_clock().now() - t_start).nanoseconds / 1e9
            if elapsed > self.align_timeout:
                self._publish_stop()
                try:
                    final, _ = self._get_current_yaw()
                except RuntimeError:
                    final = None
                return False, final if final is not None else 0.0

            try:
                current, _ = self._get_current_yaw()
            except RuntimeError as e:
                self.get_logger().warn(f'{e}', throttle_duration_sec=1.0)
                self._publish_stop()
                time.sleep(dt)
                continue

            err = normalize_angle(target_yaw - current)

            # 到位判定: 进入容差后停车, 等惯性消除再复检, 防止震荡误判
            if abs(err) <= self.yaw_tol:
                self._publish_stop()
                self._wait_settle(0.5, dt)
                try:
                    current2, _ = self._get_current_yaw()
                    err2 = normalize_angle(target_yaw - current2)
                except RuntimeError:
                    err2 = err
                    current2 = current
                if abs(err2) <= self.yaw_tol:
                    self._publish_stop()
                    return True, current2
                # 复检仍超差 -> 继续闭环修正
                current = current2
                err = err2

            # PID 计算(方向始终指向目标)
            integral += err * dt
            integral = max(min(integral, self.integral_limit),
                           -self.integral_limit)
            deriv = (err - prev_err) * self.cmd_rate
            prev_err = err

            u = self.kp * err + self.ki * integral + self.kd * deriv
            direction = 1.0 if err >= 0 else -1.0
            mag = abs(u)
            if mag < self.min_speed:
                mag = self.min_speed     # 低于最低转速则给最低转速, 避免停滞
            if mag > self.max_speed:
                mag = self.max_speed

            cmd = Twist()
            cmd.angular.z = direction * mag
            self.cmd_pub.publish(cmd)

            now = time.monotonic()
            if now - last_log > 0.3:
                self.get_logger().info(
                    f'  PID对准: 当前={math.degrees(current):.2f}°, '
                    f'误差={math.degrees(err):+.2f}°, '
                    f'角速度={direction * mag:.3f}rad/s')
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
    node = YawAlignServerNode()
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