#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMU 标定测试节点。

分两个阶段:
  阶段1(静止):  机器人完全静止, 采集加速度 + 角速度.
                - 计算 wz 零偏 (静止时 wz 应接近 0)
                - 计算加速度均值, 判断 IMU 安装是否水平 (重力应主要在 Z 轴)
  阶段2(旋转):  让机器人以设定角速度原地旋转, 对比 IMU 测的 wz 与指令 wz,
                得到 wz 比例系数 (用于校准 angular_scale 或量程).

用法:
  ros2 run wt61_imu imu_calib

参数:
  imu_topic   IMU 数据话题 (默认 /imu_data_raw)
  cmd_vel     cmd_vel 话题   (默认 /cmd_vel)
  samples     每阶段采样帧数 (默认 100)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist


class ImuCalib(Node):
    def __init__(self):
        super().__init__('imu_calib')

        self.declare_parameter('imu_topic', '/imu_data_raw')
        self.declare_parameter('cmd_vel', '/cmd_vel')
        self.declare_parameter('samples', 100)
        self.declare_parameter('rotate_speed', 0.2)
        self.declare_parameter('spinup_secs', 3.0)
        self.declare_parameter('sample_secs', 3.0)

        self.imu_topic = self.get_parameter('imu_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel').value
        self.samples = int(self.get_parameter('samples').value)
        self.rotate_speed = float(self.get_parameter('rotate_speed').value)
        self.spinup_secs = float(self.get_parameter('spinup_secs').value)
        self.sample_secs = float(self.get_parameter('sample_secs').value)
        self._rotate_phase = 'spinup'
        self._spinup_count = 0
        self._sample_start_time = None

        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Imu, self.imu_topic, self._on_imu, sensor_qos)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        # 静止阶段数据
        self.static_acc = []   # (ax, ay, az)
        self.static_wz = []

        # 旋转阶段数据
        self.rot_wz = []
        self.cmd_wz = 0.0

        self.state = 'idle'    # idle -> static -> rotate -> done
        self.rotate_wait_timer = None
        self.rotate_timer = None

        self._print_menu()

    def _print_menu(self):
        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info('IMU 标定工具')
        self.get_logger().info('  阶段1: 静止标定 (采集角速度零偏 + 水平判断)')
        self.get_logger().info('  阶段2: 旋转标定 (对比 IMU wz vs 指令 wz)')
        self.get_logger().info('')
        self.get_logger().info('  操作: 让机器人完全静止, 然后运行:')
        self.get_logger().info('    ros2 run wt61_imu imu_calib')
        self.get_logger().info('  节点将自动进入静止标定, 采集 %d 帧.' % self.samples)
        self.get_logger().info('  静止标定完成后, 自动以 %.1f rad/s 原地旋转标定.' % self.rotate_speed)
        self.get_logger().info('  (可用 -p rotate_speed:=0.1 修改旋转速度)')
        self.get_logger().info('=' * 50)

    def _on_imu(self, msg):
        if self.state == 'static':
            ax = msg.linear_acceleration.x
            ay = msg.linear_acceleration.y
            az = msg.linear_acceleration.z
            wz = msg.angular_velocity.z
            self.static_acc.append((ax, ay, az))
            self.static_wz.append(wz)
            if len(self.static_wz) >= self.samples:
                self._finish_static()

        elif self.state == 'rotate':
            wz = msg.angular_velocity.z
            self.rot_wz.append(wz)

    # ----------------------------------------------------------
    # 静止标定
    # ----------------------------------------------------------

    def start_static(self):
        self.state = 'static'
        self.static_acc.clear()
        self.static_wz.clear()
        self.get_logger().info('')
        self.get_logger().info('>>> 阶段1: 静止标定中...')
        self.get_logger().info('    请确保机器人完全静止, 采集 %d 帧' % self.samples)

    def _finish_static(self):
        n = len(self.static_wz)
        avg_ax = sum(a[0] for a in self.static_acc) / n
        avg_ay = sum(a[1] for a in self.static_acc) / n
        avg_az = sum(a[2] for a in self.static_acc) / n
        avg_wz = sum(self.static_wz) / n

        # 零偏 (rad/s -> deg/s)
        wz_bias_rad = avg_wz
        wz_bias_deg = math.degrees(avg_wz)

        # 水平倾斜角
        total_g = math.sqrt(avg_ax**2 + avg_ay**2 + avg_az**2)
        roll = math.degrees(math.atan2(avg_ay, avg_az))    # 绕X轴
        pitch = math.degrees(math.atan2(avg_ax, avg_az))   # 绕Y轴

        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info('阶段1 结果 (静止):')
        self.get_logger().info('  acc   = (%.3f, %.3f, %.3f) g' % (avg_ax / 9.8, avg_ay / 9.8, avg_az / 9.8))
        self.get_logger().info('  total = %.3f g (应≈1.0)' % (total_g / 9.8))
        self.get_logger().info('  roll  = %.2f deg (绕X轴, 应≈0)' % roll)
        self.get_logger().info('  pitch = %.2f deg (绕Y轴, 应≈0)' % pitch)
        self.get_logger().info('  wz零偏= %.6f rad/s (%.4f deg/s, 应接近0)' % (wz_bias_rad, wz_bias_deg))
        self.get_logger().info('')
        self.get_logger().info('  判断: 若 roll/pitch 明显偏大 => IMU 安装不水平, 需调整URDF rpy 或重新安装')
        self.get_logger().info('        若 wz零偏明显偏大  => 陀螺仪零偏, 可在 odom_ekf_node 或模块 GZOFFSET 补偿')
        self.get_logger().info('=' * 50)

        # 自动进入旋转标定
        self.state = 'wait_rotate'
        self.get_logger().info('')
        self.get_logger().info('>>> 1 秒后自动开始旋转标定 (%.1f rad/s)...' % self.rotate_speed)
        self.rotate_wait_timer = self.create_timer(1.0, self._auto_start_rotate)

    def _auto_start_rotate(self):
        self.rotate_wait_timer.cancel()
        self.start_rotate(self.rotate_speed)

    # ----------------------------------------------------------
    # 旋转标定
    # ----------------------------------------------------------

    def start_rotate(self, wz_speed):
        """启动旋转标定: 持续发布角速度 wz_speed, 采集 IMU wz 对比."""
        self.cmd_wz = wz_speed
        self.rot_wz.clear()
        self._rotate_phase = 'spinup'   # spinup(加速) -> sample(采集)
        self.state = 'rotate'
        self._spinup_count = 0
        self._sample_start_time = None
        self.get_logger().info('')
        self.get_logger().info('>>> 阶段2: 旋转标定中, 角速度指令=%.3f rad/s' % wz_speed)
        self.get_logger().info('    先稳定 %.1f 秒, 再采集 %.1f 秒 (IMU 200Hz)' % (self.spinup_secs, self.sample_secs))

        # 定时发布旋转指令 + 定时检查完成
        self.rotate_timer = self.create_timer(0.02, self._rotate_tick)

    def _rotate_tick(self):
        twist = Twist()
        twist.angular.z = self.cmd_wz
        self.cmd_pub.publish(twist)

        now = self.get_clock().now()
        if self._rotate_phase == 'spinup':
            self._spinup_count += 1
            if self._spinup_count >= int(self.spinup_secs / 0.02):
                self._rotate_phase = 'sample'
                self._sample_start_time = now
                self.get_logger().info('    速度已稳定, 开始采集...')
            return

        if self._rotate_phase == 'sample':
            elapsed = (now - self._sample_start_time).nanoseconds / 1e9
            if elapsed >= self.sample_secs:
                self.rotate_timer.cancel()
                self._finish_rotate()

    def _finish_rotate(self):
        # 停止旋转
        self.cmd_pub.publish(Twist())
        n = len(self.rot_wz)
        if n == 0:
            self.get_logger().warn('未采集到 IMU wz 数据!')
            self.state = 'done'
            return
        # 取旋转稳定后的数据(去掉前 30%, 避免残差)
        valid = self.rot_wz[int(n * 0.3):]
        if len(valid) == 0:
            valid = self.rot_wz
        avg_wz_stable = sum(valid) / len(valid)

        self.get_logger().info('')
        self.get_logger().info('=' * 50)
        self.get_logger().info('阶段2 结果 (旋转):')
        self.get_logger().info('  指令 wz = %.3f rad/s' % self.cmd_wz)
        self.get_logger().info('  IMU  wz = %.3f rad/s (稳定段平均, %d帧)' % (avg_wz_stable, len(valid)))
        if abs(self.cmd_wz) > 1e-6:
            ratio = avg_wz_stable / self.cmd_wz
            self.get_logger().info('  比例系数 = %.3f (IMU/指令)' % ratio)
            self.get_logger().info('')
            self.get_logger().info('  若比例≠1:')
            self.get_logger().info('    1) 可能量程/换算错, 或 IMU 增益需调整')
            self.get_logger().info('    2) 可反向调整: 目标 angular_scale = 当前 × (%.3f / IMU实际)' % self.cmd_wz)
        self.get_logger().info('=' * 50)
        self.state = 'done'


def main(args=None):
    rclpy.init(args=args)
    node = ImuCalib()

    # 自动开始静止标定
    node.start_static()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
