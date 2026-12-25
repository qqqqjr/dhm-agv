#!/usr/bin/env python3
"""AprilTag 稳定性测试: 采集一段时间内的观测位姿, 统计抖动/重复性。

用法(车保持静止, 先让节点跑起来并能检出 tag):

  ros2 run apriltag_ros stability_test.py --ros-args -p duration:=30.0

  带上期望值可直接算偏差:
  ros2 run apriltag_ros stability_test.py --ros-args \
      -p duration:=30.0 -p expect_x:=3.2729 -p expect_y:=0.8366 -p expect_yaw_deg:=-64.11

判读:
  * 标准差/极差越小越稳
  * 位置抖动(合成标准差) < 10 mm、角度极差 < 1° 为优秀
  * 长时间(如 5 分钟)均值若缓慢单向漂移, 说明存在系统性问题
"""
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class StabilityTest(Node):
    def __init__(self):
        super().__init__('apriltag_stability_test')
        self.declare_parameter('topic', '/apriltag_localizer_node/reloc_debug')
        self.declare_parameter('duration', 30.0)
        self.declare_parameter('expect_x', float('nan'))
        self.declare_parameter('expect_y', float('nan'))
        self.declare_parameter('expect_yaw_deg', float('nan'))

        topic = self.get_parameter('topic').value
        self.duration = float(self.get_parameter('duration').value)
        self.expect_x = float(self.get_parameter('expect_x').value)
        self.expect_y = float(self.get_parameter('expect_y').value)
        self.expect_yaw_deg = float(self.get_parameter('expect_yaw_deg').value)

        self.samples = []      # (x, y, yaw, dist)
        self.t0 = None
        self.create_subscription(Float32MultiArray, topic, self._cb, 10)
        self.get_logger().info(
            f'开始采集 {self.duration:.0f}s, 请保持车静止 ...')

    def _cb(self, msg):
        now = time.time()
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 > self.duration:
            return
        d = list(msg.data)
        if len(d) >= 6:
            self.samples.append((d[0], d[1], d[2], d[5]))

    def report(self):
        n = len(self.samples)
        print('\n' + '=' * 64)
        print(f'采集样本数: {n}   (时长 {self.duration:.0f}s)')
        if n == 0:
            print('未采集到数据! 请确认节点在运行、能检出 tag, 且话题名正确。')
            print('=' * 64)
            return

        xs = [s[0] for s in self.samples]
        ys = [s[1] for s in self.samples]
        yaws = [s[2] for s in self.samples]
        dists = [s[3] for s in self.samples]

        def stat(name, arr, scale, unit):
            mean = statistics.mean(arr) * scale
            sd = statistics.pstdev(arr) * scale
            rng = (max(arr) - min(arr)) * scale
            print(f'  {name:6s} 均值={mean:9.4f}{unit}  '
                  f'标准差={sd:8.4f}{unit}  极差={rng:8.4f}{unit}')
            return mean, sd

        print('-' * 64)
        mx, sx = stat('x', xs, 1.0, ' m')
        my, sy = stat('y', ys, 1.0, ' m')
        stat('yaw', yaws, 180.0 / math.pi, '°')
        stat('距tag', dists, 1.0, ' m')

        print('-' * 64)
        pos_jitter = math.sqrt(sx * sx + sy * sy)
        print(f'  位置抖动(合成标准差) = {pos_jitter * 1000:.2f} mm')

        if not math.isnan(self.expect_x) and not math.isnan(self.expect_y):
            print(f'  与期望位置偏差: dx={mx - self.expect_x:+.4f} m  '
                  f'dy={my - self.expect_y:+.4f} m')
        if not math.isnan(self.expect_yaw_deg):
            myaw = statistics.mean(yaws) * 180.0 / math.pi
            print(f'  与期望角度偏差: {myaw - self.expect_yaw_deg:+.2f}°')

        print('=' * 64)
        print('判读: 位置抖动 < 10mm、角度极差 < 1° 为优秀;')
        print('      若均值随时间单向漂移, 说明存在系统性偏差, 需检查标定。')


def main(args=None):
    rclpy.init(args=args)
    node = StabilityTest()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.t0 is not None and time.time() - node.t0 > node.duration:
                break
    except KeyboardInterrupt:
        pass
    node.report()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
