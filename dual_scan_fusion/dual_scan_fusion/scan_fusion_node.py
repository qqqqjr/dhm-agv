#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
前后双激光雷达融合节点。

订阅:
  /scan   前雷达(ydlidar, frame=lidar1_link)
  /scan2  后雷达(lslidar, frame=lidar2_link)

输出:
  /scan3  融合后的 360° 扫描 (frame=base_link)

思路:
  1. 用 ApproximateTimeSynchronizer 对两帧做时间同步(基于系统时间戳).
  2. 用 TF 把每个雷达的射线转换到 base_link 笛卡尔坐标(平移+旋转).
  3. 按统一角度网格重新采样合并, 取每个角度最近的点.
  4. 得到 360° 均匀分辨率的 scan.

时间同步说明:
  采用 ROS 系统时间戳 + 近似时间同步, 足以满足 10Hz 雷达的帧级融合.
  只有当两个雷达需要点级/硬件级精确同步时才需要 PTP, 本项目不需要.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import LaserScan
from message_filters import Subscriber, ApproximateTimeSynchronizer

from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped

# 雷达数据通常用 BEST_EFFORT QoS (丢帧可接受, 不阻塞)
LIDAR_QOS = QoSProfile(
    depth=10,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class ScanFusionNode(Node):
    def __init__(self):
        super().__init__('scan_fusion_node')

        # ---- 参数 ----
        self.declare_parameter('scan_front_topic', '/scan')
        self.declare_parameter('scan_back_topic', '/scan2')
        self.declare_parameter('fused_topic', '/scan3')
        self.declare_parameter('fused_frame', 'base_link')
        self.declare_parameter('output_resolution', 0.0035)   # 输出角分辨率 rad (~0.2°)
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 30.0)
        self.declare_parameter('slop', 0.2)                   # 近似时间同步容差(s)

        self.front_topic = self.get_parameter('scan_front_topic').value
        self.back_topic = self.get_parameter('scan_back_topic').value
        self.fused_topic = self.get_parameter('fused_topic').value
        self.fused_frame = self.get_parameter('fused_frame').value
        self.output_res = float(self.get_parameter('output_resolution').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.slop = float(self.get_parameter('slop').value)

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- 订阅两个雷达 (时间同步), 用 BEST_EFFORT QoS ----
        self.front_sub = Subscriber(self, LaserScan, self.front_topic, qos_profile=LIDAR_QOS)
        self.back_sub = Subscriber(self, LaserScan, self.back_topic, qos_profile=LIDAR_QOS)
        self.sync = ApproximateTimeSynchronizer(
            [self.front_sub, self.back_sub], queue_size=10, slop=self.slop)
        self.sync.registerCallback(self._on_sync)

        # ---- 发布融合结果 ----
        self.fused_pub = self.create_publisher(LaserScan, self.fused_topic, 10)

        # 输出点数 (360°)
        self.n_out = int(round(2 * math.pi / self.output_res))
        self.ang_min = -math.pi

        self.get_logger().info(
            '双雷达融合节点就绪: %s + %s -> %s (%.0f°, 分辨率%.4f rad, %d点)' %
            (self.front_topic, self.back_topic, self.fused_topic,
             360.0, self.output_res, self.n_out))

    def _lookup_transform(self, laser_frame):
        """查询 lidar 坐标系相对 base_link 的完整变换.
        雷达相对 base_link 是 static transform (URDF fixed joint),
        用当前时间查询最可靠.
        """
        try:
            now = self.get_clock().now()
            return self.tf_buffer.lookup_transform(
                self.fused_frame, laser_frame, now,
                timeout=rclpy.duration.Duration(seconds=0.2))
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn('TF lookup %s->%s failed: %s' % (laser_frame, self.fused_frame, e))
            return None

    def _scan_to_xy_in_base(self, scan, transform):
        """把一帧 scan 的点经 TF 变换到 base_link, 返回 [(x, y, range)]."""
        pts = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue
            a = scan.angle_min + i * scan.angle_increment
            # 激光坐标系下的点
            p = PointStamped()
            p.header.frame_id = scan.header.frame_id
            p.header.stamp = scan.header.stamp
            p.point.x = r * math.cos(a)
            p.point.y = r * math.sin(a)
            p.point.z = 0.0
            # 变换到 base_link (含平移+旋转)
            p_b = do_transform_point(p, transform)
            pts.append((p_b.point.x, p_b.point.y, r))
        return pts

    def _on_sync(self, front_scan, back_scan):
        # 查询两个雷达相对 base_link 的完整变换 (用当前时间)
        front_tf = self._lookup_transform(front_scan.header.frame_id)
        back_tf = self._lookup_transform(back_scan.header.frame_id)
        if front_tf is None or back_tf is None:
            return

        # 收集两个雷达在 base_link 下的点
        all_pts = []
        all_pts.extend(self._scan_to_xy_in_base(front_scan, front_tf))
        all_pts.extend(self._scan_to_xy_in_base(back_scan, back_tf))

        # 按输出角度网格, 每个角度保留最近的点
        best = {}
        for (bx, by, r) in all_pts:
            ang = math.atan2(by, bx)
            if ang < self.ang_min:
                ang += 2 * math.pi
            elif ang >= math.pi:
                ang -= 2 * math.pi
            idx = int(round((ang - self.ang_min) / self.output_res))
            idx = max(0, min(self.n_out - 1, idx))
            if idx not in best or r < best[idx]:
                best[idx] = r

        # 生成输出 ranges
        ranges = [math.inf] * self.n_out
        for idx, r in best.items():
            if self.range_min <= r <= self.range_max:
                ranges[idx] = r

        # 构造融合 scan
        out = LaserScan()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.fused_frame
        out.angle_min = self.ang_min
        out.angle_max = math.pi
        out.angle_increment = self.output_res
        out.time_increment = 0.0
        out.scan_time = 0.1
        out.range_min = self.range_min
        out.range_max = self.range_max
        out.ranges = ranges
        out.intensities = []

        self.fused_pub.publish(out)

        valid = sum(1 for r in ranges if math.isfinite(r))
        self.get_logger().debug('scan3: %d/%d valid' % (valid, self.n_out))


def main(args=None):
    rclpy.init(args=args)
    node = ScanFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
