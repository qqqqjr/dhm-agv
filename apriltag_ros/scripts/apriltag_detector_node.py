#!/usr/bin/env python3
"""AprilTag 检测节点(纯 Python 实现)。

订阅相机 RGB 图像 -> 检测 AprilTag -> 在原图上叠加角点框/ID/耗时 -> 发布可视化图像。

当前阶段目标: 先看"识别效果"(能否稳定检出打印的 tag、ID 是否正确、帧率够不够),
暂不做位姿解算(PnP), 等识别稳定后再加。

用法:
  ros2 launch apriltag_ros apriltag_view.launch.py
  或
  ros2 run apriltag_ros apriltag_detector_node.py --ros-args \
      -p image_topic:=/ascamera/camera_publisher/rgb0/image -p family:=tag36h11

查看结果:
  ros2 topic list | grep image_overlay
  # 用 rqt_image_view 订阅 /apriltag_detector_node/image_overlay
"""
import os
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

# 检测库与节点一同安装在 lib/apriltag_ros/ 下, 保证任何启动方式都能 import
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from apriltag_python import AprilTag  # noqa: E402


class AprilTagDetectorNode(Node):
    def __init__(self):
        super().__init__('apriltag_detector_node')

        # ---------------- 参数 ----------------
        self.declare_parameter('image_topic', '/ascamera/camera_publisher/rgb0/image')
        self.declare_parameter('family', 'tag36h11')
        self.declare_parameter('minarea', 400)
        self.declare_parameter('quad_sigma', 0.8)
        self.declare_parameter('thresholding', 'adaptive')  # adaptive / canny
        self.declare_parameter('downsampling', False)
        self.declare_parameter('publish_overlay', True)
        self.declare_parameter('log_throttle_sec', 1.0)

        image_topic = self.get_parameter('image_topic').value
        family = self.get_parameter('family').value
        minarea = int(self.get_parameter('minarea').value)
        quad_sigma = float(self.get_parameter('quad_sigma').value)
        thresholding = self.get_parameter('thresholding').value
        downsampling = bool(self.get_parameter('downsampling').value)
        self._publish_overlay = bool(self.get_parameter('publish_overlay').value)
        self._log_throttle = float(self.get_parameter('log_throttle_sec').value)

        # ---------------- 检测器 ----------------
        self.detector = AprilTag()
        self.detector.create_detector(
            family=family,
            sigma=quad_sigma,
            minarea=minarea,
            thresholding=thresholding,
            downsampling=downsampling,
            debug=False,
        )
        if self.detector.tagfamily is None:
            self.get_logger().error(
                f'不支持的 tag 家族: {family} (可选 tag36h11/tag25h9/tag16h5)')
            raise RuntimeError(f'unsupported tag family: {family}')

        # ---------------- 通信 ----------------
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, image_topic, self._image_cb, qos_profile_sensor_data)
        self.pub_overlay = self.create_publisher(Image, '~/image_overlay', 10)

        self._last_log = 0.0
        self._dt_ms_hist = []

        self.get_logger().info(
            f'AprilTag 检测节点已启动 | 图像: {image_topic} | 家族: {family} | '
            f'minarea: {minarea} | 可视化话题: /apriltag_detector_node/image_overlay')

    # ------------------------------------------------------------------
    def _image_cb(self, msg: Image):
        t0 = time.time()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'图像转换失败: {exc}', throttle_duration_sec=5.0)
            return

        try:
            detections = self.detector.detect(frame)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'检测异常: {exc}', throttle_duration_sec=5.0)
            return

        dt_ms = (time.time() - t0) * 1000.0
        self._dt_ms_hist.append(dt_ms)
        if len(self._dt_ms_hist) > 30:
            self._dt_ms_hist.pop(0)

        # ---------- 可视化 ----------
        if self._publish_overlay:
            self._draw(frame, detections, dt_ms)
            try:
                out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                out.header = msg.header
                self.pub_overlay.publish(out)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'可视化发布失败: {exc}', throttle_duration_sec=5.0)

        # ---------- 日志(节流) ----------
        now = time.time()
        if now - self._last_log >= self._log_throttle:
            self._last_log = now
            avg_dt = sum(self._dt_ms_hist) / len(self._dt_ms_hist)
            fps = 1000.0 / max(avg_dt, 1e-3)
            if detections:
                brief = ', '.join(
                    f'id={d.id}(hamming={d.hammingDistance},rot={d.rotation})'
                    for d in detections)
                self.get_logger().info(
                    f'检出 {len(detections)} 个: {brief} | '
                    f'耗时 {dt_ms:.0f}ms (均值 {avg_dt:.0f}ms, {fps:.1f}fps)')
            else:
                self.get_logger().info(
                    f'未检出 | 耗时 {dt_ms:.0f}ms (均值 {avg_dt:.0f}ms, {fps:.1f}fps)')

    # ------------------------------------------------------------------
    @staticmethod
    def _draw(frame, detections, dt_ms):
        """叠加绘制: 角点框(绿) / ID+汉明距离+旋转(红) / 中心点(黄) / 耗时(白)。"""
        for det in detections:
            pts = det.points.astype(int)          # shape: (4, 1, 2)
            cv2.polylines(frame, [pts], isClosed=True, color=(0, 255, 0), thickness=2)

            cx = int(pts[:, 0, 0].mean())
            cy = int(pts[:, 0, 1].mean())
            cv2.circle(frame, (cx, cy), 4, (0, 255, 255), -1)

            cv2.putText(frame,
                        f'id={det.id} h={det.hammingDistance} r={det.rotation}',
                        (max(cx - 45, 0), max(cy - 12, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        cv2.putText(frame, f'{dt_ms:.0f} ms | n={len(detections)}',
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetectorNode()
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
