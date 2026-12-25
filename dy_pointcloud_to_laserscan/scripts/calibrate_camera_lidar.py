#!/usr/bin/env python3
"""
calibrate_camera_lidar.py
基于 /scan（雷达）和 /scan_camera（相机）标定 base_link -> ascamera1 的 x, y, yaw。

用法（下位机，需先 source ROS 环境）：
    python3 /home/ztl/agv_robot/src/dy_pointcloud_to_laserscan/scripts/calibrate_camera_lidar.py

算法：
1. 同时收一帧 /scan 和 /scan_camera；
2. 只保留前方有效点，按角度分左右墙；
3. 对每面墙做 TLS 直线拟合（带外点剔除）；
4. 用左右墙线求解 yaw，再用两面墙的法向方程解 x, y。

注意：
- 标定环境最好是笔直窄道，左右墙都在前方视野内。
- /scan 的 frame_id 应为 base_link（或 laser，且 laser 与 base_link 重合）。
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def scan_to_points(scan, angle_min=-math.pi * 0.8, angle_max=math.pi * 0.8,
                   max_range=3.0, min_range=0.05):
    """LaserScan -> Nx2 点云（传感器自身坐标系）。"""
    pts = []
    rmax = min(scan.range_max, max_range)
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < max(scan.range_min, min_range) or r > rmax:
            continue
        a = scan.angle_min + i * scan.angle_increment
        if a < angle_min or a > angle_max:
            continue
        pts.append([r * math.cos(a), r * math.sin(a)])
    return np.array(pts, dtype=float)


def fit_wall_line(pts, side_name='', outlier_thresh=0.08, max_iter=2):
    """TLS 直线拟合，带迭代外点剔除。返回 (n, d, phi)：
    n : 单位法向量（指向墙外，即 n·p = d > 0）
    d : 墙到原点的有符号距离
    phi: 墙线方向角（弧度），与 x 轴夹角
    """
    if len(pts) < 10:
        return None
    mask = np.ones(len(pts), dtype=bool)
    for _ in range(max_iter):
        cur = pts[mask]
        if len(cur) < 10:
            return None
        mean = cur.mean(axis=0)
        _, _, vt = np.linalg.svd(cur - mean)
        dirv = vt[0]
        if dirv[0] < 0:
            dirv = -dirv
        n = np.array([-dirv[1], dirv[0]], dtype=float)
        n = n / np.linalg.norm(n)
        # 让法向量指向墙外：n·mean > 0
        if n.dot(mean) < 0:
            n = -n
        d = n.dot(mean)
        phi = math.atan2(dirv[1], dirv[0])
        # 外点剔除
        perp = np.abs((pts - mean).dot(n))
        mask = perp < outlier_thresh

    inliers = pts[mask]
    if len(inliers) < 10:
        return None
    mean = inliers.mean(axis=0)
    _, _, vt = np.linalg.svd(inliers - mean)
    dirv = vt[0]
    if dirv[0] < 0:
        dirv = -dirv
    n = np.array([-dirv[1], dirv[0]], dtype=float)
    n = n / np.linalg.norm(n)
    if n.dot(mean) < 0:
        n = -n
    d = n.dot(mean)
    phi = math.atan2(dirv[1], dirv[0])
    return n, d, phi


def extract_walls(pts, side_angle_deg=25.0):
    """按角度提取左右墙点，分别拟合直线。返回 {'L': (n,d,phi), 'R': ...}。"""
    if len(pts) < 50:
        return {}
    angs = np.arctan2(pts[:, 1], pts[:, 0])
    # 左墙：+side_angle_deg ~ +90°；右墙：-90° ~ -side_angle_deg
    left_mask = (angs > math.radians(side_angle_deg)) & (angs < math.radians(90.0))
    right_mask = (angs > math.radians(-90.0)) & (angs < math.radians(-side_angle_deg))

    walls = {}
    if left_mask.sum() >= 20:
        fit = fit_wall_line(pts[left_mask])
        if fit is not None:
            walls['L'] = fit
    if right_mask.sum() >= 20:
        fit = fit_wall_line(pts[right_mask])
        if fit is not None:
            walls['R'] = fit
    return walls


def solve_extrinsic(walls_lidar, walls_camera):
    """由左右墙线求解 base_link 下的 x, y, yaw。"""
    if 'L' not in walls_lidar or 'R' not in walls_lidar:
        raise RuntimeError('雷达墙线不完整')
    if 'L' not in walls_camera or 'R' not in walls_camera:
        raise RuntimeError('相机墙线不完整')

    # yaw：左右墙方向角差的平均
    yaw_l = (walls_lidar['L'][2] + walls_lidar['R'][2]) / 2.0
    yaw_c = (walls_camera['L'][2] + walls_camera['R'][2]) / 2.0
    yaw = yaw_l - yaw_c
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])

    # 对每面墙：n_b · t = d_b - d_c（推导见文件顶部）
    A = []
    b = []
    for side in ('L', 'R'):
        n_b, d_b, _ = walls_lidar[side]
        n_c, d_c, _ = walls_camera[side]
        # 把相机法向量转到 lidar 方向，应与 n_b 一致；方程仍用 n_b
        A.append(n_b)
        b.append(d_b - d_c)

    A = np.array(A)
    b = np.array(b)
    t = np.linalg.lstsq(A, b, rcond=None)[0]
    x, y = float(t[0]), float(t[1])
    return x, y, yaw


class CalibNode(Node):
    def __init__(self):
        super().__init__('calibrate_camera_lidar')

        self.declare_parameter('lidar_topic', '/scan')
        self.declare_parameter('camera_topic', '/scan_camera')
        self.declare_parameter('lidar_frame', 'base_link')
        self.declare_parameter('max_range', 3.0)
        self.declare_parameter('side_angle_deg', 25.0)
        self.declare_parameter('timeout_sec', 10.0)

        self.lidar_topic = self.get_parameter('lidar_topic').value
        self.camera_topic = self.get_parameter('camera_topic').value
        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.max_range = self.get_parameter('max_range').value
        self.side_angle_deg = self.get_parameter('side_angle_deg').value
        self.timeout_sec = self.get_parameter('timeout_sec').value

        self.lidar_scan = None
        self.camera_scan = None

        self.create_subscription(LaserScan, self.lidar_topic,
                                 self.lidar_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.camera_topic,
                                 self.camera_cb, qos_profile_sensor_data)

        self.get_logger().info('等待 /scan 和 /scan_camera，请让机器人静止在直道/直墙前...')

    def lidar_cb(self, msg):
        if self.lidar_scan is None:
            self.lidar_scan = msg

    def camera_cb(self, msg):
        if self.camera_scan is None:
            self.camera_scan = msg

    def run(self):
        start = self.get_clock().now()
        while rclpy.ok() and (self.lidar_scan is None or self.camera_scan is None):
            rclpy.spin_once(self, timeout_sec=0.1)
            elapsed = (self.get_clock().now() - start).nanoseconds * 1e-9
            if elapsed > self.timeout_sec:
                self.get_logger().error('等待话题超时，请确认两个话题都有数据')
                return

        lidar_frame = self.lidar_scan.header.frame_id
        if lidar_frame != self.lidar_frame:
            self.get_logger().warn(
                f'/scan frame_id={lidar_frame}，期望值 {self.lidar_frame}；'
                '若 laser 与 base_link 不重合，结果会错')

        lidar_pts = scan_to_points(self.lidar_scan, max_range=self.max_range)
        camera_pts = scan_to_points(self.camera_scan, max_range=self.max_range)

        self.get_logger().info(
            f'雷达前景点：{len(lidar_pts)}，相机前景点：{len(camera_pts)}')

        walls_lidar = extract_walls(lidar_pts, side_angle_deg=self.side_angle_deg)
        walls_camera = extract_walls(camera_pts, side_angle_deg=self.side_angle_deg)

        for side, (n, d, phi) in walls_lidar.items():
            self.get_logger().info(
                f'雷达 {side} 墙: d={d:.3f}m phi={math.degrees(phi):.2f}deg')
        for side, (n, d, phi) in walls_camera.items():
            self.get_logger().info(
                f'相机 {side} 墙: d={d:.3f}m phi={math.degrees(phi):.2f}deg')

        if 'L' not in walls_lidar or 'R' not in walls_lidar:
            self.get_logger().error('雷达未同时检测到左右墙，请调整机器人位置')
            return
        if 'L' not in walls_camera or 'R' not in walls_camera:
            self.get_logger().error('相机未同时检测到左右墙，请调整机器人位置')
            return

        try:
            x, y, yaw = solve_extrinsic(walls_lidar, walls_camera)
        except RuntimeError as e:
            self.get_logger().error(str(e))
            return

        self.get_logger().info('==================== 标定结果 ====================')
        self.get_logger().info(f'  x      = {x:.4f} m')
        self.get_logger().info(f'  y      = {y:.4f} m')
        self.get_logger().info(f'  yaw    = {math.degrees(yaw):.3f} deg')
        self.get_logger().info('  静态 TF 参数（填进 corridor_viz_launch.py）：')
        self.get_logger().info(
            f"  arguments=['{x:.4f}', '{y:.4f}', '0.40', '{yaw:.6f}', "
            f"'0.0', '0.0', 'base_link', 'ascamera1']")
        self.get_logger().info('==================================================')


def main(args=None):
    rclpy.init(args=args)
    node = CalibNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
