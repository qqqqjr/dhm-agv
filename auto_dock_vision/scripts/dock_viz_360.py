#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
auto_dock_vision / dock_viz_360.py  (双雷达融合 360° 梯形桩识别 -- 仅感知, 不发控制)

相对 dock_viz.py 的差异 (双雷达 /scan1+/scan2 融合成 /scan, 360° 场景):
  1) 订阅融合后的 /scan (来自 dual_scan_fusion), 坐标系为 base_link
  2) 默认 360° 搜索 (search_full=True)
  3) 预处理: 增"车身自过滤" (基于雷达安装位姿), 剔除打在车体上的近距点
  4) 默认 min_range 0.15 / stable_frames 3, 适应 360° 召回与响应速度
  5) 跟踪: 极坐标 (距离+相对角, 带角度环绕), 容忍车体原地旋转
  6) ICP 初值: 簇质心 + PCA 主轴 (效率优先), 仅 1 次 + 翻 180° 校验
  7) 每帧最多处理 max_candidates 簇, 防止 360° 下 CPU 爆炸

充电桩尺寸 (用户提供):
  上底(开口) 30cm, 下底(后板) 19cm, 凹槽深度 12cm, 内凹梯形.

运行:
  ros2 run auto_dock_vision dock_viz_360.py
  # 或:
  ros2 run auto_dock_vision dock_viz_360.py --ros-args \
    -p scan_topic:=/scan -p robot_frame:=base_link \
    -p max_range:=2.5 -p stable_frames:=3
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from auto_dock_vision.msg import DockPose


# ==================================================================== #
#  内凹梯形理想模板 + 2D ICP  (同 dock_viz.py, 算法不变)
# ==================================================================== #
def build_dock_template(top_w=0.30, bottom_w=0.19, depth=0.12, step=0.003):
    """构建内凹梯形理想模板点云 (笛卡尔坐标, 凹槽开口朝 +x 机器人侧).

    - 开口(上底) 在 x=0, 宽度 top_w
    - 后板(下底) 在 x=-depth, 宽度 bottom_w
    - 两侧斜边连接上底与下底
    返回 (N,2) ndarray.
    """
    half_top = top_w / 2.0
    half_bot = bottom_w / 2.0
    x0 = -depth

    pts = []
    # 后板(下底): 在 x=x0
    y = -half_bot
    while y <= half_bot + 1e-9:
        pts.append((x0, y))
        y += step
    # 左侧斜边: (x0, +half_bot) -> (0, +half_top)
    n = max(2, int(0.12 / step) + 1)
    for i in range(n):
        t = i / (n - 1)
        pts.append((x0 + (0 - x0) * t, half_bot + (half_top - half_bot) * t))
    # 右侧斜边: (x0, -half_bot) -> (0, -half_top)
    for i in range(n):
        t = i / (n - 1)
        pts.append((x0 + (0 - x0) * t, -half_bot + (-half_top + half_bot) * t))
    return np.asarray(pts, dtype=np.float64)


def _transform(pts, x, y, theta):
    """旋转后平移: p' = R(θ)p + t."""
    c = math.cos(theta); s = math.sin(theta)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T + np.array([x, y])


def _correspondences(source, target, max_d2=1.0):
    """source 每个点 -> target 中最近点 (最近邻). 返回 corr 或 None."""
    d2 = ((source[:, None, :] - target[None, :, :]) ** 2).sum(axis=2)
    if d2.size == 0:
        return None
    best = np.argmin(d2, axis=1)
    best_d2 = d2[np.arange(len(source)), best]
    if not (best_d2 < max_d2).any():
        return None
    return target[best]


def _align_pca(source, target, tx, ty, theta):
    """PCA 初对齐: 用协方差主轴对齐主方向, 质心对齐平移."""
    src_t = _transform(source, tx, ty, theta)
    cs = src_t.mean(axis=0)
    ct = target.mean(axis=0)
    tx += ct[0] - cs[0]
    ty += ct[1] - cs[1]
    _, _, vt_s = np.linalg.svd(src_t - cs, full_matrices=False)
    _, _, vt_t = np.linalg.svd(target - ct, full_matrices=False)
    a_s = vt_s[0]; a_t = vt_t[0]
    th_s = math.atan2(a_s[1], a_s[0])
    th_t = math.atan2(a_t[1], a_t[0])
    dth = th_t - th_s
    while dth > math.pi / 2: dth -= math.pi
    while dth < -math.pi / 2: dth += math.pi
    theta += dth
    return tx, ty, theta


def _align_svd(source, target, tx, ty, theta):
    """SVD 一步: 对应点对最小二乘刚体变换 (ICP 迭代核心)."""
    src_t = _transform(source, tx, ty, theta)
    corr = _correspondences(target, src_t)
    if corr is None:
        return tx, ty, theta, False
    ct = target.mean(axis=0)
    cs = corr.mean(axis=0)
    P = corr - cs
    Q = target - ct
    H = P.T @ Q
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    dth = math.atan2(R[1, 0], R[0, 0])
    theta += dth
    src_t2 = _transform(source, tx, ty, theta)
    ct2 = target.mean(axis=0)
    cs2 = src_t2.mean(axis=0)
    tx += ct2[0] - cs2[0]
    ty += ct2[1] - cs2[1]
    return tx, ty, theta, True


def _rmsd(source, target):
    """source -> target 最近点 RMSD."""
    corr = _correspondences(source, target)
    if corr is None:
        return 10e6
    d2 = ((source - corr) ** 2).sum(axis=1)
    return float(np.sqrt(d2.mean()))


def align_icp(source, target, init=(0.0, 0.0, 0.0), max_iter=25, min_delta=0.0005):
    """完整 ICP: PCA 初对齐 + SVD 迭代. 返回 (x, y, theta, rmsd).

    对非对称模板 (梯形), PCA 主轴有 180° 朝向歧义, 同时尝试 θ 与 θ+π,
    取 RMSD 更小者, 避免锁死在翻转位姿.
    """
    def _run(theta0):
        tx, ty, theta = init
        tx, ty, theta = _align_pca(source, target, tx, ty, theta + theta0)
        prev = -1.0
        for _ in range(max_iter):
            tx, ty, theta, ok = _align_svd(source, target, tx, ty, theta)
            if not ok:
                break
            src_t = _transform(source, tx, ty, theta)
            rmsd = _rmsd(target, src_t)
            if prev > 0 and abs(prev - rmsd) < min_delta:
                break
            prev = rmsd
        src_t = _transform(source, tx, ty, theta)
        return tx, ty, theta, _rmsd(src_t, target)

    res0 = _run(0.0)
    res1 = _run(math.pi)
    return res0 if res0[3] <= res1[3] else res1


# ==================================================================== #
#  ROS 节点
# ==================================================================== #
class DockViz360(Node):
    def __init__(self):
        super().__init__('dock_viz_360')

        # ---- IO ----
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('robot_frame', 'base_link')          # 融合后的 /scan 默认是 base_link
        self.declare_parameter('pose_topic', 'dock_pose')
        self.declare_parameter('viz_topic', 'dock_viz')
        self.declare_parameter('fit_topic', 'dock_fit')             # ICP 拟合轮廓(独立可视化话题)
        self.declare_parameter('viz_rate', 10.0)
        self.declare_parameter('publish_segments', False)           # 调试: 显示候选簇点云

        # ---- 步骤1: 预处理 ----
        self.declare_parameter('min_range', 0.15)                    # 360° 模式: 滤掉车体近距点
        self.declare_parameter('max_range', 1.50)                    # 360° 召回: 建议不超过 3m
        self.declare_parameter('search_full', True)                  # 默认 360°
        self.declare_parameter('search_center_deg', 0.0)
        self.declare_parameter('search_half_deg', 90.0)
        self.declare_parameter('radius_outlier_k', 3)
        self.declare_parameter('radius_outlier_dist', 0.08)
        self.declare_parameter('jump_dist', 0.20)

        # 车身自过滤 (基于 URDF 雷达安装位姿, 滤掉落在车体上的反射点)
        # URDF: lidar1_link (0.365, 0.250, 0.154), lidar2_link (-0.365, -0.251, 0.147)
        self.declare_parameter('lidar1_xy', [0.365, 0.250])
        self.declare_parameter('lidar2_xy', [-0.365, -0.251])
        self.declare_parameter('body_exclusion_radius', 0.15)

        # ---- 步骤2: DBSCAN 聚类 ----
        self.declare_parameter('cluster_dist', 0.10)
        self.declare_parameter('cluster_min_points', 5)

        # ---- 步骤3+4: ICP 模板匹配 ----
        self.declare_parameter('dock_top_w', 0.239)                  # 上底(开口) 30cm
        self.declare_parameter('dock_bottom_w', 0.071)               # 下底(后板) 19cm
        self.declare_parameter('dock_depth', 0.07)                  # 凹槽深度 12cm
        self.declare_parameter('align_rmsd_max', 0.045)             # 360° 初检略放宽
        self.declare_parameter('cluster_w_min', 0.25)               # 簇整体宽度下限
        self.declare_parameter('cluster_w_max', 0.45)               # 簇整体宽度上限
        self.declare_parameter('max_candidates_per_frame', 8)       # 限制每帧 ICP 簇数
        # ---- 形状校验 (降误检: 拒绝直线/墙角/箱体等非梯形物体) ----
        self.declare_parameter('lock_rmsd_max', 0.035)              # 首次锁定(无跟踪)用更严的 RMSD
        self.declare_parameter('fit_point_tol', 0.035)              # 形状校验: 簇点到模板表面的判定距离
        self.declare_parameter('min_cluster_coverage', 0.65)        # 形状校验: 簇点落在模板表面的最小比例
        self.declare_parameter('seg_min_pts', 2)                    # 形状校验: 后板/每条斜边最少真实点数
        self.declare_parameter('notch_clear_margin', 0.03)          # 形状校验: 凹槽内部需无点(内缩裕量)

        # ---- 步骤5: 多帧校验 ----
        self.declare_parameter('stable_frames', 3)                   # 360° 召回快一点
        self.declare_parameter('stable_pose_dist', 0.08)
        self.declare_parameter('max_miss_frame', 2)
        self.declare_parameter('offset_m', 0.05)                    # 触点 = 凹槽中心沿轴偏移
        # 极坐标跟踪容差 (旋转场景, 欧氏距离会失真)
        self.declare_parameter('track_dist_tol', 0.40)
        self.declare_parameter('track_ang_tol_deg', 25.0)

        # 读取参数
        g = lambda n: self.get_parameter(n).value
        self.scan_topic = g('scan_topic')
        self.robot_frame = g('robot_frame')
        self.pose_topic = g('pose_topic')
        self.viz_topic = g('viz_topic')
        self.fit_topic = g('fit_topic')
        self.viz_rate = float(g('viz_rate'))
        self.publish_segments = bool(g('publish_segments'))
        self.min_range = float(g('min_range'))
        self.max_range = float(g('max_range'))
        self.search_full = bool(g('search_full'))
        self.search_center = math.radians(float(g('search_center_deg')))
        self.search_half = math.radians(float(g('search_half_deg')))
        self.r_k = int(g('radius_outlier_k'))
        self.r_dist = float(g('radius_outlier_dist'))
        self.jump_dist = float(g('jump_dist'))
        self.lidar1_xy = np.asarray(g('lidar1_xy'), dtype=np.float64)
        self.lidar2_xy = np.asarray(g('lidar2_xy'), dtype=np.float64)
        self.body_excl_r = float(g('body_exclusion_radius'))
        self.cluster_dist = float(g('cluster_dist'))
        self.cluster_min = int(g('cluster_min_points'))
        self.dock_top_w = float(g('dock_top_w'))
        self.dock_bottom_w = float(g('dock_bottom_w'))
        self.dock_depth = float(g('dock_depth'))
        self.align_rmsd_max = float(g('align_rmsd_max'))
        self.cluster_w_min = float(g('cluster_w_min'))
        self.cluster_w_max = float(g('cluster_w_max'))
        self.max_cands = int(g('max_candidates_per_frame'))
        self.lock_rmsd_max = float(g('lock_rmsd_max'))
        self.fit_point_tol = float(g('fit_point_tol'))
        self.min_coverage = float(g('min_cluster_coverage'))
        self.seg_min_pts = int(g('seg_min_pts'))
        self.notch_margin = float(g('notch_clear_margin'))
        self.stable_n = int(g('stable_frames'))
        self.stable_pd = float(g('stable_pose_dist'))
        self.max_miss = int(g('max_miss_frame'))
        self.offset_m = float(g('offset_m'))
        self.track_dist_tol = float(g('track_dist_tol'))
        self.track_ang_tol = math.radians(float(g('track_ang_tol_deg')))

        # 理想模板
        self.ideal = build_dock_template(self.dock_top_w, self.dock_bottom_w,
                                         self.dock_depth)

        # 状态
        self.latest_scan = None
        self._scan_count = 0
        self._tick_no_scan = 0
        self._tick_empty = 0
        self._tick_diag = 0
        self._log_cnt = 0
        self.miss_counter = 0
        self.history = deque(maxlen=self.stable_n)
        self.tracked_pose = None

        # 接口
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(DockPose, self.pose_topic, 10)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_topic, 10)
        self.fit_pub = self.create_publisher(MarkerArray, self.fit_topic, 10)
        self.create_timer(1.0 / self.viz_rate, self._on_tick)

        self.get_logger().info(
            'dock_viz_360 就绪: 订阅 %s (frame=%s) 360°搜索, 模板 %.0fx%.0fx%.0fcm, '
            'ICP候选<=%d, 稳定=%d, 车身过滤=%.2fm, RMSD<=%.3f(锁定%.3f), '
            '形状校验: tol=%.0fmm cov>%.0f%% seg>=%d点 槽内净空=%.0fmm'
            % (self.scan_topic, self.robot_frame,
               self.dock_top_w * 100, self.dock_bottom_w * 100, self.dock_depth * 100,
               self.max_cands, self.stable_n, self.body_excl_r,
               self.align_rmsd_max, self.lock_rmsd_max,
               self.fit_point_tol * 1000, self.min_coverage * 100,
               self.seg_min_pts, self.notch_margin * 1000))

    # ------------------------------------------------------------------ #
    def _scan_cb(self, msg):
        self.latest_scan = msg
        self._scan_count += 1
        if self._scan_count % 60 == 1:
            self.get_logger().info('[scan] 已收到 %d 帧, 首帧点数=%d'
                                   % (self._scan_count, len(msg.ranges)))

    def _on_tick(self):
        scan = self.latest_scan
        if scan is None:
            self._tick_no_scan += 1
            if self._tick_no_scan % 20 == 1:
                self.get_logger().warn('[卡住?] 尚未收到 %s 数据 (tick=%d)'
                                       % (self.scan_topic, self._tick_no_scan))
            return
        frame = scan.header.frame_id if scan.header.frame_id else self.robot_frame
        marker_stamp = scan.header.stamp
        try:
            pts = self._preprocess(scan)
        except Exception as e:
            self.get_logger().warn('预处理失败: %s' % e)
            return
        if pts.shape[0] < 5:
            self._tick_empty += 1
            if self._tick_empty % 20 == 1:
                self.get_logger().warn('[空] 预处理后点数=%d (<5), 范围/角度/车身过滤过严?'
                                       % pts.shape[0])
            self._publish_invalid(frame=frame)
            return

        # 步骤2: DBSCAN 聚类
        clusters = self._euclidean_clusters(pts)

        # 步骤3+4: 对每簇 ICP 对齐理想模板, 筛选候选
        cands = self._match_docks(clusters)

        self._tick_diag = (self._tick_diag + 1) % 30
        if self._tick_diag == 0:
            self.get_logger().info(
                '[diag] 点=%d 簇=%d 候选=%d' % (pts.shape[0], len(clusters), len(cands)))

        # 帧间跟踪 + 多帧稳定校验
        cand = self._pick_tracked(cands)

        if cand is not None:
            self.miss_counter = 0
            if self.history:
                last = self.history[-1]
                # 极坐标距离 (旋转场景用, 含角度环绕)
                polar_jump = self._polar_dist((cand['x'], cand['y']), (last[0], last[1]))
                if polar_jump > 0.50:
                    self.history.clear()
            self.history.append((cand['x'], cand['y'], cand['theta']))
        else:
            self.miss_counter += 1
            if self.miss_counter > self.max_miss:
                self.history.clear()
                self.tracked_pose = None

        valid = len(self.history) >= self.stable_n
        if valid:
            arr = np.array(self.history)
            px = arr[:, 0].mean(); py = arr[:, 1].mean()
            pth = arr[:, 2].mean()
            # 触点 = 凹槽中心沿轴(朝向机器人)偏移 (axis 已做 180° 消歧)
            axis = self._resolve_axis(px, py, pth)
            contact = np.array([px, py]) + self.offset_m * axis
            self._publish_pose(px, py, pth, contact, valid=True,
                               stable=len(self.history), frame=frame, stamp=marker_stamp)
            self._publish_v_markers(px, py, pth, contact, valid=True,
                                    frame=frame, stamp=marker_stamp)
            self._publish_fit_markers(px, py, pth, valid=True,
                                      frame=frame, stamp=marker_stamp)
            self.get_logger().info('[识别✅] 槽心=(%.2f,%.2f)m 朝向=%.1f° 稳定帧=%d'
                                   % (px, py, math.degrees(pth), len(self.history)))
            self.tracked_pose = (px, py, pth)
        else:
            if cand is not None:
                self._publish_v_markers(cand['x'], cand['y'], cand['theta'],
                                        cand['contact'], valid=False,
                                        frame=frame, stamp=marker_stamp)
                self._publish_fit_markers(cand['x'], cand['y'], cand['theta'],
                                          valid=False, frame=frame, stamp=marker_stamp)
                if self._log_cnt % 5 == 0:
                    self.get_logger().info(
                        '[候选⏳] 槽心=(%.2f,%.2f)m 朝向=%.1f° 稳定=%d/%d rmsd=%.4f cov=%.2f'
                        % (cand['x'], cand['y'], math.degrees(cand['theta']),
                           len(self.history), self.stable_n, cand['rmsd'],
                           cand.get('cov', -1.0)))
            else:
                self._publish_invalid(frame=frame)
                if self.miss_counter > self.max_miss:
                    self._publish_v_markers_clear(frame=frame, stamp=marker_stamp)
                    self._publish_fit_markers_clear(frame=frame, stamp=marker_stamp)
            self._log_cnt += 1

        if self.publish_segments:
            self._publish_cluster_markers(clusters)

    # =================== 步骤1: 预处理 =================== #
    def _preprocess(self, scan: LaserScan):
        ang = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        r = np.asarray(scan.ranges, dtype=np.float64)
        mask = np.isfinite(r) & (r > self.min_range) & (r < self.max_range)
        if not self.search_full:
            d_ang = np.abs(np.arctan2(np.sin(ang - self.search_center),
                                      np.cos(ang - self.search_center)))
            mask &= (d_ang <= self.search_half)
        r = r[mask]; a = ang[mask]
        if r.shape[0] == 0:
            return np.zeros((0, 2))
        xy = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)

        # 车身自过滤: 剔除落在雷达安装点附近 (车体上) 的反射点
        if self.body_excl_r > 0 and xy.shape[0] > 0:
            d1 = np.linalg.norm(xy - self.lidar1_xy, axis=1)
            d2 = np.linalg.norm(xy - self.lidar2_xy, axis=1)
            keep = (d1 > self.body_excl_r) & (d2 > self.body_excl_r)
            xy = xy[keep]
        if xy.shape[0] == 0:
            return np.zeros((0, 2))

        # 排序去跳点 (按极角)
        order = np.argsort(np.arctan2(xy[:, 1], xy[:, 0]))
        xy = xy[order]
        if xy.shape[0] >= 2:
            dr = np.abs(np.diff(np.linalg.norm(xy, axis=1)))
            keep = np.ones(xy.shape[0], dtype=bool)
            keep[1:] &= (dr < self.jump_dist)
            xy = xy[keep]
        if xy.shape[0] == 0:
            return np.zeros((0, 2))

        # 半径离群点
        if xy.shape[0] > 1:
            diff = xy[:, None, :] - xy[None, :, :]
            dist2 = np.sum(diff * diff, axis=2)
            cnt = np.sum(dist2 < (self.r_dist ** 2), axis=1)
            xy = xy[cnt >= self.r_k]
        if xy.shape[0] == 0:
            return np.zeros((0, 2))

        a2 = np.arctan2(xy[:, 1], xy[:, 0])
        xy = xy[np.argsort(a2)]
        return xy

    # =================== 步骤2: DBSCAN 聚类 =================== #
    def _euclidean_clusters(self, pts: np.ndarray):
        n = pts.shape[0]
        if n == 0:
            return []
        if n == 1:
            return [] if self.cluster_min > 1 else [pts]
        diff = pts[:, None, :] - pts[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        eps2 = self.cluster_dist ** 2
        neigh = dist2 < eps2
        cnt = np.sum(neigh, axis=1)
        core = cnt >= self.cluster_min
        labels = np.full(n, -1, dtype=int)
        label = 0
        for i in range(n):
            if labels[i] != -1 or not core[i]:
                continue
            stack = [i]
            labels[i] = label
            while stack:
                j = stack.pop()
                for k in np.where(neigh[j])[0]:
                    if labels[k] == -1:
                        labels[k] = label
                        if core[k]:
                            stack.append(k)
            label += 1
        clusters = []
        for lb in range(label):
            idx = np.where(labels == lb)[0]
            if idx.shape[0] < self.cluster_min:
                continue
            sub = pts[idx]
            ang = np.arctan2(sub[:, 1], sub[:, 0])
            sub = sub[np.argsort(ang)]
            clusters.append(sub)
        return clusters

    # =================== 步骤3+4: ICP 模板匹配 =================== #
    def _match_docks(self, clusters):
        """对每簇做 ICP, 返回所有满足 RMSD 与尺寸约束的候选 (按 ICP 性能预筛)."""
        # 预筛: 簇尺寸, 按点数排序, 取前 max_cands 个给 ICP (防止 360° 下 CPU 爆炸)
        sized = []
        for cl in clusters:
            if cl.shape[0] < self.cluster_min:
                continue
            w_span = self._cluster_span(cl)
            if w_span < self.cluster_w_min or w_span > self.cluster_w_max:
                continue
            sized.append((cl.shape[0], w_span, cl))
        sized.sort(key=lambda t: -t[0])     # 点数多的优先 (更可能是真桩)
        sized = sized[:self.max_cands]

        cands = []
        for _, _, cl in sized:
            c = self._icp_fit(cl)
            if c is not None:
                cands.append(c)
        return cands

    def _cluster_span(self, cl):
        """簇沿最长主轴方向的跨度 (近似整体宽度)."""
        mean = cl.mean(axis=0)
        _, _, vt = np.linalg.svd(cl - mean, full_matrices=False)
        d = vt[0]
        proj = (cl - mean) @ d
        return float(proj.max() - proj.min())

    def _icp_fit(self, cl):
        """对簇 cl 做 ICP, 返回候选 dict 或 None.

        360° 优化: 簇质心 + PCA 主轴作初值, 单次 ICP (align_icp 内部已做 +π 翻转),
        比 dock_viz.py 的"4 初值 + 5 随机扰动"快约 10 倍, 适合每帧多簇.
        """
        centroid = cl.mean(axis=0)
        _, _, vt = np.linalg.svd(cl - centroid, full_matrices=False)
        axis_dir = vt[0]
        init_theta = math.atan2(axis_dir[1], axis_dir[0])

        had_track = self.tracked_pose is not None
        if had_track:
            tx, ty, tth = self.tracked_pose
            # 有跟踪: 仍用上帧位姿作初值 (朝向锁定, 抗 PCA 在近距离的 180° 误判)
            x, y, theta, rmsd = align_icp(
                self.ideal, cl, init=(tx, ty, tth), max_iter=25, min_delta=0.0005)
            # 翻转检测: ICP 结果与上帧相差 > 120° -> 强制 +π
            if self._ang_diff(theta, tth) > 2 * math.pi / 3:
                theta += math.pi
                src_t = _transform(self.ideal, x, y, theta)
                rmsd = _rmsd(src_t, cl)
        else:
            # 首次/失锁后: 用 PCA 主轴作初值
            x, y, theta, rmsd = align_icp(
                self.ideal, cl,
                init=(centroid[0], centroid[1], init_theta),
                max_iter=25, min_delta=0.0005)

        # RMSD 门槛: 首次锁定用更严的阈值, 减少误锁
        rmsd_max = self.align_rmsd_max if had_track else self.lock_rmsd_max
        if rmsd > rmsd_max:
            return None

        # 形状校验: 拒绝碰巧 RMSD 达标的非梯形簇 (直线/墙角/箱体等)
        cov = self._shape_score(cl, x, y, theta)
        if cov is None:
            return None

        axis = np.array([math.cos(theta), math.sin(theta)])
        contact = np.array([x, y]) + self.offset_m * axis
        return {'x': x, 'y': y, 'theta': theta, 'rmsd': rmsd, 'cov': cov,
                'contact': contact}

    def _shape_score(self, cl, x, y, theta):
        """形状校验: 判定簇是否真的是"内凹梯形", 不是则返回 None.

        把簇点变换到模板坐标系 (开口朝 +x, 后板在 x=-depth) 后检查三件事:
          1) 覆盖率: 大部分簇点应落在模板表面附近 (排除杂点很多的大簇);
          2) 三段支撑: 后板与两条斜边每段都必须有真实回波点
             (直线/单面墙/箱体棱边无法同时支撑三段 -> 误检的主要防线);
          3) 凹槽内部为空: 真桩凹槽内无回波, 内部有点说明是实心物体/墙角.
        通过返回覆盖率 (0~1), 不通过返回 None.
        """
        c = math.cos(theta); s = math.sin(theta)
        R = np.array([[c, s], [-s, c]])              # R(-θ): 世界 -> 模板系
        local = (cl - np.array([x, y])) @ R.T
        tol = self.fit_point_tol

        # 1) 覆盖率
        d2t = np.sqrt(((local[:, None, :] - self.ideal[None, :, :]) ** 2)
                      .sum(axis=2)).min(axis=1)
        cov = float((d2t < tol).mean())
        if cov < self.min_coverage:
            return None

        # 2) 三段支撑
        for seg in self._fit_segments():
            d2s = np.sqrt(((local[:, None, :] - seg[None, :, :]) ** 2)
                          .sum(axis=2)).min(axis=1)
            if int((d2s < tol).sum()) < self.seg_min_pts:
                return None

        # 3) 凹槽内部必须空 (梯形区域按 notch_clear_margin 内缩)
        m = self.notch_margin
        xl = local[:, 0]
        t = np.clip((xl + self.dock_depth) / self.dock_depth, 0.0, 1.0)
        hw = (self.dock_bottom_w / 2.0
              + (self.dock_top_w / 2.0 - self.dock_bottom_w / 2.0) * t)
        inside = (xl > -self.dock_depth + m) & (xl < -m) \
                 & (np.abs(local[:, 1]) < hw - m)
        if inside.any():
            return None
        return cov

    @staticmethod
    def _ang_diff(a, b):
        d = (a - b) % (2 * math.pi)
        if d > math.pi:
            d -= 2 * math.pi
        return abs(d)

    @staticmethod
    def _polar_dist(p1, p2):
        """极坐标距离 (含角度环绕), 用于旋转场景的帧间跟踪.

        距离差 + 角度差对应的弧长, 在 r<=2m 内近似欧氏距离但对旋转稳定.
        """
        a1 = math.atan2(p1[1], p1[0])
        a2 = math.atan2(p2[1], p2[0])
        r1 = math.hypot(*p1)
        r2 = math.hypot(*p2)
        d_ang = abs((a1 - a2 + math.pi) % (2 * math.pi) - math.pi)
        return abs(r1 - r2) + d_ang * 0.5 * (r1 + r2)

    # 帧间跟踪: 极坐标匹配 (有 tracked) 或 RMSD 最小 (首次)
    def _pick_tracked(self, cands):
        if not cands:
            return None
        if self.tracked_pose is not None:
            tx, ty, tth = self.tracked_pose
            ta = math.atan2(ty, tx)
            tr = math.hypot(tx, ty)
            best_c = None
            best_score = float('inf')
            for c in cands:
                ca = math.atan2(c['y'], c['x'])
                cr = math.hypot(c['x'], c['y'])
                d_ang = abs((ca - ta + math.pi) % (2 * math.pi) - math.pi)
                d_r = abs(cr - tr)
                if d_ang > self.track_ang_tol or d_r > self.track_dist_tol:
                    continue
                # 归一化评分, 越小越接近上帧
                score = (d_ang / self.track_ang_tol) + (d_r / self.track_dist_tol)
                if score < best_score:
                    best_score = score
                    best_c = c
            if best_c is not None:
                return best_c
            # 跟踪丢失: 保守地返回 None, 让 history 衰减自然清空, 避免误跟
            return None
        # 无 tracked: 用 RMSD 最小作为初始检测
        return min(cands, key=lambda c: c['rmsd'])

    # =================== 180° 朝向消歧 =================== #
    @staticmethod
    def _resolve_axis(px, py, theta):
        """返回指向"机器人侧"的轴单位向量, 消除 ICP 对内凹梯形的 180° 朝向歧义.

        用 apex 指向车原点(-apex)的方向做参考: 若 axis 与该方向夹角 > 90°,
        则翻转 180°, 保证 axis 始终指向车 (从充电桩指向机器人).
        """
        ax = math.cos(theta); ay = math.sin(theta)
        norm = math.hypot(px, py)
        if norm > 1e-6:
            ox, oy = -px / norm, -py / norm
            if (ax * ox + ay * oy) < 0.0:
                ax, ay = -ax, -ay
        return np.array([ax, ay])

    # =================== 发布 =================== #
    def _publish_invalid(self, frame=None):
        msg = DockPose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame if frame else self.robot_frame
        msg.valid = False
        self.pose_pub.publish(msg)

    def _publish_pose(self, px, py, theta, contact, valid, stable,
                      frame=None, stamp=None):
        msg = DockPose()
        msg.header.stamp = stamp if stamp else self.get_clock().now().to_msg()
        msg.header.frame_id = frame if frame else self.robot_frame
        msg.valid = bool(valid)
        msg.apex_x = float(px); msg.apex_y = float(py)
        axis = self._resolve_axis(px, py, theta)
        contact = np.array([px, py]) + self.offset_m * axis
        msg.contact_x = float(contact[0]); msg.contact_y = float(contact[1])
        msg.axis_x = float(axis[0]); msg.axis_y = float(axis[1])
        msg.inner_angle_deg = float(np.degrees(np.pi))
        msg.arm_length = float(self.dock_top_w)
        msg.apex_dist = float(math.hypot(px, py))
        msg.confidence = 1.0
        msg.stable_frames = int(stable)
        self.pose_pub.publish(msg)

    def _publish_v_markers(self, px, py, theta, contact, valid,
                           frame=None, stamp=None):
        ma = MarkerArray()
        stamp = stamp if stamp else self.get_clock().now().to_msg()
        frame = frame if frame else self.robot_frame
        col = ColorRGBA(r=0.1, g=0.5, b=1.0, a=0.95) if valid else \
              ColorRGBA(r=1.0, g=0.8, b=0.2, a=0.8)
        # 用修正后的轴方向 (消除 180° 歧义) 画中轴/轮廓
        axis = self._resolve_axis(px, py, theta)
        c = float(axis[0]); s = float(axis[1])
        # 中轴线 (槽心 -> 朝向)
        center = Marker(); center.header.stamp = stamp; center.header.frame_id = frame
        center.ns = 'v_axis'; center.id = 1; center.type = Marker.LINE_STRIP
        center.action = Marker.ADD; center.scale.x = 0.025
        center.color = ColorRGBA(r=0.1, g=0.9, b=1.0, a=0.95)
        p = Point(); p.x = px; p.y = py; p.z = 0.0
        center.points.append(p)
        p = Point(); p.x = px + 0.2 * c; p.y = py + 0.2 * s; p.z = 0.0
        center.points.append(p)
        ma.markers.append(center)
        # 凹槽矩形轮廓 (开口30cm x 深12cm)
        hw = self.dock_top_w / 2.0; depth = self.dock_depth
        corners = [(0, -hw), (0, hw), (-depth, self.dock_bottom_w/2),
                   (-depth, -self.dock_bottom_w/2)]
        box = Marker(); box.header.stamp = stamp; box.header.frame_id = frame
        box.ns = 'v_edges'; box.id = 0; box.type = Marker.LINE_STRIP
        box.action = Marker.ADD; box.scale.x = 0.03; box.color = col
        for i in range(4):
            x = corners[i][0] * c - corners[i][1] * s + px
            y = corners[i][0] * s + corners[i][1] * c + py
            p = Point(); p.x = x; p.y = y; p.z = 0.0
            box.points.append(p)
        p = Point(); p.x = corners[0][0] * c - corners[0][1] * s + px
        p.y = corners[0][0] * s + corners[0][1] * c + py; p.z = 0.0
        box.points.append(p)
        ma.markers.append(box)
        # 槽心球
        ap = Marker(); ap.header.stamp = stamp; ap.header.frame_id = frame
        ap.ns = 'v_apex'; ap.id = 2; ap.type = Marker.SPHERE
        ap.action = Marker.ADD
        ap.scale.x = 0.06; ap.scale.y = 0.06; ap.scale.z = 0.06
        ap.color = ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.95) if valid else \
                   ColorRGBA(r=1.0, g=0.7, b=0.2, a=0.9)
        ap.pose.position.x = px; ap.pose.position.y = py; ap.pose.position.z = 0.0
        ma.markers.append(ap)
        # 触点球
        cm = Marker(); cm.header.stamp = stamp; cm.header.frame_id = frame
        cm.ns = 'v_contact'; cm.id = 3; cm.type = Marker.SPHERE
        cm.action = Marker.ADD
        cm.scale.x = 0.05; cm.scale.y = 0.05; cm.scale.z = 0.05
        cm.color = ColorRGBA(r=0.2, g=1.0, b=0.4, a=0.95)
        cm.pose.position.x = float(contact[0]); cm.pose.position.y = float(contact[1])
        cm.pose.position.z = 0.0
        ma.markers.append(cm)
        self.viz_pub.publish(ma)

    def _publish_v_markers_clear(self, frame=None, stamp=None):
        ma = MarkerArray()
        stamp = stamp if stamp else self.get_clock().now().to_msg()
        frame = frame if frame else self.robot_frame
        for ns, mid in (('v_edges', 0), ('v_axis', 1), ('v_apex', 2), ('v_contact', 3)):
            m = Marker(); m.header.stamp = stamp; m.header.frame_id = frame
            m.ns = ns; m.id = mid; m.action = Marker.DELETE
            ma.markers.append(m)
        self.viz_pub.publish(ma)

    def _fit_segments(self):
        """理想模板按构建顺序切成 3 段: 后板 / 左斜边 / 右斜边 (拟合轮廓用)."""
        n_back = int(np.sum(np.isclose(self.ideal[:, 0], -self.dock_depth)))
        n_side = (self.ideal.shape[0] - n_back) // 2
        return (self.ideal[:n_back],
                self.ideal[n_back:n_back + n_side],
                self.ideal[n_back + n_side:])

    def _publish_fit_markers(self, px, py, theta, valid, frame=None, stamp=None):
        """ICP 拟合对象: 理想模板经 ICP 位姿变换后的轮廓, 独立话题发布."""
        ma = MarkerArray()
        stamp = stamp if stamp else self.get_clock().now().to_msg()
        frame = frame if frame else self.robot_frame
        col = ColorRGBA(r=0.2, g=1.0, b=0.3, a=0.95) if valid else \
              ColorRGBA(r=1.0, g=0.85, b=0.2, a=0.85)
        for mid, seg in enumerate(self._fit_segments()):
            fitted = _transform(seg, px, py, theta)
            m = Marker(); m.header.stamp = stamp; m.header.frame_id = frame
            m.ns = 'fit'; m.id = mid; m.type = Marker.LINE_STRIP
            m.action = Marker.ADD; m.scale.x = 0.02; m.color = col
            for pt in fitted:
                p = Point(); p.x = float(pt[0]); p.y = float(pt[1]); p.z = 0.0
                m.points.append(p)
            ma.markers.append(m)
        self.fit_pub.publish(ma)

    def _publish_fit_markers_clear(self, frame=None, stamp=None):
        ma = MarkerArray()
        stamp = stamp if stamp else self.get_clock().now().to_msg()
        frame = frame if frame else self.robot_frame
        for mid in range(3):
            m = Marker(); m.header.stamp = stamp; m.header.frame_id = frame
            m.ns = 'fit'; m.id = mid; m.action = Marker.DELETE
            ma.markers.append(m)
        self.fit_pub.publish(ma)

    def _publish_cluster_markers(self, clusters):
        """调试: 显示候选簇点云, 不同簇不同颜色."""
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        frame = self.robot_frame
        palette = [
            (0.0, 1.0, 0.6), (1.0, 0.6, 0.0), (0.6, 0.4, 1.0),
            (1.0, 0.2, 0.6), (0.6, 1.0, 0.0), (0.0, 0.8, 1.0),
            (1.0, 0.9, 0.2), (0.8, 0.3, 1.0),
        ]
        for k, cl in enumerate(clusters):
            m = Marker(); m.header.stamp = stamp; m.header.frame_id = frame
            m.ns = 'dbg_cluster'; m.id = 100 + k; m.type = Marker.POINTS
            m.action = Marker.ADD; m.scale.x = 0.025; m.scale.y = 0.025
            col = palette[k % len(palette)]
            m.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.85)
            for pt in cl:
                pp = Point(); pp.x = float(pt[0]); pp.y = float(pt[1]); pp.z = 0.0
                m.points.append(pp)
            ma.markers.append(m)
        self.viz_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DockViz360()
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
