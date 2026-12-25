#!/usr/bin/env python3
"""
auto_dock_vision / dock_viz.py  (内凹梯形充电桩识别 -- 仅感知, 不发控制)

识别方法: 借鉴开源 lidar_auto_docking (fetch_open_auto_dock) 的 ICP 模板匹配思路.
  1) 预处理: 范围裁剪 + 极坐标转笛卡尔 + 半径离群点滤波 + 跳跃点剔除
  2) 欧式聚类 (标准 2D DBSCAN, 纯笛卡尔空间)
  3) 对每个簇用"内凹梯形"理想模板做 ICP 对齐 (PCA 初对齐 + SVD 迭代 + RMSD)
  4) RMSD < 阈值 && 簇尺寸合理 -> 合法候选
  5) 帧间跟踪 + 多帧稳定校验 -> 输出 DockPose
  6) RViz MarkerArray 可视化 (两翼/中轴/顶点/触点)

充电桩尺寸 (用户提供):
  上底(开口) 30cm, 下底(后板) 19cm, 凹槽深度 12cm, 两侧边长 ~17cm, 内凹梯形.

运行:
  ros2 run auto_dock_vision dock_viz.py
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from auto_dock_vision.msg import DockPose


# ==================================================================== #
#  内凹梯形理想模板 + 2D ICP  (借鉴 lidar_auto_docking / icp_2d.cpp)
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
    # 距离矩阵 source x target
    d2 = ((source[:, None, :] - target[None, :, :]) ** 2).sum(axis=2)
    if d2.size == 0:
        return None
    best = np.argmin(d2, axis=1)
    best_d2 = d2[np.arange(len(source)), best]
    if not (best_d2 < max_d2).any():
        return None   # 完全没有近邻 -> 退化
    return target[best]


def _align_pca(source, target, tx, ty, theta):
    """PCA 初对齐: 用协方差主轴对齐主方向, 质心对齐平移."""
    src_t = _transform(source, tx, ty, theta)
    cs = src_t.mean(axis=0)
    ct = target.mean(axis=0)
    tx += ct[0] - cs[0]
    ty += ct[1] - cs[1]
    # 主轴 (最大方差方向)
    _, _, vt_s = np.linalg.svd(src_t - cs, full_matrices=False)
    _, _, vt_t = np.linalg.svd(target - ct, full_matrices=False)
    a_s = vt_s[0]; a_t = vt_t[0]
    th_s = math.atan2(a_s[1], a_s[0])
    th_t = math.atan2(a_t[1], a_t[0])
    dth = th_t - th_s
    # 保证朝向一致(相差超过 90° 翻转)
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
    # 去质心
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
    # 旋转后的平移更新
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
class DockViz(Node):
    def __init__(self):
        super().__init__('dock_viz')

        # ---- IO ----
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('pose_topic', 'dock_pose')
        self.declare_parameter('viz_topic', 'dock_viz')
        self.declare_parameter('viz_rate', 10.0)
        self.declare_parameter('publish_segments', False)   # 是否显示候选簇点云(调试)

        # ---- 步骤1: 预处理 ----
        self.declare_parameter('min_range', 0.30)
        self.declare_parameter('max_range', 4.00)
        self.declare_parameter('search_full', False)
        self.declare_parameter('search_center_deg', 0.0)   # 0=正前,180=正后 (雷达已换到前面)
        self.declare_parameter('search_half_deg', 90.0)
        self.declare_parameter('radius_outlier_k', 3)
        self.declare_parameter('radius_outlier_dist', 0.08)
        self.declare_parameter('jump_dist', 0.20)

        # ---- 步骤2: 欧式聚类 (DBSCAN) ----
        self.declare_parameter('cluster_dist', 0.10)
        self.declare_parameter('cluster_min_points', 5)

        # ---- 步骤3+4: ICP 模板匹配 ----
        self.declare_parameter('dock_top_w', 0.30)      # 上底(开口) 30cm
        self.declare_parameter('dock_bottom_w', 0.19)   # 下底(后板) 19cm
        self.declare_parameter('dock_depth', 0.12)      # 凹槽深度 12cm
        self.declare_parameter('align_rmsd_max', 0.04)# ICP 对齐误差阈值(RMSD)*
        self.declare_parameter('cluster_w_min', 0.25)   # 簇整体宽度下限(米)
        self.declare_parameter('cluster_w_max', 0.45)   # 簇整体宽度上限(米)
        self.declare_parameter('max_align_tries', 4)    # ICP 多初值尝试次数(抗局部极小)

        # ---- 步骤5: 多帧校验 ----
        self.declare_parameter('stable_frames', 4)
        self.declare_parameter('stable_pose_dist', 0.06)
        self.declare_parameter('max_miss_frame', 2)
        self.declare_parameter('offset_m', 0.05)        # 触点 = 凹槽中心沿轴偏移

        # 读取参数值
        g = lambda n: self.get_parameter(n).value
        self.scan_topic = g('scan_topic')
        self.robot_frame = g('robot_frame')
        self.pose_topic = g('pose_topic')
        self.viz_topic = g('viz_topic')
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
        self.cluster_dist = float(g('cluster_dist'))
        self.cluster_min = int(g('cluster_min_points'))
        self.dock_top_w = float(g('dock_top_w'))
        self.dock_bottom_w = float(g('dock_bottom_w'))
        self.dock_depth = float(g('dock_depth'))
        self.align_rmsd_max = float(g('align_rmsd_max'))
        self.cluster_w_min = float(g('cluster_w_min'))
        self.cluster_w_max = float(g('cluster_w_max'))
        self.max_align_tries = int(g('max_align_tries'))
        self.stable_n = int(g('stable_frames'))
        self.stable_pd = float(g('stable_pose_dist'))
        self.max_miss = int(g('max_miss_frame'))
        self.offset_m = float(g('offset_m'))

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
        self.history = deque(maxlen=self.stable_n)   # 存 (x,y,theta) 稳定帧
        self.tracked_pose = None                     # 上一轮稳定位姿
        self.track_max_dist = 0.30                   # 帧间匹配距离阈值

        # 接口
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_cb, 10)
        self.get_logger().info('订阅 scan=%s, frame=%s (Rviz Fixed Frame 需匹配)'
                               % (self.scan_topic, self.robot_frame))
        self.pose_pub = self.create_publisher(DockPose, self.pose_topic, 10)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_topic, 10)
        self.create_timer(1.0 / self.viz_rate, self._on_tick)

        if self.search_full:
            self.get_logger().info('dock_viz 就绪(ICP模板): 搜索=360°')
        else:
            self.get_logger().info(
                'dock_viz 就绪(ICP模板): 搜索=中心%.0f°±%.0f° (%.0f°)'
                % (math.degrees(self.search_center), math.degrees(self.search_half),
                   2 * math.degrees(self.search_half)))
        self.get_logger().info('理想模板: 开口%.0fcm 下底%.0fcm 深%.0fcm 点数=%d, RMSD阈值=%.3fm'
                               % (self.dock_top_w * 100, self.dock_bottom_w * 100,
                                  self.dock_depth * 100, self.ideal.shape[0],
                                  self.align_rmsd_max))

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
                self.get_logger().warn('[卡住?] 尚未收到任何 /scan 数据 (tick=%d)'
                                       % self._tick_no_scan)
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
                self.get_logger().warn('[空] 预处理后点数=%d (<5), 可能范围/角度裁剪过严'
                                       % pts.shape[0])
            self._publish_segments_markers([])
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
                jump = math.hypot(cand['x'] - last[0], cand['y'] - last[1])
                if jump > 0.25:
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
            self.get_logger().info('[识别✅] 槽心=(%.2f,%.2f)m 朝向=%.1f° 稳定帧=%d'
                                   % (px, py, math.degrees(pth), len(self.history)))
            self.tracked_pose = (px, py, pth)
        else:
            if cand is not None:
                self._publish_v_markers(cand['x'], cand['y'], cand['theta'],
                                        cand['contact'], valid=False,
                                        frame=frame, stamp=marker_stamp)
                if self._log_cnt % 5 == 0:
                    self.get_logger().info(
                        '[候选⏳] 槽心=(%.2f,%.2f)m 朝向=%.1f° 稳定=%d/%d rmsd=%.4f'
                        % (cand['x'], cand['y'], math.degrees(cand['theta']),
                           len(self.history), self.stable_n, cand['rmsd']))
            else:
                self._publish_invalid(frame=frame)
                if self.miss_counter > self.max_miss:
                    self._publish_v_markers_clear(frame=frame, stamp=marker_stamp)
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

        order = np.argsort(a)
        xy = xy[order]; a = a[order]
        dr = np.abs(np.diff(np.linalg.norm(xy, axis=1)))
        keep = np.ones(xy.shape[0], dtype=bool)
        keep[1:] &= (dr < self.jump_dist)
        xy = xy[keep]

        if xy.shape[0] > 0:
            diff = xy[:, None, :] - xy[None, :, :]
            dist2 = np.sum(diff * diff, axis=2)
            cnt = np.sum(dist2 < (self.r_dist ** 2), axis=1)
            xy = xy[cnt >= self.r_k]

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
        """对每簇做 ICP, 返回所有满足 RMSD 与尺寸约束的候选."""
        cands = []
        for cl in clusters:
            if cl.shape[0] < self.cluster_min:
                continue
            # 簇整体宽度粗筛 (沿主轴跨度)
            w_span = self._cluster_span(cl)
            if w_span < self.cluster_w_min or w_span > self.cluster_w_max:
                continue
            c = self._icp_fit(cl, w_span)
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

    def _icp_fit(self, cl, w_span):
        """对簇 cl 做 ICP 对齐理想模板, 返回候选 dict 或 None.

        借鉴 lidar_auto_docking / fit():
        - 有 tracked_pose 时, 用它作 ICP 初始 (x, y, theta), 避免从 0/π 重新猜
        - ICP 后, 若结果朝向与初始相差 > 2π/3 (120°), 视为翻转, 强制 +π
        - 簇太窄 (w_span < 0.375m, 离桩很近只见局部) 时, 朝向不可靠, 直接用上帧朝向
        - 无 tracked_pose 时 (首次检测), 用簇质心 + 多个初始 theta 尝试, 取最小 RMSD
        """
        init_x, init_y, init_th = None, None, None
        use_tracked_init = self.tracked_pose is not None
        if use_tracked_init:
            init_x, init_y, init_th = self.tracked_pose
        else:
            centroid = cl.mean(axis=0)
            init_x, init_y = centroid[0], centroid[1]

        # 朝向太近时 (lidar 已几乎贴到 dock), 信任上帧朝向不重算
        if use_tracked_init and w_span < 0.375:
            theta = init_th
            x, y = init_x, init_y
            rmsd = 0.0
        else:
            best = None
            if use_tracked_init:
                # 用上帧位姿作初始, 单次 ICP (朝向锚定, 不会乱翻)
                x, y, theta, rmsd = align_icp(self.ideal, cl,
                                              init=(init_x, init_y, init_th),
                                              max_iter=25, min_delta=0.0005)
                best = {'x': x, 'y': y, 'theta': theta, 'rmsd': rmsd}
                # 翻转检测: ICP 结果与初始相差 > 120° -> 强制 +π
                if self._ang_diff(theta, init_th) > 2 * math.pi / 3:
                    best['theta'] = theta + math.pi
                # 随机扰动重试 (开源做法, 抗局部极小)
                for _ in range(5):
                    dx = (0.75 / 100.0) * (2 * (np.random.rand() - 0.5)) * 5
                    dy = (0.75 / 100.0) * (2 * (np.random.rand() - 0.5)) * 5
                    dt = (0.28 / 100.0) * (2 * (np.random.rand() - 0.5)) * 5
                    xt = x + dx; yt = y + dy; tht = theta + dt
                    x2, y2, th2, r2 = align_icp(self.ideal, cl,
                                                  init=(xt, yt, tht),
                                                  max_iter=25, min_delta=0.0005)
                    if self._ang_diff(th2, init_th) > 2 * math.pi / 3:
                        th2 += math.pi
                    if r2 < best['rmsd']:
                        best = {'x': x2, 'y': y2, 'theta': th2, 'rmsd': r2}
            else:
                # 首次检测: 多个初始朝向, 取最小 RMSD
                for k in range(self.max_align_tries):
                    init_theta = k * (math.pi / self.max_align_tries)
                    x, y, theta, rmsd = align_icp(
                        self.ideal, cl,
                        init=(init_x, init_y, init_theta),
                        max_iter=25, min_delta=0.0005)
                    if best is None or rmsd < best['rmsd']:
                        best = {'x': x, 'y': y, 'theta': theta, 'rmsd': rmsd}
            if best is None:
                return None
            if best['rmsd'] > self.align_rmsd_max:
                return None
            x, y, theta, rmsd = best['x'], best['y'], best['theta'], best['rmsd']

        axis = np.array([math.cos(theta), math.sin(theta)])
        contact = np.array([x, y]) + self.offset_m * axis
        return {'x': x, 'y': y, 'theta': theta, 'rmsd': rmsd, 'contact': contact}

    @staticmethod
    def _ang_diff(a, b):
        d = (a - b) % (2 * math.pi)
        if d > math.pi:
            d -= 2 * math.pi
        return abs(d)

    # 帧间跟踪: 优先锁定上帧目标
    def _pick_tracked(self, cands):
        if not cands:
            return None
        if self.tracked_pose is not None:
            tx, ty, _ = self.tracked_pose
            best_c = None
            best_d = float('inf')
            for c in cands:
                d = math.hypot(c['x'] - tx, c['y'] - ty)
                if d < best_d:
                    best_d = d
                    best_c = c
            if best_d <= self.track_max_dist:
                return best_c
        return min(cands, key=lambda c: c['rmsd'])

    # =================== 发布 =================== #
    @staticmethod
    def _resolve_axis(px, py, theta):
        """返回指向"机器人侧"的轴单位向量, 消除 ICP 对内凹梯形的 180° 朝向歧义.

        用 apex 指向车原点(-apex)的方向做参考: 若 axis 与该方向夹角 > 90°,
        则翻转 180°, 保证 axis 始终指向车 (从充电桩指向机器人).
        """
        ax = math.cos(theta); ay = math.sin(theta)
        norm = math.hypot(px, py)
        if norm > 1e-6:
            ox, oy = -px / norm, -py / norm   # 顶点 -> 车原点 方向
            if (ax * ox + ay * oy) < 0.0:      # 背离车 -> 翻转
                ax, ay = -ax, -ay
        return np.array([ax, ay])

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
        # 顶点 = 凹槽中心(模板原点)
        msg.apex_x = float(px); msg.apex_y = float(py)
        # 轴方向 = 顶点 -> 机器人侧 (已消 180° 歧义)
        axis = self._resolve_axis(px, py, theta)
        # 触点 = 凹槽中心沿修正后的轴偏移 (与对外发布一致)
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
        # 轮廓点(旋转): 开口两端 + 后板两端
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

    def _publish_segments_markers(self, segs):
        """占位: 与旧接口兼容, 空列表即清空."""
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        frame = self.robot_frame
        for k in range(100, 300):
            m = Marker(); m.header.stamp = stamp; m.header.frame_id = frame
            m.ns = 'dbg_cluster'; m.id = k; m.action = Marker.DELETE
            ma.markers.append(m)
        self.viz_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DockViz()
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
