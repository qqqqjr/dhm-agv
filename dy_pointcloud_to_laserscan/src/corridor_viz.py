#!/usr/bin/env python3
"""
corridor_viz.py  (独立测试工具, 不发布 cmd_vel, 不提供 srv)
-----------------------------------------------------------
订阅 /scan -> 拟合窄道左/右墙线 -> 把结果画到 RViz2:
  - 灰色点云       : /scan 原始有效点
  - 青色点云       : 左墙最终内点
  - 洋红色点云     : 右墙最终内点
  - 红色线段       : 拟合出的左墙线
  - 蓝色线段       : 拟合出的右墙线
  - 绿色线段       : 居中要走的中心线
  - 黄色小球+文字  : 机器人位置 + 横偏 e / 航偏 phi / 余量

核心约束(按你的思路):
  1. 只取前方 180° (-90° ~ +90°)
  2. 按激光角度/距离连续性把前景点分成若干段
  3. 每段做 TLS 直线拟合
  4. 只保留方向接近机器人 x 轴(走廊方向)的段
  5. 左右两段必须互相平行, 才认为是一对墙
  6. 去掉零散短段和角点
"""
import math
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from visualization_msgs.msg import MarkerArray, Marker
from tf2_ros import Buffer, TransformListener


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class CorridorViz(Node):
    def __init__(self):
        super().__init__('corridor_viz')

        # ---- 参数 ----
        self.declare_parameter('scan_topic', '/scan')
        # 默认用相机扫描 frame, 这样 ros2 run 也能直接工作;
        # 且当 robot_frame==/scan 的 frame 时 _scan_to_robot_points 会跳过 TF。
        self.declare_parameter('robot_frame', 'ascamera1')
        self.declare_parameter('viz_topic', 'corridor_viz')
        self.declare_parameter('merged_topic', 'corridor_viz_merged')  # 合并墙诊断独立话题
        self.declare_parameter('viz_rate', 10.0)
        self.declare_parameter('center_topic', 'corridor_center')  # 给跟随用的结构化中心线话题
        self.declare_parameter('max_wall_range', 1.5)     # 只看这么远内的点
        # self.declare_parameter('min_points', 4)           # 一段墙最少点数
        # self.declare_parameter('min_segment_length', 0.05)  # 一段墙最少物理长度 m
        self.declare_parameter('min_points', 5)           # 一段墙最少点数
        self.declare_parameter('min_segment_length', 0.15)  # 一段墙最少物理长度 m
        self.declare_parameter('half_width', 0.20)        # 单侧墙时假定半走廊宽

        # 前方半圆: 默认 -90° ~ +90°
        self.declare_parameter('front_min_deg', -90.0)
        self.declare_parameter('front_max_deg', 90.0)

        # 连贯性分段阈值
        self.declare_parameter('max_angle_gap_deg', 5.0)   # 激光角度连续跳变阈值
        self.declare_parameter('max_range_gap', 0.15)      # 相邻点距离跳变阈值 m

        # 曲率二次分段: 段内若局部方向突变超过此值, 就再切开(防拐角/不同墙被并成一段)
        self.declare_parameter('curvature_split_deg', 18.0)   # 局部方向差阈值 °
        self.declare_parameter('curvature_window', 5)         # 滑动窗口大小(每侧点数)

        # RANSAC 直线拟合: 防 TLS 把跨段不共线点强行拉成一条线
        self.declare_parameter('ransac_iter', 4)             # 迭代次数(窄道墙点基本共线, 少采样即可)
        self.declare_parameter('ransac_inlier_thresh_m', 0.03) # 内点到直线垂距 m
        self.declare_parameter('ransac_min_inlier_ratio', 0.5)  # 至少多少比例才算一堵墙

        # 墙方向约束: 墙应大致平行于机器人 x 轴(走廊方向)
        self.declare_parameter('max_wall_angle_deg', 25.0)      # 单段墙方向偏差
        # self.declare_parameter('max_parallel_diff_deg', 30.0)   # 左右墙方向互差
        self.declare_parameter('max_parallel_diff_deg', 30.0)   # 左右墙方向互差

        # 走廊几何约束
        self.declare_parameter('corridor_width', 0.60)          # 窄道名义宽度 m
        self.declare_parameter('width_tolerance', 0.2)         # 宽度容差 m
        # 中心线纠正系数: 正值把中心线向机器人右侧平移(纠正左偏), 负值向左. 单位 m
        self.declare_parameter('center_bias', 0.0)
        self.declare_parameter('min_forward_x', 0.05)           # 墙段至少要有这么深的 x 向延伸
        self.declare_parameter('max_single_wall_dist', -1.0)    # 单侧墙最大允许距离, -1=自动=corridor_width+width_tolerance

        # 单段侧别约束(防: 一段点同时跨两侧, 被左右都当成候选 -> 互串内点)
        self.declare_parameter('side_judge_gap', 0.20)          # 段 mean.y 与 0 的最小距离, 不足就强制按点数+y 判断侧别
        self.declare_parameter('min_side_purity', 0.98)         # 一段里"属于本侧"的内点比例门槛(按距另一侧墙的垂距判断)
        self.declare_parameter('grow_max_perp_to_other_m', 0.40) # 内点生长时, 到"另一侧墙线"的垂距 < 此值即被当作越界点剔除

        # 时间平滑 / 轨迹保持(治抖动与段间跳变)
        self.declare_parameter('smooth_alpha', 0.4)              # EMA 新值权重(0~1, 越小越平滑)
        self.declare_parameter('max_track_dist', 0.30)           # 与上帧墙线匹配的最大距离 m
        self.declare_parameter('max_miss', 15)                   # 连续丢失多少帧后清空估计

        # 断点墙合并: 把同侧近似共线的分段重新拼成更长的墙
        self.declare_parameter('merge_segments', True)           # 是否合并共线断点墙
        self.declare_parameter('merge_max_phi_deg', 10.0)        # 合并时最大方向差 °
        self.declare_parameter('merge_max_perp_gap_m', 0.05)     # 合并时最大垂距 m
        self.declare_parameter('merge_max_along_gap_m', 0.50)    # 沿墙方向最大断距 m
        # 墙线内点生长: 拟合后把墙线附近原始点收进来重新拟合, 自动延长墙线
        self.declare_parameter('grow_inliers', True)
        self.declare_parameter('grow_inlier_thresh_m', 0.001)     # 点到墙线的最大垂距
        self.declare_parameter('grow_max_gap_m', 0.35)           # 沿墙方向允许桥接的最大断点空隙

        p = lambda n: self.get_parameter(n).value
        self.scan_topic = p('scan_topic')
        self.robot_frame = p('robot_frame')
        self.viz_topic = p('viz_topic')
        self.merged_topic = p('merged_topic')
        self.viz_rate = p('viz_rate')
        self.center_topic = p('center_topic')
        self.max_wall_range = p('max_wall_range')
        self.min_points = p('min_points')
        self.min_segment_length = p('min_segment_length')
        self.half_width = p('half_width')

        self.front_min = math.radians(p('front_min_deg'))
        self.front_max = math.radians(p('front_max_deg'))
        self.max_angle_gap = math.radians(p('max_angle_gap_deg'))
        self.max_range_gap = p('max_range_gap')
        self.curvature_split = math.radians(p('curvature_split_deg'))
        self.curvature_window = int(p('curvature_window'))
        self.ransac_iter = int(p('ransac_iter'))
        self.ransac_inlier_thresh = p('ransac_inlier_thresh_m')
        self.ransac_min_inlier_ratio = p('ransac_min_inlier_ratio')
        self.max_wall_angle = math.radians(p('max_wall_angle_deg'))
        self.max_parallel_diff = math.radians(p('max_parallel_diff_deg'))
        self.corridor_width = p('corridor_width')
        self.width_tolerance = p('width_tolerance')
        self.center_bias = p('center_bias')
        self.min_forward_x = p('min_forward_x')
        self.max_single_wall_dist = p('max_single_wall_dist')
        if self.max_single_wall_dist <= 0.0:
            self.max_single_wall_dist = self.corridor_width + self.width_tolerance
        self.smooth_alpha = p('smooth_alpha')
        self.max_track_dist = p('max_track_dist')
        self.max_miss = int(p('max_miss'))
        self.merge_segments = bool(p('merge_segments'))
        self.merge_max_phi = math.radians(p('merge_max_phi_deg'))
        self.merge_max_perp_gap = p('merge_max_perp_gap_m')
        self.merge_max_along_gap = p('merge_max_along_gap_m')
        self.grow_inliers = bool(p('grow_inliers'))
        self.grow_inlier_thresh = p('grow_inlier_thresh_m')
        self.grow_max_gap = p('grow_max_gap_m')
        self.side_judge_gap = p('side_judge_gap')
        self.min_side_purity = p('min_side_purity')
        self.grow_max_perp_to_other = p('grow_max_perp_to_other_m')
        self.get_logger().info(
            '窄道约束: width=%.2f tol=%.2f max_single=%.2f | smooth=%.2f track=%.2f | merge=%s'
            % (self.corridor_width, self.width_tolerance,
               self.max_single_wall_dist, self.smooth_alpha, self.max_track_dist,
               self.merge_segments))

        # ---- 平滑状态 (对垂足位置做 2D EMA, 保证几何一致不抖) ----
        self.est_foot_l = None; self.est_phi_l = None
        self.est_foot_r = None; self.est_phi_r = None
        self.last_foot_l = None; self.last_foot_r = None
        self.last_wall_l = None; self.last_wall_r = None
        # 对侧墙缓存: 在 _grow_wall_inliers 里抑制本侧吃到对侧点
        self.est_sd_other = {'L': None, 'R': None}
        self.est_n_other = {'L': None, 'R': None}
        self.miss_count = 0

        # ---- 接口 ----
        # 用传感器 QoS(BestEffort)订阅 /scan, 与激光/点云发布端兼容,
        # 避免 RELIABILITY 不匹配导致收不到数据。
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_topic, 10)
        self.merged_pub = self.create_publisher(MarkerArray, self.merged_topic, 10)
        self.center_pub = self.create_publisher(PoseStamped, self.center_topic, 10)

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- 状态 ----
        self._lock = threading.Lock()
        self.latest_scan = None

        self.create_timer(1.0 / self.viz_rate, self._viz_tick)
        self.get_logger().info(
            'corridor_viz 就绪. 监听 %s | 发布 %s' %
            (self.scan_topic, self.viz_topic))

    # ------------------------------------------------------------------ #
    def _scan_cb(self, msg: LaserScan):
        with self._lock:
            self.latest_scan = msg
        # 节流打印: 确认是否收到 scan 及有效点数
        if not getattr(self, '_scan_log_cnt', None):
            self._scan_log_cnt = 0
        self._scan_log_cnt += 1
        if self._scan_log_cnt % 30 == 0:
            valid = sum(1 for r in msg.ranges if math.isfinite(r))
            self.get_logger().info(
                '收到 /scan: frame=%s 总角度=%d 有效点=%d range_min=%.2f range_max=%.2f'
                % (msg.header.frame_id, len(msg.ranges), valid,
                   msg.range_min, msg.range_max))

    def _scan_to_robot_points(self):
        """/scan -> robot_frame, 返回 (Nx2 点云, N 原始角度数组)。"""
        with self._lock:
            scan = self.latest_scan
        if scan is None:
            if not getattr(self, '_scan_none_cnt', None):
                self._scan_none_cnt = 0
            self._scan_none_cnt += 1
            if self._scan_none_cnt % 30 == 1:
                self.get_logger().warn('_scan_to_robot_points: latest_scan 为 None')
            return None, None

        # 若 robot_frame 与 scan 的 frame 相同, 无需 TF 变换, 直接使用点云坐标
        if self.robot_frame == scan.header.frame_id:
            tx, ty, yaw = 0.0, 0.0, 0.0
        else:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.robot_frame, scan.header.frame_id, rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.2))
            except Exception as e:
                self.get_logger().warning('TF 不可用: %s' % e)
                return None, None
            tx, ty = tf.transform.translation.x, tf.transform.translation.y
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)
        c, s = math.cos(yaw), math.sin(yaw)

        rmin = scan.range_min
        rmax = min(scan.range_max, self.max_wall_range)
        pts = []
        angs = []
        n_finite = 0
        n_out_range = 0
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            n_finite += 1
            if r < rmin or r > rmax:
                n_out_range += 1
                continue
            a = scan.angle_min + i * scan.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            rx = c * lx - s * ly + tx
            ry = s * lx + c * ly + ty
            pts.append((rx, ry))
            angs.append(a)
        if not pts:
            if not getattr(self, '_pts_empty_cnt', None):
                self._pts_empty_cnt = 0
            self._pts_empty_cnt += 1
            if self._pts_empty_cnt % 30 == 1:
                self.get_logger().warn(
                    '_scan_to_robot_points: pts为空 frame=%s robot=%s rmin=%.2f rmax=%.2f'
                    ' 有限值=%d 超距=%d robot_frame=%s'
                    % (scan.header.frame_id, self.robot_frame, rmin, rmax,
                       n_finite, n_out_range, self.robot_frame))
            return None, None
        return np.array(pts, dtype=float), np.array(angs, dtype=float)

    @staticmethod
    def _fit_line(pts):
        """全最小二乘直线拟合, 返回 (sd, phi, mean, dirv, n_uv) 或 None。"""
        if len(pts) < 2:
            return None
        mean = pts.mean(axis=0)
        _, _, vt = np.linalg.svd(pts - mean)
        dirv = vt[0]
        if dirv[0] < 0:
            dirv = -dirv
        # 法向量 n_uv 用确定公式: 沿 dirv 方向前进, 指向机器人左侧 (-sin, cos)。
        # 于是 n_uv·mean>0 恒代表墙在机器人左侧, 左右完全对称。
        # (注意: sd = -n_uv·mean, 左侧墙 sd<0; 侧别用 n_uv·mean 判)
        n_uv = np.array([-dirv[1], dirv[0]], dtype=float)
        n_uv = n_uv / np.linalg.norm(n_uv)
        sd = -n_uv.dot(mean)
        phi = math.atan2(dirv[1], dirv[0])
        return sd, phi, mean, np.array([dirv[0], dirv[1]], dtype=float), n_uv

    def _fit_line_ransac(self, pts):
        """RANSAC 直线拟合, 只用内点重新拟合. 返回 (sd, phi, mean, dirv, n_uv, inlier_mask)。
        内点比例 < ransac_min_inlier_ratio 时返回 None, 防止 TLS 把跨段不共线点强行拉一条线。
        """
        n = len(pts)
        if n < max(3, self.min_points):
            return None
        thresh = self.ransac_inlier_thresh
        best_n_inliers = 0
        best_dir_n = None   # (dirv, n_uv, inlier_indices)

        for _ in range(self.ransac_iter):
            i, j = np.random.choice(n, size=2, replace=False)
            d = pts[j] - pts[i]
            if np.linalg.norm(d) < 1e-6:
                continue
            dirv = d / np.linalg.norm(d)
            n_uv = np.array([-dirv[1], dirv[0]], dtype=float)
            perp = np.abs((pts - pts[i]).dot(n_uv))
            inliers = np.where(perp < thresh)[0]
            if len(inliers) > best_n_inliers:
                best_n_inliers = len(inliers)
                best_dir_n = (dirv, n_uv, inliers)
                # 早停: 已经找到几乎完美模型, 不必跑满迭代
                if best_n_inliers / n >= 0.9:
                    break

        if best_dir_n is None or best_n_inliers / n < self.ransac_min_inlier_ratio:
            return None

        # 用最多内点的初值, 然后用这些内点做一次精确 TLS
        dirv, n_uv, inliers = best_dir_n
        inlier_pts = pts[inliers]
        refined = self._fit_line(inlier_pts)
        if refined is None:
            return None
        sd, phi, mean, dirv, n_uv = refined
        # 基于精确拟合重新算内点 mask
        perp = np.abs((pts - mean).dot(n_uv))
        inlier_mask = perp < thresh
        # 再次检查: 精确拟合后的内点比例也必须达标, 防止"先挑内点又被自己骗了"
        if float(inlier_mask.sum()) / n < self.ransac_min_inlier_ratio:
            return None
        return sd, phi, mean, dirv, n_uv, inlier_mask

    def _segment_front(self, pts, angs):
        """前方 180° 过滤 + 按连贯性分段。返回 [(pts_segment, ang_segment), ...]。"""
        if pts is None or len(pts) == 0:
            return []
        # 只保留前方
        mask = (angs >= self.front_min) & (angs <= self.front_max)
        pts = pts[mask]
        angs = angs[mask]
        if len(pts) < self.min_points:
            return []

        # 激光扫描天然按角度有序, 直接按顺序切分
        segs = []
        start = 0
        for i in range(1, len(pts)):
            da = abs(normalize_angle(angs[i] - angs[i - 1]))
            dr = float(np.linalg.norm(pts[i] - pts[i - 1]))
            if da > self.max_angle_gap or dr > self.max_range_gap:
                segs.append((pts[start:i], angs[start:i]))
                start = i
        segs.append((pts[start:], angs[start:]))

        # 曲率二次分段: 即使连续分段里包含两个不同方向的墙(比如一段竖直墙+一段斜向角点),
        # TLS 拟合会把它们强行拉成一条直线. 这里按局部方向突变再切开.
        out = []
        for sp, sa in segs:
            out.extend(self._curvature_split(sp, sa))
        return out

    def _curvature_split(self, seg_pts, seg_angs):
        """对单段按局部方向变化再切分. 用向量化方式算每个点两侧的局部方向差,
        相邻窗口方向差 > curvature_split 即切开. 返回 [(pts, angs), ...]。"""
        n = len(seg_pts)
        w = max(2, self.curvature_window)
        if n < 2 * w + 2:
            return [(seg_pts, seg_angs)]

        # 向量化: 各点前后 w 个点的方向
        # 用 cumsum 模拟滑动窗口端点方向
        # 方向_a[i] = seg_pts[i] - seg_pts[i-w]  (左窗)
        # 方向_b[i] = seg_pts[i+w] - seg_pts[i]  (右窗)
        left_start = np.clip(np.arange(n) - w, 0, n - 1)
        right_end = np.clip(np.arange(n) + w, 0, n - 1)
        va = seg_pts[right_end] - seg_pts  # 右侧窗向量 (i -> i+w)
        vb = seg_pts - seg_pts[left_start]  # 左侧窗向量 (i-w -> i)
        va_n = np.linalg.norm(va, axis=1)
        vb_n = np.linalg.norm(vb, axis=1)
        valid = (va_n > 1e-6) & (vb_n > 1e-6)
        ang_a = np.arctan2(va[:, 1], va[:, 0])
        ang_b = np.arctan2(vb[:, 1], vb[:, 0])
        dphi = np.zeros(n)
        dphi[valid] = np.array([normalize_angle(a - b) for a, b in zip(ang_a[valid], ang_b[valid])])
        dphi[~valid] = 0.0
        split_mask = np.abs(dphi) > self.curvature_split

        # 找出分裂点, 但不要切得太碎(分裂点之间至少 min_points 个点)
        out = []
        start = 0
        for i in range(n):
            if split_mask[i] and (i - start) >= self.min_points:
                out.append((seg_pts[start:i + 1], seg_angs[start:i + 1]))
                start = i + 1
        if n - start >= self.min_points:
            out.append((seg_pts[start:], seg_angs[start:]))
        if not out:
            return [(seg_pts, seg_angs)]
        return out

    def _filter_wall_segments(self, segments):
        """把分段用 RANSAC 拟合成线, 过滤: 点数、长度、方向平行于 x 轴、
        有前方延伸、侧别纯净、内点比例达标。
        返回 (候选墙列表, 诊断列表)。诊断列表元素:
        (ns, idx, p1, p2, color_rgb, reason_str)
        用于在 RViz 里把所有拟合出的段按筛选结果标色。"""
        candidates = []
        diag = []
        for idx, (seg_pts, _) in enumerate(segments):
            npts = len(seg_pts)
            # 先把原始段首尾作为诊断线段(用于没拟合出线时也能显示范围)
            raw_p1 = seg_pts[0]
            raw_p2 = seg_pts[-1]
            if npts < self.min_points:
                self.get_logger().info('seg: n=%d < min_points(%d) 丢弃' % (npts, self.min_points))
                diag.append(('filter_diag', idx, raw_p1, raw_p2, (1.0, 0.6, 0.0),
                             'points<%d' % self.min_points))
                continue
            # 物理长度
            dlen = float(np.linalg.norm(seg_pts[-1] - seg_pts[0]))
            if dlen < self.min_segment_length:
                self.get_logger().info('seg: n=%d len=%.3f < min_len(%.2f) 丢弃'
                                       % (npts, dlen, self.min_segment_length))
                diag.append(('filter_diag', idx, raw_p1, raw_p2, (1.0, 0.6, 0.0),
                             'len<%.2f' % self.min_segment_length))
                continue
            # 必须有足够的前向延伸, 排除纯侧面墙
            xmax = float(seg_pts[:, 0].max())
            if xmax < self.min_forward_x:
                self.get_logger().info('seg: n=%d xmax=%.3f < min_fwd_x(%.2f) 丢弃'
                                       % (npts, xmax, self.min_forward_x))
                diag.append(('filter_diag', idx, raw_p1, raw_p2, (1.0, 0.6, 0.0),
                             'xmax<%.2f' % self.min_forward_x))
                continue
            # RANSAC: 内点占总数比例不够(说明段里两个不共线的东西), 直接丢弃
            fit = self._fit_line_ransac(seg_pts)
            if fit is None:
                self.get_logger().info('seg: n=%d 方向角度太分散 RANSAC失败 丢弃' % npts)
                diag.append(('filter_diag', idx, raw_p1, raw_p2, (1.0, 0.6, 0.0), 'RANSAC'))
                continue
            sd, phi, mean, dirv, n_uv, inlier_mask = fit
            inlier_pts = seg_pts[inlier_mask]
            # 用拟合线端点做诊断线段
            rel = seg_pts - mean
            t = rel.dot(dirv)
            tmin, tmax = float(t.min()), float(t.max())
            fp1 = mean + tmin * dirv
            fp2 = mean + tmax * dirv
            # 墙方向必须接近机器人 x 轴 (phi ~ 0)
            if abs(phi) > self.max_wall_angle:
                self.get_logger().info('seg: n=%d phi=%.1fdeg > max_wall_angle 丢弃'
                                       % (npts, math.degrees(phi)))
                diag.append(('filter_diag', idx, fp1, fp2, (0.0, 0.5, 1.0),
                             'phi=%.1f' % math.degrees(phi)))
                continue
            # 窄道墙不可能离机器人太远(排除侧面大空间远墙)
            if abs(sd) > self.max_single_wall_dist:
                self.get_logger().info('seg: n=%d sd=%.2f > max_single(%.2f) 丢弃'
                                       % (npts, sd, self.max_single_wall_dist))
                diag.append(('filter_diag', idx, fp1, fp2, (1.0, 0.0, 0.0),
                             'sd=%.2f' % sd))
                continue
            # 侧别判定: n_uv 恒指向 dirv 前进方向的左侧(机器人左侧),
            # 故 n_uv·mean>0 表示墙在机器人左侧 -> L; 反之 R。
            # (用 n_uv·mean 判, 不用 mean.y, 因为 mean.y 会被跨侧点污染)
            side = 'L' if n_uv.dot(mean) > 0.0 else 'R'
            if abs(sd) < self.side_judge_gap:
                # sd 太靠近中线, 说明这段点可能跨两侧, 必须 "绝大多数内点"
                # 真的落在该侧才算本侧墙, 否则丢弃(防止左右互串)
                on_side = (inlier_pts[:, 1] > 0.0) if side == 'L' else (inlier_pts[:, 1] < 0.0)
                purity = float(np.mean(on_side))
                if purity < self.min_side_purity:
                    self.get_logger().info('seg: n=%d 侧别纯度=%.2f < %.2f 丢弃'
                                           % (npts, purity, self.min_side_purity))
                    diag.append(('filter_diag', idx, fp1, fp2, (0.5, 0.0, 0.5),
                                 'purity=%.2f' % purity))
                    continue
            candidates.append((sd, phi, mean, dirv, n_uv, inlier_pts, inlier_mask, side))
            self.get_logger().info('seg: n=%d sd=%.2f phi=%.1fdeg side=%s 通过'
                                   % (npts, sd, math.degrees(phi), side))
            diag.append(('filter_diag', idx, fp1, fp2, (0.0, 1.0, 0.0), 'OK'))
        return candidates, diag

    def _merge_wall_segments(self, candidates):
        """合并同侧近似共线的断点墙段。把方向接近、垂距小、沿墙断距不大的段
        拼起来重新拟合, 让墙线越过激光遮挡/反射空洞继续延伸。"""
        if not self.merge_segments or len(candidates) <= 1:
            return candidates

        # 按前进方向 (x) 排序, 只考虑相邻段
        cands = sorted(candidates, key=lambda c: float(c[2][0]))
        merged = []
        i = 0
        n = len(cands)

        while i < n:
            sd, phi, mean, dirv, n_uv, pts, m, side = cands[i]
            combined = pts.copy()
            i += 1

            while i < n:
                sd2, phi2, mean2, dirv2, n_uv2, pts2, m2, side2 = cands[i]

                # 0) 必须同侧: 不同侧的段不能合并
                if side != side2:
                    break

                # 1) 方向近似平行
                if abs(normalize_angle(phi - phi2)) > self.merge_max_phi:
                    break

                # 2) 垂足距离接近 (同一堵墙, 不是对墙)
                perp_gap = abs(float(n_uv.dot(mean2 - mean)))
                if perp_gap > self.merge_max_perp_gap:
                    break

                # 3) 沿墙方向的断开距离不大
                t_comb = (combined - mean).dot(dirv)
                t2 = (pts2 - mean).dot(dirv)
                along_gap = max(t2.min() - t_comb.max(), t_comb.min() - t2.max())
                if along_gap > self.merge_max_along_gap:
                    break

                # 合并并重新拟合
                combined = np.vstack([combined, pts2])
                fit = self._fit_line(combined)
                if fit is not None:
                    sd, phi, mean, dirv, n_uv = fit
                i += 1

            merged.append((sd, phi, mean, dirv, n_uv, combined, np.ones(len(combined), dtype=bool), side))

        return merged

    def _grow_wall_inliers(self, candidates, all_pts, side):
        """断点融合: 反复把"离当前墙点团很近(垂距小)且沿墙方向在 ±grow_max_gap 内"
        的原始点吸收进来重新拟合, 直到遇到超过 grow_max_gap 的大空隙才停。
        这样墙线只向"还有点"的方向延伸, 不会越过空旷区域乱延长。
        额外防护: 若已知另一侧墙线 line_other(=sd_other, n_uv_other),
                  拒绝吸收"离另一侧墙线过近"的点(防止对侧激光打到反光/角点时被本侧吃进来)。"""
        if not self.grow_inliers or all_pts is None or len(all_pts) == 0:
            return candidates

        sd_other = self.est_sd_other.get(side)
        n_other = self.est_n_other.get(side)
        max_perp_other = self.grow_max_perp_to_other
        grow_thresh = self.grow_inlier_thresh

        grown = []
        for sd, phi, mean, dirv, n_uv, inlier_pts, inlier_mask, _s in candidates:
            cur = inlier_pts.copy()
            t = (cur - mean).dot(dirv)
            t_lo, t_hi = float(t.min()), float(t.max())

            while True:
                d = all_pts - mean
                perp = np.abs(d.dot(n_uv))
                proj = d.dot(dirv)
                # 只吸收: 垂距够近 且 沿墙投影落在当前范围 ± grow_max_gap 内
                near = (perp < grow_thresh) & \
                       (proj > t_lo - self.grow_max_gap) & \
                       (proj < t_hi + self.grow_max_gap)
                # 如果有对侧墙线, 把离对侧过近的点也排除(防止对侧回波被吸进来)
                if sd_other is not None and n_other is not None:
                    perp_to_other = np.abs((all_pts).dot(n_other) + sd_other)
                    near = near & (perp_to_other > max_perp_other)
                # 本侧墙线本身在中线的一侧, 吸收点必须与 sd 同号(同侧),
                # 防止生长越过中线吃到对侧点
                signed_perp = (all_pts - mean).dot(n_uv) + sd
                near = near & (np.sign(signed_perp) == np.sign(sd))
                new = all_pts[near]
                if len(new) <= len(cur):
                    break
                cur = new
                fit = self._fit_line(cur)
                if fit is None:
                    break
                sd, phi, mean, dirv, n_uv = fit
                t = (cur - mean).dot(dirv)
                t_lo, t_hi = float(t.min()), float(t.max())

            grown.append((sd, phi, mean, dirv, n_uv, cur, np.ones(len(cur), dtype=bool), _s))
        return grown

    def _wall_segment(self, mean, dirv, pts):
        """按内点 5%-95% 投影画线段。"""
        rel = pts - mean
        t = rel.dot(dirv)
        tmin = float(np.percentile(t, 5))
        tmax = float(np.percentile(t, 95))
        p1 = mean + tmin * dirv
        p2 = mean + tmax * dirv
        mk = lambda v: Point(x=float(v[0]), y=float(v[1]), z=0.0)
        return mk(p1), mk(p2)

    # ------------------------------------------------------------------ #
    def _smooth_wall(self, side, wall):
        """对一侧墙的垂足点 foot 做 2D EMA(几何自洽), phi 也 EMA;
        再由平滑后的 (foot, phi) 重建 sd/dirv/n_uv, 避免 sd/phi 分别
        平滑导致重建 foot 低频晃动。"""
        sd, phi, mean, dirv, n_uv, pts = wall
        foot = -sd * np.array(n_uv, dtype=float)      # 当帧垂足
        a = self.smooth_alpha
        ef = getattr(self, 'est_foot_' + side)
        ep = getattr(self, 'est_phi_' + side)
        nf = foot if ef is None else (a * foot + (1.0 - a) * ef)
        nphi = phi if ep is None else (ep + a * normalize_angle(phi - ep))
        setattr(self, 'est_foot_' + side, nf)
        setattr(self, 'est_phi_' + side, nphi)
        # 由平滑 foot + phi 重建
        nn = np.array([-math.sin(nphi), math.cos(nphi)], dtype=float)
        ndirv = np.array([math.cos(nphi), math.sin(nphi)], dtype=float)
        nsd = -float(nn.dot(nf))
        return (nsd, nphi, np.array(mean, dtype=float), ndirv, nn, pts)

    # ------------------------------------------------------------------ #
    def _viz_tick(self):
        pts, angs = self._scan_to_robot_points()
        ma = MarkerArray()

        # 0) 灰色原始点云
        cloud = Marker()
        cloud.header.frame_id = self.robot_frame
        cloud.ns = 'cloud'; cloud.id = 0
        cloud.type = Marker.POINTS; cloud.action = Marker.ADD
        cloud.scale.x = 0.015; cloud.scale.y = 0.015
        cloud.color.r = 0.7; cloud.color.g = 0.7; cloud.color.b = 0.7
        cloud.color.a = 0.4
        if pts is not None:
            for x, y in pts:
                cloud.points.append(Point(x=float(x), y=float(y), z=0.0))
        ma.markers.append(cloud)

        if pts is None or len(pts) == 0:
            self._publish_center(False)
            self._clear_walls(ma, cloud.header.frame_id)
            self.viz_pub.publish(ma)
            return

        # 前方 180° + 连贯分段 + 墙约束 + 断点合并 + 内点生长
        segments = self._segment_front(pts, angs)
        self.get_logger().info('前方分段数=%d, 总点数=%d'
                               % (len(segments), len(pts)))
        candidates, seg_diag = self._filter_wall_segments(segments)
        merged_cands = self._merge_wall_segments(candidates)
        # 调试: 把合并后的每堵墙画成粗线段, 直观检查断点墙是否被正确拼接,
        # 独立发布到 corridor_viz_merged 话题(和主可视化分开)
        mma = MarkerArray()
        # 先清掉上一帧的调试 marker, 避免候选为空时旧线段残留
        for ns in ('merged_diag', 'merged_dir', 'filter_diag'):
            for mid in range(30):
                m = Marker()
                m.header.frame_id = cloud.header.frame_id
                m.ns = ns; m.id = mid
                m.action = Marker.DELETE
                mma.markers.append(m)
        # 所有拟合段的筛选结果诊断 (filter_diag):
        #   绿=通过候选  红=墙距超限  蓝=方向不对  橙=点数/长度/前方不足  紫=侧别纯度不足
        for i, (ns, _i, p1v, p2v, rgb, reason) in enumerate(seg_diag):
            mma.markers.append(self._line_marker(
                'filter_diag', i, cloud.header.frame_id,
                Point(x=float(p1v[0]), y=float(p1v[1]), z=0.0),
                Point(x=float(p2v[0]), y=float(p2v[1]), z=0.0),
                rgb))
        for i, (sd, phi, mean, dirv, n_uv, mpts, _m, side) in enumerate(merged_cands):
            rel = mpts - mean
            t = rel.dot(dirv)
            lo, hi = float(np.percentile(t, 5)), float(np.percentile(t, 95))
            p1 = mean + lo * dirv
            p2 = mean + hi * dirv
            if side == 'L':
                color = (0.0, 1.0, 0.5)      # 绿青色: 左墙合并诊断
            else:
                color = (1.0, 0.5, 0.0)      # 橙色: 右墙合并诊断
            mma.markers.append(self._line_marker(
                'merged_diag', i, cloud.header.frame_id,
                Point(x=float(p1[0]), y=float(p1[1]), z=0.0),
                Point(x=float(p2[0]), y=float(p2[1]), z=0.0),
                color))
            # 沿墙方向加一个箭头小线, 表示拟合出的方向
            center = (p1 + p2) / 2.0
            tip = center + 0.15 * dirv
            mma.markers.append(self._line_marker(
                'merged_dir', i, cloud.header.frame_id,
                Point(x=float(center[0]), y=float(center[1]), z=0.0),
                Point(x=float(tip[0]), y=float(tip[1]), z=0.0),
                color))
        self.merged_pub.publish(mma)
        candidates = merged_cands
        candidates = self._grow_wall_inliers(candidates, pts, 'L')
        candidates = self._grow_wall_inliers(candidates, pts, 'R')

        # 分左右(用侧别, 不用再次按 y 判断, 避免 mean 被跨侧点拉偏)
        left_cands = [c for c in candidates if c[7] == 'L']
        right_cands = [c for c in candidates if c[7] == 'R']

        # 收集所有满足"宽度 + 平行"的候选配对
        # valid_pairs = []
        # for lc in left_cands:
        #     for rc in right_cands:
        #         if abs(normalize_angle(lc[1] - rc[1])) > self.max_parallel_diff:
        #             continue
        #         phi = (lc[1] + rc[1]) / 2.0
        #         perp = np.array([-math.sin(phi), math.cos(phi)])
        #         foot_l = -lc[0] * lc[4]
        #         foot_r = -rc[0] * rc[4]
        #         width = abs(float(perp.dot(foot_l - foot_r)))
        #         werr = abs(width - self.corridor_width)
        #         if werr < self.width_tolerance:
        #             valid_pairs.append((werr, lc, rc, foot_l, foot_r))
        valid_pairs = []
        all_pair_log = []
        for lc in left_cands:
            for rc in right_cands:
                dphi = abs(normalize_angle(lc[1] - rc[1]))
                phi = (lc[1] + rc[1]) / 2.0
                perp = np.array([-math.sin(phi), math.cos(phi)])
                foot_l = -lc[0] * lc[4]
                foot_r = -rc[0] * rc[4]
                width = abs(float(perp.dot(foot_l - foot_r)))
                werr = abs(width - self.corridor_width)
                ok = (dphi <= self.max_parallel_diff) and (werr < self.width_tolerance)
                all_pair_log.append(
                    'L(sd=%.2f,phi=%.1f)<>R(sd=%.2f,phi=%.1f) dphi=%.1f w=%.2f werr=%.2f %s'
                    % (lc[0], math.degrees(lc[1]), rc[0], math.degrees(rc[1]),
                    math.degrees(dphi), width, werr, 'OK' if ok else 'NO'))
                if not ok:
                    continue
                valid_pairs.append((werr, lc, rc, foot_l, foot_r))

        if left_cands or right_cands:
            self.get_logger().info('配对诊断: L=%d R=%d | %s'
                                   % (len(left_cands), len(right_cands),
                                      ' | '.join(all_pair_log) if all_pair_log else '无配对'))
        fl = None
        fr = None
        fresh = False
        if valid_pairs:
            # 多组都满足宽度时, 优先选与上帧墙线位置最一致的(防段间/左右跳变)
            # 注意: 必须左右上帧都有值才能算一致性, 否则退回"宽度误差最小"
            if self.last_foot_l is not None and self.last_foot_r is not None:
                def _consist(x):
                    return (float(np.linalg.norm(x[3] - self.last_foot_l)) +
                            float(np.linalg.norm(x[4] - self.last_foot_r)))
                best = min(valid_pairs, key=_consist)
            else:
                best = min(valid_pairs, key=lambda x: x[0])
            fl, fr = best[1], best[2]
            self.miss_count = 0
            fresh = True
            # 缓存对侧墙线参数给下一帧 _grow_wall_inliers 用,
            # 防止本侧在生长时把对侧附近点吸进来
            self.est_sd_other['L'] = float(fr[0]); self.est_n_other['L'] = fr[4]
            self.est_sd_other['R'] = float(fl[0]); self.est_n_other['R'] = fl[4]
        else:
            # 本帧无合规配对(含只有单侧墙): 优先复用上一帧估计保持稳定;
            # 若本帧有单侧墙, 也用该侧墙 + half_width 画一条虚拟中心线,
            # 而不是直接清空画面(深度相机窄道经常只有一侧可靠)。
            self.miss_count += 1
            single_side = None
            if left_cands and not right_cands:
                single_side = min(left_cands, key=lambda c: c[0])  # 靠机器人最近
            elif right_cands and not left_cands:
                single_side = min(right_cands, key=lambda c: c[0])
            if single_side is not None:
                fl, fr = (single_side, None) if single_side[7] == 'L' else (None, single_side)
                fresh = True
                self.miss_count = 0
            elif (self.last_wall_l is not None or self.last_wall_r is not None) \
                    and self.miss_count <= self.max_miss:
                fl, fr = self.last_wall_l, self.last_wall_r
                fresh = False
            else:
                self._publish_center(False)
                self._clear_walls(ma, cloud.header.frame_id)
                self.viz_pub.publish(ma)
                return

        if fl is None and fr is None:
            self._publish_center(False)
            self._clear_walls(ma, cloud.header.frame_id)
            self.viz_pub.publish(ma)
            return

        # 时间平滑(EMA): 仅本帧新检测时更新估计; 复用上帧时保持不变
        if fresh:
            if fl is not None:
                fl = self._smooth_wall('l', fl[:6])
                self.last_foot_l = self.est_foot_l
                self.last_wall_l = fl
            if fr is not None:
                fr = self._smooth_wall('r', fr[:6])
                self.last_foot_r = self.est_foot_r
                self.last_wall_r = fr

        # 左墙 (红) + 内点 (青)
        if fl is not None:
            sd_l, phi_l, mean_l, dir_l, n_l, in_l = fl
            p1, p2 = self._wall_segment(mean_l, dir_l, in_l)
            ma.markers.append(self._line_marker(
                'wall_left', 1, cloud.header.frame_id, p1, p2,
                (1.0, 0.2, 0.2)))
            ma.markers.append(self._points_marker(
                'inlier_left', 10, cloud.header.frame_id, in_l,
                (0.0, 1.0, 1.0), 0.45))
            foot_l = -sd_l * n_l             # 修正垂足符号
            distL = abs(sd_l)
        else:
            foot_l = None
            distL = None

        # 右墙 (蓝) + 内点 (洋红)
        if fr is not None:
            sd_r, phi_r, mean_r, dir_r, n_r, in_r = fr
            p1, p2 = self._wall_segment(mean_r, dir_r, in_r)
            ma.markers.append(self._line_marker(
                'wall_right', 2, cloud.header.frame_id, p1, p2,
                (0.2, 0.4, 1.0)))
            ma.markers.append(self._points_marker(
                'inlier_right', 11, cloud.header.frame_id, in_r,
                (1.0, 0.0, 1.0), 0.45))
            foot_r = -sd_r * n_r             # 修正垂足符号
            distR = abs(sd_r)
        else:
            foot_r = None
            distR = None

        # 中心线 (绿): 直接用平滑后的垂足 est_foot(2D EMA), 几何自洽不抖;
        # 单侧缺失时复用该侧上帧 est_foot, 避免中心线贴边墙或跳变。
        draw_foot_l = self.est_foot_l if self.est_foot_l is not None else foot_l
        draw_foot_r = self.est_foot_r if self.est_foot_r is not None else foot_r
        phi_l_use = phi_l if fl is not None else (self.est_phi_l if self.est_phi_l is not None else 0.0)
        phi_r_use = phi_r if fr is not None else (self.est_phi_r if self.est_phi_r is not None else 0.0)

        center_pt = np.array([0.0, 0.0])
        if draw_foot_l is not None and draw_foot_r is not None:
            # 用公共法向 n_perp 求走廊中线: 把两垂足投影到 n_perp,
            # 取它们的有符号距离中点, 再乘 n_perp 得中心点。
            # 这样即使左右墙有小角度差, 中心线也严格在两墙之间, 不偏。
            phi = (phi_l_use + phi_r_use) / 2.0
            n_perp = np.array([-math.sin(phi), math.cos(phi)])
            dl = float(draw_foot_l.dot(n_perp))
            dr = float(draw_foot_r.dot(n_perp))
            center_pt = ((dl + dr) / 2.0) * n_perp
        elif draw_foot_l is not None:
            phi = phi_l_use
            center_pt = draw_foot_l - self.half_width * np.array([-math.sin(phi), math.cos(phi)])
        elif draw_foot_r is not None:
            phi = phi_r_use
            center_pt = draw_foot_r + self.half_width * np.array([-math.sin(phi), math.cos(phi)])

        # 中心线纠正: 把几何中心沿走廊垂直方向平移 center_bias,
        # perp 指向机器人左侧, 因此减去 center_bias*perp 即向右平移(纠正左偏).
        if self.center_bias != 0.0:
            perp_bias = np.array([-math.sin(phi), math.cos(phi)])
            center_pt = center_pt - self.center_bias * perp_bias

        direction = np.array([math.cos(phi), math.sin(phi)])
        reach = 1.5
        if fl is not None:
            reach = max(reach, float(np.abs((in_l - mean_l).dot(direction)).max()) + 0.3)
        if fr is not None:
            reach = max(reach, float(np.abs((in_r - mean_r).dot(direction)).max()) + 0.3)
        c1 = center_pt - reach * direction
        c2 = center_pt + reach * direction
        ma.markers.append(self._line_marker(
            'center', 3, cloud.header.frame_id,
            Point(x=float(c1[0]), y=float(c1[1]), z=0.0),
            Point(x=float(c2[0]), y=float(c2[1]), z=0.0),
            (0.2, 1.0, 0.2)))

        # 机器人位置 (黄点)
        robot = Marker()
        robot.header.frame_id = self.robot_frame
        robot.ns = 'robot'; robot.id = 4
        robot.type = Marker.SPHERE; robot.action = Marker.ADD
        robot.pose.position = Point(x=0.0, y=0.0, z=0.0)
        robot.scale.x = 0.03; robot.scale.y = 0.03; robot.scale.z = 0.03
        robot.color.r = 1.0; robot.color.g = 1.0; robot.color.b = 0.0
        robot.color.a = 1.0
        ma.markers.append(robot)

        perp = np.array([-math.sin(phi), math.cos(phi)])
        e = float(perp.dot(center_pt))
        margin = min(distL if distL is not None else float('inf'),
                     distR if distR is not None else float('inf'))
        margin = margin if math.isfinite(margin) else -1.0

        txt = Marker()
        txt.header.frame_id = self.robot_frame
        txt.ns = 'info'; txt.id = 5
        txt.type = Marker.TEXT_VIEW_FACING; txt.action = Marker.ADD
        txt.pose.position = Point(x=0.0, y=0.0, z=0.25)
        txt.scale.z = 0.12
        txt.color.r = 1.0; txt.color.g = 1.0; txt.color.b = 1.0
        txt.color.a = 1.0
        txt.text = ('e=%.3f m  phi=%.1f deg\nleft=%.3f  right=%.3f  margin=%.3f'
                    % (e, math.degrees(phi),
                       distL if distL is not None else -1.0,
                       distR if distR is not None else -1.0,
                       margin))
        ma.markers.append(txt)

        # 调试: 打印所有候选墙, 方便看为什么落选
        cand_info = []
        for sd, phi, mean, _, _, _, _, side in candidates:
            cand_info.append('%s(sd=%.2f,y=%.2f,phi=%.1f)' %
                             (side, sd, mean[1], math.degrees(phi)))
        self.get_logger().info(
            'e=%.3f phi=%.1f deg | left=%s right=%s margin=%.3f | candidates=%d: %s'
            % (e, math.degrees(phi),
               '%.3f' % distL if distL is not None else 'NA',
               '%.3f' % distR if distR is not None else 'NA', margin,
               len(candidates), ' '.join(cand_info)))

        # 发布给跟随节点用的结构化中心线
        self._publish_center(True, e, phi,
                             float(center_pt[0]), float(center_pt[1]),
                             distL if distL is not None else -1.0,
                             distR if distR is not None else -1.0,
                             margin)
        self.viz_pub.publish(ma)

    # ------------------------------------------------------------------ #
    @staticmethod
    def _line_marker(ns, mid, frame, p1, p2, color):
        m = Marker()
        m.header.frame_id = frame
        m.ns = ns; m.id = mid
        m.type = Marker.LINE_STRIP; m.action = Marker.ADD
        m.scale.x = 0.008
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 0.95
        m.points = [p1, p2]
        return m

    @staticmethod
    def _points_marker(ns, mid, frame, pts, color, alpha=0.8):
        m = Marker()
        m.header.frame_id = frame
        m.ns = ns; m.id = mid
        m.type = Marker.POINTS; m.action = Marker.ADD
        m.scale.x = 0.015; m.scale.y = 0.015
        m.color.r, m.color.g, m.color.b = color
        m.color.a = alpha
        for x, y in pts:
            m.points.append(Point(x=float(x), y=float(y), z=0.0))
        return m

    def _publish_center(self, valid, e=0.0, phi=0.0, cx=0.0, cy=0.0,
                        distL=-1.0, distR=-1.0, margin=-1.0):
        """发布给跟随节点用的中心线, 用标准 PoseStamped(不依赖自定义消息)。
        约定:
          - pose.position = 中心线上起点(机器人前方 center_x/center_y 处)
          - pose.orientation = yaw=phi (走廊方向)
          - 其余量(dist_l/dist_r/margin/e)写入 header.frame_id 不方便,
            故改用标准字段 + 双保险: 仍保留 Marker 可视化,
            并把有效与否反映在 marker 是否发布上。
        """
        m = PoseStamped()
        m.header.frame_id = self.robot_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x = float(cx)
        m.pose.position.y = float(cy)
        m.pose.position.z = 0.0
        # yaw = phi 转四元数
        m.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=float(math.sin(phi / 2.0)), w=float(math.cos(phi / 2.0)))
        self.center_pub.publish(m)

    def _clear_walls(self, ma, frame):
        for ns, mid in (('wall_left', 1), ('wall_right', 2),
                        ('center', 3), ('robot', 4), ('info', 5),
                        ('inlier_left', 10), ('inlier_right', 11)):
            m = Marker()
            m.header.frame_id = frame
            m.ns = ns; m.id = mid
            m.action = Marker.DELETE
            ma.markers.append(m)


def main(args=None):
    rclpy.init(args=args)
    node = CorridorViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
