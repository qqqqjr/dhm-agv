#!/usr/bin/env python3
"""
corridor_viz.py  (独立测试工具, 不发布 cmd_vel, 不提供 srv)
-----------------------------------------------------------
订阅 /scan -> 拟合窄道左/右墙线 -> 把结果画到 RViz2:
  - 灰色点云       : /scan 原始有效点
  - 橙色点云       : 相机伪激光点 (camera_scan_enable=true 时, 仅调试用)
  - 琥珀/紫色线段  : 只用相机点拟合的左/右墙线 (show_camera_walls, 调试对比用)
  - 青色点云       : 左墙最终内点
  - 洋红色点云     : 右墙最终内点
  - 红色线段       : 拟合出的左墙线
  - 蓝色线段       : 拟合出的右墙线
  - 绿色线段       : 居中要走的中心线
  - 黄色小球+文字  : 机器人位置 + 横偏 e / 航偏 phi / 余量

中心线持久化:
  persist_center=true 时, 即使走出窄道、墙检测丢失, 最后一条有效的中心线
  marker 仍会保留在 RViz 中(默认转换到 odom 帧); 结构化 CorridorCenter 话题
  仍按原逻辑发布 valid=false, 不影响前进控制节点的丢失判定。

相机融合 (补侧边雷达盲区):
  camera_scan_enable=true 时额外订阅 camera_scan_topic (默认 /scan_camera,
  由 ascamera 深度点云经 dy_pointcloud_to_laserscan 转出), 变换到 robot_frame
  后与主雷达点集合并, 统一走下方分段/拟合流程。角度一律取机器人系 atan2,
  保证多传感器前方角域与角度连续分段标准一致。
  输入源由 lidar_scan_enable / camera_scan_enable 两个开关组合选择
  (全开=融合, 只开一个=单源, 全关=空跑发 valid=false); 已开启的某路
  超时 (camera_stale_sec) 或 TF/外参不可用时该路自动缺席, 另一路照常。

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
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
from visualization_msgs.msg import MarkerArray, Marker
from tf2_ros import Buffer, TransformListener
from corridor_nav.msg import CorridorCenter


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
        self.declare_parameter('lidar_scan_enable', True)  # 主雷达输入开关, 与 camera_scan_enable 组合选输入源
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('viz_topic', 'corridor_viz')
        self.declare_parameter('viz_rate', 10.0)
        self.declare_parameter('center_topic', 'corridor_center')  # 给跟随用的结构化中心线话题
        self.declare_parameter('stop_topic', 'corridor_viz_stop')  # 编排服务的退出指令 (Bool, 仅 quit/服务关闭时下发, 与任务 stop 话题隔离)
        self.declare_parameter('max_wall_range', 3.0)     # 只看这么远内的点
        self.declare_parameter('min_points', 6)           # 一段墙最少点数
        self.declare_parameter('min_segment_length', 0.15)  # 一段墙最少物理长度 m
        self.declare_parameter('half_width', 0.20)        # 60 cm 通道的半宽

        # 全向检测: 默认 -180° ~ +180° (360° 合并雷达, 需能检测任意方向的窄道)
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
        self.declare_parameter('ransac_min_inlier_ratio', 0.65) # 至少多少比例才算一堵墙

        # 墙方向约束: 墙应大致平行于机器人 x 轴(走廊方向)
        self.declare_parameter('max_wall_angle_deg', 30.0)      # 单段墙方向偏差
        self.declare_parameter('max_parallel_diff_deg', 15.0)   # 左右墙方向互差

        # 走廊几何约束
        self.declare_parameter('corridor_width', 0.60)          # 窄道名义宽度 m
        self.declare_parameter('width_tolerance', 0.30)         # 宽度容差 m # mod for 0.15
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

        # 中心线 marker 持久化: 走出窄道后仍保留已生成的中线, 供 RViz 参考/倒车参照
        self.declare_parameter('persist_center', True)           # 检测丢失后是否不清除中心线 marker
        self.declare_parameter('persist_frame', 'odom')          # 持久化目标帧; TF 不可用时退化到 base_link

        # 相机融合: 把深度相机转出的伪激光合并进主雷达点集, 补侧边雷达看不到的墙
        self.declare_parameter('camera_scan_enable', True)       # 总开关(默认开, 无相机时自动退化纯雷达)
        self.declare_parameter('camera_scan_topic', '/scan_camera')
        self.declare_parameter('camera_stale_sec', 1.5)          # 相机帧超过该时长即缺席(实测1.5s较准, 覆盖相机链路延迟)
        # 外参默认取 apriltag_ros/config/apriltag_localizer.yaml 的实测安装值:
        #   cam_x=0.43 cam_y=0.0 (cam_z=0.40 是高度, dy 转 scan 时已用高度过滤处理, 2D 用不上)
        # 该 yaml 的 roll/pitch/yaw=-90/0/-90 只是 ROS 光学帧标准姿态(前视水平),
        # dy 转出 /scan_camera 时已是雷达角度约定(前向0°, 左正右负), 故这里 yaw=0。
        # camera_use_tf=false: 直接用下面静态外参, 不依赖 ascamera1 的 TF(系统里大概率没有)
        self.declare_parameter('camera_use_tf', False)
        self.declare_parameter('camera_x', 0.43)                 # 相机在 robot_frame 下的静态外参
        self.declare_parameter('camera_y', 0.0)
        self.declare_parameter('camera_yaw_deg', 0.0)
        self.declare_parameter('show_camera_points', True)       # RViz 里单独显示相机点(橙色)
        self.declare_parameter('show_camera_walls', True)        # 相机点单独拟合的墙线(琥珀/紫, 调试对比用)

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
        self.lidar_scan_enable = bool(p('lidar_scan_enable'))
        self.robot_frame = p('robot_frame')
        self.viz_topic = p('viz_topic')
        self.viz_rate = p('viz_rate')
        self.center_topic = p('center_topic')
        self.stop_topic = p('stop_topic')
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
        self.persist_center = bool(p('persist_center'))
        self.persist_frame = str(p('persist_frame'))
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
        self.camera_scan_enable = bool(p('camera_scan_enable'))
        self.camera_scan_topic = p('camera_scan_topic')
        self.camera_stale_sec = p('camera_stale_sec')
        self.camera_use_tf = bool(p('camera_use_tf'))
        self.camera_x = p('camera_x')
        self.camera_y = p('camera_y')
        self.camera_yaw = math.radians(p('camera_yaw_deg'))
        self.show_camera_points = bool(p('show_camera_points'))
        self.show_camera_walls = bool(p('show_camera_walls'))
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
        # 持久化中心线 marker: 检测丢失后仍保留, 已转换到 persist_frame
        self._persist_center_marker = None

        # ---- 接口 ----
        self.scan_sub = None
        if self.lidar_scan_enable:
            self.scan_sub = self.create_subscription(
                LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.cam_scan_sub = None
        if self.camera_scan_enable:
            self.cam_scan_sub = self.create_subscription(
                LaserScan, self.camera_scan_topic,
                self._cam_cb, qos_profile_sensor_data)
        self.stop_sub = self.create_subscription(
            Bool, self.stop_topic, self._stop_cb, 10)
        self.viz_pub = self.create_publisher(MarkerArray, self.viz_topic, 10)
        self.center_pub = self.create_publisher(CorridorCenter, self.center_topic, 10)

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- 状态 ----
        self._lock = threading.Lock()
        self.latest_scan = None
        self.latest_cam_scan = None
        self._last_diag_log = {}
        self.shutdown_requested = False  # 收到编排服务退出指令后置位, 由 main 安全退出

        self.create_timer(1.0 / self.viz_rate, self._viz_tick)
        self.get_logger().info(
            'corridor_viz 就绪. 发布 %s | 雷达=%s(%s) 相机=%s(%s)' %
            (self.viz_topic, self.lidar_scan_enable, self.scan_topic,
             self.camera_scan_enable, self.camera_scan_topic))

    # ------------------------------------------------------------------ #
    def _scan_cb(self, msg: LaserScan):
        with self._lock:
            self.latest_scan = msg

    def _cam_cb(self, msg: LaserScan):
        with self._lock:
            self.latest_cam_scan = msg

    def _stop_cb(self, msg: Bool):
        """编排服务的退出指令: 置退出标志, 由 main 的 spin 循环安全退出。
        走 ROS 通道而非进程信号, 无论本节点被 python3 直接拉起还是经 ros2 run
        包装层拉起都能收到。注意: 任务运行期间 viz 应保持常驻, 只有 quit
        或服务关闭时编排服务才会下发本指令。"""
        if not msg.data or self.shutdown_requested:
            return
        self.get_logger().warning('[指令] 收到 stop, 退出 corridor_viz')
        self.shutdown_requested = True

    def _transform_scan(self, scan, fallback=None, diag_key='tf'):
        """单路 LaserScan -> robot_frame, 返回 (Nx2 点云, N 角度数组)。
        角度统一取机器人系 atan2(不用各传感器自身扫描角), 保证多传感器
        前方角域过滤和按角度连续性分段的标准一致。
        TF 不可用且给了 fallback=(x, y, yaw) 静态外参时, 用外参代替 TF。"""
        if scan is None:
            return None, None
        tx, ty, yaw = 0.0, 0.0, 0.0
        try:
            tf = self.tf_buffer.lookup_transform(
                self.robot_frame, scan.header.frame_id, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception as e:
            if fallback is None:
                self._diag('TF 不可用: %s' % e, warning=True, key=diag_key)
                return None, None
            tx, ty, yaw = fallback
        else:
            tx, ty = tf.transform.translation.x, tf.transform.translation.y
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)
        c, s = math.cos(yaw), math.sin(yaw)

        rmin = scan.range_min
        rmax = min(scan.range_max, self.max_wall_range)
        pts = []
        angs = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < rmin or r > rmax:
                continue
            a = scan.angle_min + i * scan.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            rx = c * lx - s * ly + tx
            ry = s * lx + c * ly + ty
            pts.append((rx, ry))
            angs.append(math.atan2(ry, rx))
        if not pts:
            return None, None
        return np.array(pts, dtype=float), np.array(angs, dtype=float)

    def _transform_point_to_frame(self, pt, target_frame, source_frame):
        """把 source_frame 中的一个 Point 转换到 target_frame; 失败返回 None。"""
        try:
            tf = self.tf_buffer.lookup_transform(
                target_frame, source_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception as e:
            self._diag('转换 %s->%s 失败: %s' % (source_frame, target_frame, e),
                       warning=True, key='persist_tf')
            return None
        q = tf.transform.rotation
        t = tf.transform.translation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        return Point(
            x=c * pt.x - s * pt.y + t.x,
            y=s * pt.x + c * pt.y + t.y,
            z=0.0)

    def _scan_to_robot_points(self):
        """主雷达 + (可选)相机伪激光融合 -> robot_frame。
        /scan 与 /scan_camera 均为可选输入: 至少一路有有效点即可工作,
        两路都在时合并。返回 (pts, angs, cam_pts): pts/angs 为按机器人系
        角度排序的合并点集, cam_pts 为相机贡献的点(仅画调试用, 未参与时为 None)。"""
        with self._lock:
            scan = self.latest_scan
            cam = self.latest_cam_scan

        pts_list = []
        angs_list = []

        # 主雷达(可选): 关闭或不在线时记诊断, 不中断流程
        if not self.lidar_scan_enable:
            pass
        elif scan is None:
            self._diag('等待 /scan 消息(相机在线时不受影响)', key='scan_wait')
        else:
            pts, angs = self._transform_scan(scan)
            if pts is None:
                self._diag(
                    '收到 /scan 但没有有效点: ranges=%d range=[%.2f, %.2f]' %
                    (len(scan.ranges), scan.range_min,
                     min(scan.range_max, self.max_wall_range)), key='scan_empty')
            else:
                pts_list.append(pts)
                angs_list.append(angs)

        # 相机伪激光(可选)
        cam_pts = None
        if self.camera_scan_enable:
            if cam is None:
                self._diag('等待相机扫描 %s' % self.camera_scan_topic,
                           key='cam_wait')
            else:
                age = (self.get_clock().now() -
                       rclpy.time.Time.from_msg(cam.header.stamp)
                       ).nanoseconds * 1e-9
                if age > self.camera_stale_sec:
                    self._diag('相机扫描过期 %.2fs, 本帧不用相机' % age,
                               warning=True, key='cam_stale')
                else:
                    fallback = None
                    if not self.camera_use_tf:
                        fallback = (self.camera_x, self.camera_y,
                                    self.camera_yaw)
                    cp, ca = self._transform_scan(
                        cam, fallback=fallback, diag_key='cam_tf')
                    if cp is not None and len(cp) > 0:
                        cam_pts = cp
                        pts_list.append(cp)
                        angs_list.append(ca)

        if not pts_list:
            return None, None, None

        # 各路点集合并后按机器人系角度重排, 保证下游按角度连续性分段正确
        pts = np.vstack(pts_list)
        angs = np.concatenate(angs_list)
        order = np.argsort(angs)
        return pts[order], angs[order], cam_pts

    def _diag(self, text, warning=False, key='default'):
        """节流输出检测诊断，避免 10 Hz 定时器刷屏。"""
        now = time.monotonic()
        last_log = self._last_diag_log.get(key, 0.0)
        if now - last_log < 1.0:
            return
        self._last_diag_log[key] = now
        logger = self.get_logger()
        if warning:
            logger.warning('[诊断] %s' % text)
        else:
            logger.info('[诊断] %s' % text)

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
        n_uv = vt[1] / np.linalg.norm(vt[1])
        sd = -n_uv.dot(mean)
        phi = math.atan2(dirv[1], dirv[0])
        return sd, phi, mean, np.array([dirv[0], dirv[1]], dtype=float), n_uv

    def _fit_line_ransac(self, pts):
        """RANSAC 直线拟合, 只用内点重新拟合. 返回 (sd, phi, mean, dirv, n_uv, inlier_mask)。
        内点比例 < ransac_min_inlier_ratio 时返回 None, 防止 TLS 把跨段不共线点强行拉一条线。
        """
        n = len(pts)
        if n < max(6, self.min_points):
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
        返回候选墙列表 [(sd, phi, mean, dirv, n_uv, inlier_pts, inlier_mask, side), ...]。"""
        candidates = []
        for seg_pts, _ in segments:
            if len(seg_pts) < self.min_points:
                continue
            # 物理长度
            dlen = float(np.linalg.norm(seg_pts[-1] - seg_pts[0]))
            if dlen < self.min_segment_length:
                continue
            # 必须有足够的前向延伸, 排除纯侧面墙
            if float(seg_pts[:, 0].max()) < self.min_forward_x:
                continue
            # RANSAC: 内点占总数比例不够(说明段里两个不共线的东西), 直接丢弃
            fit = self._fit_line_ransac(seg_pts)
            if fit is None:
                continue
            sd, phi, mean, dirv, n_uv, inlier_mask = fit
            inlier_pts = seg_pts[inlier_mask]
            # 墙方向必须接近机器人 x 轴 (phi ~ 0)
            if abs(phi) > self.max_wall_angle:
                continue
            # 窄道墙不可能离机器人太远(排除侧面大空间远墙)
            if abs(sd) > self.max_single_wall_dist:
                continue
            # 侧别判定: 用"拟合墙线垂足到中线的带符号距离 sd"判, 比 mean.y 稳,
            # 因为 mean.y 会被跨侧点污染。sd>0 在左, sd<0 在右。
            side = 'L' if sd > 0.0 else 'R'
            if abs(sd) < self.side_judge_gap:
                # sd 太靠近中线, 说明这段点可能跨两侧, 必须 "绝大多数内点"
                # 真的落在该侧才算本侧墙, 否则丢弃(防止左右互串)
                on_side = (inlier_pts[:, 1] > 0.0) if side == 'L' else (inlier_pts[:, 1] < 0.0)
                purity = float(np.mean(on_side))
                if purity < self.min_side_purity:
                    continue
            candidates.append((sd, phi, mean, dirv, n_uv, inlier_pts, inlier_mask, side))
        return candidates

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

    def _camera_wall_markers(self, cam_pts, frame):
        """只用相机点跑同一套 分段->过滤->合并 流程, 每侧取内点最多的候选,
        画成独立颜色的墙线 (id 20/21)。纯调试对比用, 不做配对/生长/平滑,
        也不影响融合主流程; 无候选时发 DELETE 清掉旧线。"""
        markers = []
        best = {'L': None, 'R': None}
        if cam_pts is not None and len(cam_pts) >= self.min_points:
            cam_angs = np.arctan2(cam_pts[:, 1], cam_pts[:, 0])
            order = np.argsort(cam_angs)
            segs = self._segment_front(cam_pts[order], cam_angs[order])
            cands = self._filter_wall_segments(segs)
            cands = self._merge_wall_segments(cands)
            for c in cands:
                side = c[7]
                if best[side] is None or len(c[5]) > len(best[side][5]):
                    best[side] = c
        for side, ns, mid, color in (
                ('L', 'wall_left_cam', 20, (1.0, 0.85, 0.0)),
                ('R', 'wall_right_cam', 21, (0.6, 0.2, 1.0))):
            c = best[side]
            if c is None:
                m = Marker()
                m.header.frame_id = frame
                m.ns = ns; m.id = mid
                m.action = Marker.DELETE
                markers.append(m)
                continue
            p1, p2 = self._wall_segment(c[2], c[3], c[5])
            markers.append(self._line_marker(ns, mid, frame, p1, p2, color))
        return markers

    # ------------------------------------------------------------------ #
    def _viz_tick(self):
        pts, angs, cam_pts = self._scan_to_robot_points()
        ma = MarkerArray()

        # 0) 灰色原始点云(雷达+相机合并后的全部有效点)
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

        # 0.1) 相机贡献的点单独上色(橙色), 便于在 RViz 里确认融合是否生效
        if self.camera_scan_enable and self.show_camera_points:
            cam_mk = Marker()
            cam_mk.header.frame_id = self.robot_frame
            cam_mk.ns = 'cloud_camera'; cam_mk.id = 6
            cam_mk.type = Marker.POINTS; cam_mk.action = Marker.ADD
            cam_mk.scale.x = 0.02; cam_mk.scale.y = 0.02
            cam_mk.color.r = 1.0; cam_mk.color.g = 0.55; cam_mk.color.b = 0.1
            cam_mk.color.a = 0.7
            if cam_pts is not None:
                for x, y in cam_pts:
                    cam_mk.points.append(Point(x=float(x), y=float(y), z=0.0))
            ma.markers.append(cam_mk)

        # 0.2) 相机点单独拟合的墙线(琥珀=左, 紫=右), 与主流程红/蓝墙线对比用
        if self.camera_scan_enable and self.show_camera_walls:
            ma.markers.extend(
                self._camera_wall_markers(cam_pts, cloud.header.frame_id))

        if pts is None or len(pts) == 0:
            self._publish_center(False)
            self._clear_walls(ma, cloud.header.frame_id)
            self.viz_pub.publish(ma)
            return

        # 前方 180° + 连贯分段 + 墙约束 + 断点合并 + 内点生长
        segments = self._segment_front(pts, angs)
        candidates = self._filter_wall_segments(segments)
        candidates = self._merge_wall_segments(candidates)
        candidates = self._grow_wall_inliers(candidates, pts, 'L')
        candidates = self._grow_wall_inliers(candidates, pts, 'R')

        # 分左右(用侧别, 不用再次按 y 判断, 避免 mean 被跨侧点拉偏)
        left_cands = [c for c in candidates if c[7] == 'L']
        right_cands = [c for c in candidates if c[7] == 'R']

        # 收集所有满足"宽度 + 平行"的候选配对
        valid_pairs = []
        parallel_rejected = 0
        width_rejected = 0
        for lc in left_cands:
            for rc in right_cands:
                if abs(normalize_angle(lc[1] - rc[1])) > self.max_parallel_diff:
                    parallel_rejected += 1
                    continue
                phi = (lc[1] + rc[1]) / 2.0
                perp = np.array([-math.sin(phi), math.cos(phi)])
                foot_l = -lc[0] * lc[4]
                foot_r = -rc[0] * rc[4]
                width = abs(float(perp.dot(foot_l - foot_r)))
                werr = abs(width - self.corridor_width)
                if werr < self.width_tolerance:
                    valid_pairs.append((werr, lc, rc, foot_l, foot_r))
                else:
                    width_rejected += 1

        fl = None
        fr = None
        fresh = False
        if valid_pairs:
            # 多组都满足宽度时, 优先选与上帧墙线位置最一致的(防段间/左右跳变)
            if self.last_foot_l is not None:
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
            self._diag(
                '没有有效墙对: left=%d right=%d 平行淘汰=%d 宽度淘汰=%d '
                '要求 width=%.2f±%.2f' %
                (len(left_cands), len(right_cands), parallel_rejected,
                 width_rejected, self.corridor_width, self.width_tolerance),
                key='pair_rejected')
            # 本帧无合规配对(含只有单侧墙): 抛弃本帧数据, 不递推,
            # 直接复用上一帧估计保持不变; 连续丢失超 max_miss 才清空。
            self.miss_count += 1
            if (self.last_wall_l is not None or self.last_wall_r is not None) \
                    and self.miss_count <= self.max_miss:
                fl, fr = self.last_wall_l, self.last_wall_r
                fresh = False
            else:
                self._diag(
                    '连续丢失墙对超过 max_miss=%d，发布 valid=false' % self.max_miss,
                    key='miss_limit')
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
            distR = None

        # 中心线 (绿): 直接用平滑后的垂足 est_foot(2D EMA), 几何自洽不抖;
        # 单侧缺失时复用该侧上帧 est_foot, 避免中心线贴边墙或跳变。
        draw_foot_l = self.est_foot_l if self.est_foot_l is not None else foot_l
        draw_foot_r = self.est_foot_r if self.est_foot_r is not None else foot_r
        phi_l_use = phi_l if fl is not None else (self.est_phi_l if self.est_phi_l is not None else 0.0)
        phi_r_use = phi_r if fr is not None else (self.est_phi_r if self.est_phi_r is not None else 0.0)

        center_pt = np.array([0.0, 0.0])
        if draw_foot_l is not None and draw_foot_r is not None:
            phi = (phi_l_use + phi_r_use) / 2.0
            center_pt = (draw_foot_l + draw_foot_r) / 2.0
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
        center_p1 = Point(x=float(c1[0]), y=float(c1[1]), z=0.0)
        center_p2 = Point(x=float(c2[0]), y=float(c2[1]), z=0.0)
        ma.markers.append(self._line_marker(
            'center', 3, cloud.header.frame_id,
            center_p1, center_p2, (0.2, 1.0, 0.2)))

        # 更新持久化中心线: 转换到 persist_frame, TF 失败则退化为 base_link
        if self.persist_center:
            p1_p = self._transform_point_to_frame(
                center_p1, self.persist_frame, cloud.header.frame_id)
            p2_p = self._transform_point_to_frame(
                center_p2, self.persist_frame, cloud.header.frame_id)
            persist_frame = self.persist_frame if p1_p is not None else cloud.header.frame_id
            if p1_p is None:
                p1_p = center_p1
            if p2_p is None:
                p2_p = center_p2
            self._persist_center_marker = self._line_marker(
                'center', 3, persist_frame, p1_p, p2_p, (0.2, 1.0, 0.2))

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
        """发布给跟随节点用的结构化中心线(不再依赖解析 Marker)。"""
        m = CorridorCenter()
        m.header.frame_id = self.robot_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.valid = bool(valid)
        m.e = float(e)
        m.phi = float(phi)
        m.center_x = float(cx)
        m.center_y = float(cy)
        m.dist_l = float(distL)
        m.dist_r = float(distR)
        m.margin = float(margin)
        self.center_pub.publish(m)

    def _clear_walls(self, ma, frame):
        for ns, mid in (('wall_left', 1), ('wall_right', 2),
                        ('center', 3), ('robot', 4), ('info', 5),
                        ('inlier_left', 10), ('inlier_right', 11),
                        ('wall_left_cam', 20), ('wall_right_cam', 21)):
            # 中心线按 persist_center 参数决定是否保留, 供走出窄道后仍可见
            if ns == 'center' and self.persist_center \
                    and self._persist_center_marker is not None:
                ma.markers.append(self._persist_center_marker)
                continue
            m = Marker()
            m.header.frame_id = frame
            m.ns = ns; m.id = mid
            m.action = Marker.DELETE
            ma.markers.append(m)


def main(args=None):
    rclpy.init(args=args)
    node = CorridorViz()
    try:
        # 用 spin_once 轮询, 检测到退出标志后安全退出 (与 follower/track 一致)
        while rclpy.ok() and not node.shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
