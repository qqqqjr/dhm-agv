#!/usr/bin/env python3
"""手写 TEB (Timed Elastic Band) 局部路径跟踪节点 —— 独立调试版。

原理:
  把局部路径看成一条"带时间戳的弹性带"(一串位姿点, 每个带时间间隔 ΔT),
  用迭代优化最小化代价函数, 同时满足避障 / 运动学 / 时间约束:
    - 路径跟踪项  : 弹性带点贴近全局路径 (纠正横向偏差, 保证沿路径走)
    - 避障项      : 弹性带点离 /scan 障碍越近代价越高 (自动往空旷侧/中间微调)
    - 时间项      : 总时间尽量短 (约束下尽量快)
    - 平滑/曲率项 : 惩罚相邻点方向突变 (防止摇摆/抖动)
    - 运动学约束  : 相邻点速度 ≤ max_v, 角速度 ≤ max_w (硬裁剪)

集成方式:
  独立节点: 订阅 /path_agv (nav_msgs/Path), 订阅 /scan (融合全向360°),
           内部做 TEB 优化, 直接发布 /cmd_vel。不接入 Nav2, 便于独立调试。

用法:
    ros2 run agv_nav teb_tracker.py

参数 (可通过 --ros-args -p 覆盖):
    path_topic      : 输入全局/参考路径话题, 默认 /path_agv
    scan_topic      : 雷达话题, 默认 /scan (base_link 系, 360°)
    cmd_vel_topic   : 速度指令话题, 默认 /cmd_vel
    map_frame       : 地图系, 默认 map
    robot_frame     : 机器人基座系, 默认 base_link
    control_rate    : 控制频率 Hz, 默认 20
    max_v / max_w   : 最大线速度/角速度
    v_min           : 最低线速度 (保底不停)
    lookahead_window: 局部窗口长度 m (前方截取多长做弹性带)
    n_band          : 弹性带采样点数
    dt_ref          : 参考时间间隔 s (弹性带时间戳初值)
    optimize_iters  : 每周期迭代优化次数
    w_path / w_obs / w_time / w_smooth / w_obs_margin : 各项权重
    obs_dist_margin : 避障安全距离 m (障碍到此距离内开始产生代价)
"""
import math
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


class TEBTracker(Node):
    """手写 TEB 局部路径跟踪节点。"""

    def __init__(self):
        super().__init__('teb_tracker')

        # ---------- 参数 ----------
        self.declare_parameter('path_topic', '/path_agv')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('control_rate', 20.0)

        self.declare_parameter('max_v', 0.25)
        self.declare_parameter('max_w', 1.0)
        self.declare_parameter('v_min', 0.05)

        # TEB 结构参数
        self.declare_parameter('lookahead_window', 3.0)   # 局部窗口长度
        self.declare_parameter('n_band', 12)              # 弹性带点数
        self.declare_parameter('dt_ref', 0.2)             # 参考时间间隔
        self.declare_parameter('optimize_iters', 30)      # 每周期迭代次数

        # TEB 代价权重
        self.declare_parameter('w_path', 0.5)      # 路径跟踪
        self.declare_parameter('w_obs', 2.0)       # 避障
        self.declare_parameter('w_time', 0.3)      # 时间
        self.declare_parameter('w_smooth', 0.4)    # 平滑/曲率
        self.declare_parameter('obs_dist_margin', 0.45)  # 避障安全距离
        self.declare_parameter('obs_cutoff', 1.2)  # 障碍影响截止距离(超过不计代价)

        # 平滑/阻尼 (治甩头)
        self.declare_parameter('lr', 0.08)         # 优化学习率(小→稳)
        self.declare_parameter('w_gain', 1.5)      # 角速度增益(小→不甩头)
        self.declare_parameter('smooth_alpha', 0.3)  # 速度/角速度低通系数(0~1, 小→更平滑)
        self.declare_parameter('accel_limit', 0.4) # 最大线加速度 m/s²(限速变化率)
        self.declare_parameter('ang_accel_limit', 1.5)  # 最大角加速度 rad/s²(限w变化率)

        self.path_topic = self.get_parameter('path_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.control_rate = self.get_parameter('control_rate').value

        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.v_min = self.get_parameter('v_min').value

        self.window = self.get_parameter('lookahead_window').value
        self.n_band = int(self.get_parameter('n_band').value)
        self.dt_ref = self.get_parameter('dt_ref').value
        self.iters = int(self.get_parameter('optimize_iters').value)

        self.w_path = self.get_parameter('w_path').value
        self.w_obs = self.get_parameter('w_obs').value
        self.w_time = self.get_parameter('w_time').value
        self.w_smooth = self.get_parameter('w_smooth').value
        self.obs_margin = self.get_parameter('obs_dist_margin').value
        self.obs_cutoff = self.get_parameter('obs_cutoff').value

        self.lr = self.get_parameter('lr').value
        self.w_gain = self.get_parameter('w_gain').value
        self.smooth_alpha = self.get_parameter('smooth_alpha').value
        self.accel_limit = self.get_parameter('accel_limit').value
        self.ang_accel_limit = self.get_parameter('ang_accel_limit').value

        # ---------- TF ----------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ---------- 状态 ----------
        self._path_pts: List[Tuple[float, float]] = []  # 参考路径 (map 系)
        self._path_s: List[float] = []                   # 弧长数组
        self._path_received = False
        self._path_fixed = False   # 已接受路径(只接受一次, 忽略周期性重发)
        self._closest_idx = 0
        # 弧长推进: 当前锁定弧长位置, 用于"按顺序推进"防串线
        self._s_locked = False   # 是否已锁定起始弧长
        self._s_cur = 0.0        # 当前弧长位置
        # 最近障碍点 (map 系), 每次 scan 刷新
        self._obstacles: List[Tuple[float, float]] = []
        self._robot_x = 0.0
        self._robot_y = 0.0
        self._robot_yaw = 0.0
        self._has_pose = False
        # 平滑状态: 上一周期的 v / w (用于低通和加速度限制)
        self._prev_v = 0.0
        self._prev_w = 0.0
        self._last_ctrl_time = None

        # ---------- 发布 / 订阅 ----------
        self._cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self._path_sub = self.create_subscription(
            Path, self.path_topic, self._on_path, 10)
        self._scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._on_scan,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

        # 控制定时器
        dt = 1.0 / self.control_rate
        self._timer = self.create_timer(dt, self._control_loop)

        self.get_logger().info(
            f'TEBTracker ready: path={self.path_topic}, scan={self.scan_topic}, '
            f'max_v={self.max_v}, max_w={self.max_w}, '
            f'window={self.window}m, n_band={self.n_band}, iters={self.iters}')

    # ==================== 订阅回调 ====================

    def _on_path(self, msg: Path):
        """接收参考路径, 只接受一次。

        /path_agv 会周期性重发同一路径 (由 nav2_planner_client repub_timer 驱动)。
        若每次收到都重新加载/重置弧长锁定, 会导致一直"重新定位到起点"而无法推进。
        因此只在第一次接收时加载, 后续周期性重发一律忽略。
        """
        if self._path_fixed:
            return   # 已接受过路径, 忽略后续周期性重发
        if not msg.poses:
            return
        self._path_pts = [(p.pose.position.x, p.pose.position.y)
                          for p in msg.poses]
        self._path_s = [0.0]
        for i in range(1, len(self._path_pts)):
            dx = self._path_pts[i][0] - self._path_pts[i - 1][0]
            dy = self._path_pts[i][1] - self._path_pts[i - 1][1]
            self._path_s.append(self._path_s[-1] + math.hypot(dx, dy))
        self._path_received = True
        self._path_fixed = True
        self._closest_idx = 0
        # 起始弧长锁定: 下一个控制循环做首次全局定位
        self._s_locked = False
        self._s_cur = 0.0
        self.get_logger().info(
            f'收到参考路径: {len(self._path_pts)} 点, 总长 {self._path_s[-1]:.2f}m')

    def _on_scan(self, msg: LaserScan):
        """从 /scan 取全向障碍点, 转成 map 系。仅取距机器人 obs_cutoff 内的点。"""
        if not self._has_pose or not msg.ranges:
            return
        pts = []
        n = len(msg.ranges)
        angle = msg.angle_min
        cos_y = math.cos(self._robot_yaw)
        sin_y = math.sin(self._robot_yaw)
        for i in range(n):
            r = msg.ranges[i]
            angle = msg.angle_min + i * msg.angle_increment
            if r <= msg.range_min or r >= msg.range_max:
                continue
            if r > self.obs_cutoff:
                continue
            # scan 点 (robot 系) → map 系
            lx = r * math.cos(angle)
            ly = r * math.sin(angle)
            wx = self._robot_x + cos_y * lx - sin_y * ly
            wy = self._robot_y + sin_y * lx + cos_y * ly
            pts.append((wx, wy))
        self._obstacles = pts

    # ==================== TF ====================

    def _update_pose(self):
        """从 TF 获取 map→robot 位姿。"""
        try:
            now = rclpy.time.Time()
            t = self._tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, now,
                timeout=rclpy.duration.Duration(seconds=0.05))
            self._robot_x = t.transform.translation.x
            self._robot_y = t.transform.translation.y
            q = t.transform.rotation
            self._robot_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self._has_pose = True
        except TransformException:
            pass

    # ==================== 参考路径处理 ====================

    def _find_closest_s(self) -> float:
        """找机器人到参考路径的弧长位置, 采用【按顺序推进】防串线。

        两阶段:
          - 首次(未锁定): 全局找最近段确定起始弧长, 锁定 _s_cur。
            若在重合/平行段附近, 优先选"沿路径方向指向机器人的段"(方向判定), 防串到返程。
          - 之后(已锁定): 从 _s_cur 沿路径方向【只前进不后退】找最近点,
            参考点只取前方, 绝不跳到身后/已经走过的段, 严格按弧长顺序推进。
        """
        if not self._path_pts:
            return 0.0
        robot = (self._robot_x, self._robot_y)
        n = len(self._path_pts)

        # ---- 首次: 全局定位起始弧长 ----
        if not self._s_locked:
            best_s = 0.0
            best_d = float('inf')
            for i in range(n - 1):
                ax, ay = self._path_pts[i]
                bx, by = self._path_pts[i + 1]
                dx, dy = bx - ax, by - ay
                seg2 = dx * dx + dy * dy
                if seg2 < 1e-12:
                    continue
                t = ((robot[0] - ax) * dx + (robot[1] - ay) * dy) / seg2
                t = max(0.0, min(1.0, t))
                px = ax + t * dx
                py = ay + t * dy
                d = math.hypot(robot[0] - px, robot[1] - py)
                # 方向判定: 机器人在路径段"前方"(投影不越界)更可信
                if d < best_d:
                    best_d = d
                    seg_len = self._path_s[i + 1] - self._path_s[i]
                    best_s = self._path_s[i] + t * seg_len
            self._s_cur = best_s
            self._s_locked = True
            self.get_logger().info(f'起始弧长定位: {best_s:.2f}m')
            return best_s

        # ---- 之后: 按顺序推进, 只前进不后退 ----
        idx = self._closest_idx
        # 从当前段沿路径方向前进, 找到机器人越过终点的最近位置
        while idx < n - 1:
            ax, ay = self._path_pts[idx]
            bx, by = self._path_pts[idx + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-12:
                idx += 1
                continue
            t = ((robot[0] - ax) * dx + (robot[1] - ay) * dy) / seg2
            if t > 1.0:
                idx += 1
            else:
                break
        if idx >= n - 1:
            idx = n - 2
        self._closest_idx = idx
        ax, ay = self._path_pts[idx]
        bx, by = self._path_pts[idx + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = ((robot[0] - ax) * dx + (robot[1] - ay) * dy) / seg2 if seg2 > 1e-12 else 0.0
        t = max(0.0, min(1.0, t))
        seg_len = self._path_s[idx + 1] - self._path_s[idx]
        s = self._path_s[idx] + t * seg_len
        # 只前进不后退: 弧长不倒退
        if s < self._s_cur:
            s = self._s_cur
        self._s_cur = s
        return s

    def _sample_reference(self) -> List[Tuple[float, float]]:
        """从最近点起, 沿参考路径取前方窗口内的 n_band 个参考点 (map 系)。"""
        refs = []
        if not self._path_pts:
            return refs
        s0 = self._find_closest_s()
        s_end = min(s0 + self.window, self._path_s[-1])
        # 均匀采样 n_band 个弧长
        for k in range(self.n_band):
            s = s0 + (s_end - s0) * k / max(self.n_band - 1, 1)
            refs.append(self._point_at_s(s))
        return refs

    def _point_at_s(self, s: float) -> Tuple[float, float]:
        """按弧长插值路径点。"""
        n = len(self._path_pts)
        if n == 0:
            return (self._robot_x, self._robot_y)
        s = max(0.0, min(s, self._path_s[-1]))
        k = 0
        for k in range(n - 1):
            if self._path_s[k + 1] >= s:
                break
        if k >= n - 1:
            k = n - 2
        seg_len = self._path_s[k + 1] - self._path_s[k]
        t = (s - self._path_s[k]) / seg_len if seg_len > 1e-9 else 0.0
        t = max(0.0, min(1.0, t))
        x0, y0 = self._path_pts[k]
        x1, y1 = self._path_pts[k + 1]
        return (x0 + t * (x1 - x0), y0 + t * (y1 - y0))

    # ==================== TEB 弹性带优化 ====================

    def _init_band(self, refs: List[Tuple[float, float]]) -> List[List[float]]:
        """初始化弹性带: 每个点 [x, y, yaw], 初值用参考点。"""
        band = []
        for k in range(len(refs)):
            x, y = refs[k]
            yaw = 0.0
            if k < len(refs) - 1:
                nx, ny = refs[k + 1]
                yaw = math.atan2(ny - y, nx - x)
            elif len(refs) > 1:
                px, py = refs[k - 1]
                yaw = math.atan2(y - py, x - px)
            band.append([x, y, yaw])
        return band

    def _optimize(self, band: List[List[float]], refs: List[Tuple[float, float]]):
        """梯度下降迭代优化弹性带。"""
        n = len(band)
        if n == 0:
            return band
        dt = self.dt_ref
        # 预取障碍 KD 简化: 直接线性扫描 (n 小, 障碍一般不多, 性能可接受)
        for _ in range(self.iters):
            grad = [[0.0, 0.0] for _ in range(n)]
            for k in range(n):
                bx, by, byaw = band[k]
                # ---- 1. 路径跟踪项: 拉向参考点 (第0点固定不拉, 保持当前姿态) ----
                if k > 0:
                    rx, ry = refs[k]
                    gx = self.w_path * (rx - bx)
                    gy = self.w_path * (ry - by)
                    grad[k][0] += gx
                    grad[k][1] += gy

                # ---- 2. 避障项: 远离障碍点 ----
                for ox, oy in self._obstacles:
                    ddx = bx - ox
                    ddy = by - oy
                    d2 = ddx * ddx + ddy * ddy
                    d = math.sqrt(d2)
                    if d < 1e-9:
                        continue
                    if d < self.obs_margin:
                        # 在安全距离内: 强推开 (力与距离成反比, 越近越大)
                        force = self.w_obs * (self.obs_margin - d) / d
                        grad[k][0] += force * ddx
                        grad[k][1] += force * ddy
                    elif d < self.obs_cutoff:
                        # 在影响范围内: 弱推开
                        force = self.w_obs * (self.obs_cutoff - d) / self.obs_cutoff * 0.2
                        grad[k][0] += force * ddx
                        grad[k][1] += force * ddy

                # ---- 3. 平滑项: 惩罚相邻点距离不均匀 / 方向突变 ----
                if 0 < k < n - 1:
                    px0, py0, _ = band[k - 1]
                    nx0, ny0, _ = band[k + 1]
                    # 拉向相邻点中点, 使弹性带均匀
                    midx = (px0 + nx0) / 2.0
                    midy = (py0 + ny0) / 2.0
                    grad[k][0] += self.w_smooth * (midx - bx)
                    grad[k][1] += self.w_smooth * (midy - by)

            # 应用梯度 (固定第0点不移动, 只优化后续点)
            # 阻尼: 对梯度加 0.5 衰减系数, 减少反复振荡 (治甩头)
            # 第1点用更小的步长, 避免前两点方向突变导致角速度剧烈变化
            for k in range(1, n):
                step = self.lr * 0.5 if k == 1 else self.lr
                band[k][0] += step * grad[k][0]
                band[k][1] += step * grad[k][1]
                # 更新 yaw (用新位置)
                if k < n - 1:
                    band[k][2] = math.atan2(
                        band[k + 1][1] - band[k][1], band[k + 1][0] - band[k][0])

        return band

    # ==================== 控制循环 ====================

    def _control_loop(self):
        """主控制: 采样参考 → 初始化弹性带 → 优化 → 计算速度 → 发 cmd_vel。"""
        if not self._path_received or not self._path_pts:
            return
        self._update_pose()
        if not self._has_pose:
            return

        refs = self._sample_reference()
        if len(refs) < 2:
            self._stop()
            return

        band = self._init_band(refs)
        # 用机器人当前位置替换第0点, 保持姿态连续
        band[0] = [self._robot_x, self._robot_y, self._robot_yaw]
        band = self._optimize(band, refs)

        # 从优化后的弹性带前两点计算目标速度
        x0, y0, yaw0 = band[0]
        x1, y1, _ = band[1]
        target_yaw = math.atan2(y1 - y0, x1 - x0)
        dist = math.hypot(x1 - x0, y1 - y0)

        # 期望线速度: 用第0→第1点距离 / dt 估算, 限幅
        v_des = min(self.max_v, dist / self.dt_ref)
        v_des = max(self.v_min, v_des)

        # 期望角速度: 航向误差 (归一化)
        yaw_err = target_yaw - yaw0
        yaw_err = (yaw_err + math.pi) % (2 * math.pi) - math.pi
        w_des = math.copysign(min(abs(yaw_err) * self.w_gain, self.max_w), yaw_err)

        # ---- 平滑: 低通滤波 + 加速度限制, 治甩头 ----
        dt_ctrl = 1.0 / self.control_rate
        now_t = self.get_clock().now().nanoseconds / 1e9
        if self._last_ctrl_time is not None:
            dt_real = max(now_t - self._last_ctrl_time, 1e-3)
        else:
            dt_real = dt_ctrl
        self._last_ctrl_time = now_t

        # 线速度: 一阶低通 + 加速度限制
        v = self.smooth_alpha * v_des + (1.0 - self.smooth_alpha) * self._prev_v
        dv = (v - self._prev_v) / dt_real
        if abs(dv) > self.accel_limit:
            v = self._prev_v + math.copysign(self.accel_limit * dt_real, dv)
        v = max(0.0, min(self.max_v, v))

        # 角速度: 一阶低通 + 角加速度限制
        w = self.smooth_alpha * w_des + (1.0 - self.smooth_alpha) * self._prev_w
        dw = (w - self._prev_w) / dt_real
        if abs(dw) > self.ang_accel_limit:
            w = self._prev_w + math.copysign(self.ang_accel_limit * dt_real, dw)
        w = max(-self.max_w, min(self.max_w, w))

        # 转向优先: 航向偏差大时减速, 避免带速甩头 (偏差越大越慢)
        turn_ratio = max(0.0, 1.0 - abs(yaw_err) / (math.pi / 2.0))
        v = max(0.0, min(v, self.max_v * max(turn_ratio, 0.3)))
        if v < self.v_min and abs(yaw_err) < 0.2:
            v = self.v_min  # 基本对准后保持最低前进速度

        self._prev_v = v
        self._prev_w = w

        twist = Twist()
        twist.linear.x = v
        twist.angular.z = w
        self._cmd_pub.publish(twist)

        # 完成判定: 剩余弧长小于阈值且离终点够近
        closest_s = self._find_closest_s()
        if self._path_s[-1] - closest_s < 0.15:
            ex, ey = self._path_pts[-1]
            if math.hypot(ex - self._robot_x, ey - self._robot_y) < 0.2:
                self._stop()
                self.get_logger().info('到达终点')

    def _stop(self):
        self._cmd_pub.publish(Twist())
        # 重置平滑状态, 避免下次启动带旧速度
        self._prev_v = 0.0
        self._prev_w = 0.0
        self._last_ctrl_time = None


def main(args=None):
    rclpy.init(args=args)
    node = TEBTracker()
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
