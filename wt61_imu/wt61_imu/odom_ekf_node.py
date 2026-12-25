#!/usr/bin/env python3
"""
里程计 EKF 融合节点：轮速 vx + IMU(wz, ax) → 融合 /odom。

订阅:
  /wheel_odom   — 轮式里程计 (用 twist.linear.x / twist.angular.z)
  /imu_data_raw — IMU (用 angular_velocity.z / linear_acceleration)

发布:
  /odom                — 融合后里程计
  /odom_ekf/slip_level — 打滑程度 [0,1]，仅供录 bag / rqt 调参用
  TF odom → base_link

状态 x = [x, y, yaw, vx, wz]
EKF: Predict(运动模型, IMU 加速度作控制输入) → Update(轮速 vx, IMU wz)

抗打滑的四处关键改动
--------------------
1) 过程噪声 Q 按 dt 归一化。
   IMU 是 200Hz，旧代码每次 predict 都加满一份 Q，等于每秒注入 200 份噪声，
   协方差 P 被撑大 → 卡尔曼增益 K→1 → 观测被全盘接受，滤波退化成"直接跟随轮速"，
   此时无论把 r_wz 调多小，IMU 都插不上话。归一化后 IMU 才真正参与滤波。

2) IMU 纵向加速度 ax 既作控制输入外推 vx，也维护一路独立积分速度 vx_imu。
   旧代码里 vx 只有轮速一个观测源，打滑（纵向虚高）时 IMU 完全无法纠正。
   vx_imu 就是"轮子之外的第二个速度真相"，是下面主判据的基准。

3) 打滑判据取三条的最大值，主判据是速度水平差：
   - 速度差   |vx_wheel − vx_imu|        主判据，能抓持续打滑
   - 加速度差 |d(vx_wheel)/dt − a_imu|   辅判据，起步/急停空转时响应最快
   - 航向差   |wz_wheel − wz_imu|        抓单侧轮打滑
   只有导数判据是不够的：打滑进入稳态后轮速恒定、导数归零，判据立刻失效，
   slip 在 0.2s 内衰减掉，实测几乎没有收益（3.02m → 2.79m）。

4) 打滑时把 vx_imu 作为 vx 的正向观测，而不只是放大 r_vx。
   只放大 r_vx 同样不够：打滑期间 P_vx 只被 Q 注入、不再被轮速收缩，协方差一路膨胀，
   卡尔曼增益又变大了，虚高轮速照样灌进来（实测只能到 2.38m）。
   补上一个可信观测源后，"拉住 vx" 和 "收缩 P_vx" 两件事一起解决。
   另有一条物理先验：打滑时车通常在减速，slip 期间对 vx 施加阻尼（slip_vx_tau）。

离线仿真（轮速 10Hz / IMU 200Hz，各场景 odom 终点误差绝对值）：

  场景                                改动前     改动后     slip 峰值
  架空空转 2.5s（车完全不动）         1.246m     0.021m      1.00
  地面打滑 2s（轮速虚高到 2.0）      3.037m     0.021m      1.00
  正常行驶 18s（真值 13.6m）         0.006m     0.006m      0.00
  急加速急停（1.5 m/s²，无打滑）     0.006m     0.008m      0.11

结论：打滑场景误差下降约 98%，正常与急加急停场景无回归（急停时 slip 会误报到
0.11，但影响可忽略）。对 IMU 加速度噪声不敏感（σ_a 从 0.03 提到 0.20 m/s²
结果几乎不变）。

注意：架空场景若持续超过 slip_max_hold（默认 3s），超时保护会强制退回轮速，
误差会回升。这是防止 IMU 积分长期漂移的刻意权衡，不是缺陷。

已知局限
--------
* 加速度计只扣了零偏常量，没做姿态补偿。坡道或俯仰变化时会引入 g·sinθ 的
  假加速度，导致 vx_imu 漂移、误判打滑。平层仓库无此问题；要在坡道运行需订阅
  /imu 的姿态四元数，把加速度投影到水平面后再使用。
* 连续打滑超过 slip_max_hold（默认 3s）会强制退出打滑模式回到轮速，
  因为 IMU 纯积分时间一长必然漂。更长的打滑只能靠外部绝对参考
  （地面 QR / 反光板 / 视觉里程计）拉回。
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster

N = 5
X, Y, YAW, VX, WZ = range(N)

# 加速度轴选择 -> (分量名, 符号)。按 IMU 实际安装方向配 accel_axis
_ACCEL_AXES = {
    'x': ('x', 1.0), '-x': ('x', -1.0),
    'y': ('y', 1.0), '-y': ('y', -1.0),
    'z': ('z', 1.0), '-z': ('z', -1.0),
}


def norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class OdomEkfNode(Node):
    def __init__(self):
        super().__init__('odom_ekf_node')

        # ---- 话题 / 发布 ----
        self.declare_parameter('wheel_topic', '/wheel_odom')
        self.declare_parameter('imu_topic', '/imu_data_raw')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('slip_topic', '/odom_ekf/slip_level')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('publish_tf', True)
        # dt 超过它就认为上游断流：丢弃本次间隔不做积分，避免 odom 瞬跳把 AMCL 粒子推飞
        self.declare_parameter('max_dt', 0.2)
        # /wheel_odom 超过这么久没更新就判定底盘里程计断流(串口掉线/读错口),
        # 冻结积分不前进，避免静止的车只靠 IMU 积分在 RViz 里一直往前走
        self.declare_parameter('wheel_timeout', 0.5)

        # ---- 观测噪声（越小越信该观测）----
        self.declare_parameter('r_vx', 0.005)     # 轮速（抓地时的基准值）
        self.declare_parameter('r_vx_imu', 0.02)  # IMU 积分速度（打滑时启用，噪声随打滑度下降）
        self.declare_parameter('r_wz', 0.02)      # IMU 角速度

        # ---- 过程噪声密度（语义：每秒，内部会乘 dt）----
        self.declare_parameter('q_x', 0.005)
        self.declare_parameter('q_y', 0.005)
        self.declare_parameter('q_yaw', 0.01)
        self.declare_parameter('q_vx', 0.30)      # 纵向加速度不确定性 ≈0.55 m/s²
        self.declare_parameter('q_wz', 0.50)      # 角加速度不确定性 ≈0.7 rad/s²

        # ---- 打滑检测 ----
        self.declare_parameter('slip_enable', True)
        self.declare_parameter('slip_v_dead', 0.15)      # m/s，轮速与 IMU 积分速度的偏差死区
        self.declare_parameter('slip_v_full', 0.45)      # m/s，达到它算完全打滑（主判据）
        self.declare_parameter('slip_accel_dead', 1.2)   # m/s²，低于它不算打滑（辅判据）
        self.declare_parameter('slip_accel_full', 3.5)   # m/s²，达到它算完全打滑
        self.declare_parameter('slip_yaw_dead', 0.15)    # rad/s
        self.declare_parameter('slip_yaw_full', 0.60)    # rad/s
        self.declare_parameter('slip_attack', 0.8)       # 上升系数（快，一次回调内基本拉满）
        self.declare_parameter('slip_release', 0.10)     # 下降系数（慢，约 1s 恢复）
        self.declare_parameter('slip_gain', 499.0)       # 完全打滑时 r_vx 的放大倍数
        self.declare_parameter('slip_vx_tau', 0.5)       # 打滑时 vx 阻尼时间常数(s)，0=关闭
        self.declare_parameter('slip_hold', 0.2)         # slip 高于它时 vx_imu 停止跟随轮速
        self.declare_parameter('vx_imu_leak', 0.2)       # 未打滑时 vx_imu 跟随轮速的速率，防积分漂移
        self.declare_parameter('slip_max_hold', 3.0)     # 连续打滑超过这么久就强制退出(s)，0=不限

        # ---- 物理限幅（滤除打滑/干扰造成的野值）----
        self.declare_parameter('accel_max', 6.0)   # m/s²
        self.declare_parameter('vx_max', 2.0)      # m/s

        # ---- 轮速符号（编码器安装方向反了就取 -1.0）----
        self.declare_parameter('wheel_vx_sign', 1.0)
        self.declare_parameter('wheel_wz_sign', 1.0)

        # ---- IMU 加速度轴 ----
        self.declare_parameter('accel_axis', 'x')

        # ---- IMU 零偏估计 ----
        self.declare_parameter('bias_samples', 200)
        self.declare_parameter('bias_timeout', 5.0)

        wheel_topic = self.get_parameter('wheel_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        slip_topic = self.get_parameter('slip_topic').value
        self._publish_tf = self.get_parameter('publish_tf').value
        self._max_dt = self.get_parameter('max_dt').value
        self._wheel_timeout = self.get_parameter('wheel_timeout').value
        rate = self.get_parameter('publish_rate').value

        self._r_vx = self.get_parameter('r_vx').value
        self._r_vx_imu = self.get_parameter('r_vx_imu').value
        self._r_wz = self.get_parameter('r_wz').value

        q_diag = np.array([
            self.get_parameter('q_x').value,
            self.get_parameter('q_y').value,
            self.get_parameter('q_yaw').value,
            self.get_parameter('q_vx').value,
            self.get_parameter('q_wz').value,
        ])

        self._slip_enable = self.get_parameter('slip_enable').value
        self._slip_v_dead = self.get_parameter('slip_v_dead').value
        self._slip_v_full = max(1e-6, self.get_parameter('slip_v_full').value
                                - self._slip_v_dead)
        self._slip_acc_dead = self.get_parameter('slip_accel_dead').value
        self._slip_acc_full = max(1e-6, self.get_parameter('slip_accel_full').value
                                  - self._slip_acc_dead)
        self._slip_yaw_dead = self.get_parameter('slip_yaw_dead').value
        self._slip_yaw_full = max(1e-6, self.get_parameter('slip_yaw_full').value
                                  - self._slip_yaw_dead)
        self._slip_attack = self.get_parameter('slip_attack').value
        self._slip_release = self.get_parameter('slip_release').value
        self._slip_gain = self.get_parameter('slip_gain').value
        self._slip_vx_tau = self.get_parameter('slip_vx_tau').value
        self._slip_hold = self.get_parameter('slip_hold').value
        self._vx_imu_leak = self.get_parameter('vx_imu_leak').value
        self._slip_max_hold = self.get_parameter('slip_max_hold').value

        self._accel_max = self.get_parameter('accel_max').value
        self._vx_max = self.get_parameter('vx_max').value
        self._wheel_vx_sign = self.get_parameter('wheel_vx_sign').value
        self._wheel_wz_sign = self.get_parameter('wheel_wz_sign').value

        axis_key = str(self.get_parameter('accel_axis').value).lower()
        self._accel_comp, self._accel_sign = _ACCEL_AXES.get(axis_key, ('x', 1.0))

        bias_n = self.get_parameter('bias_samples').value
        bias_t = self.get_parameter('bias_timeout').value

        # ---- EKF 初始化 ----
        self._x = np.zeros(N)
        self._P = np.diag([0.1, 0.1, 0.5, 0.5, 0.5])
        self._Q = np.diag(q_diag)          # 每秒噪声密度，predict 时乘 dt

        # ---- 时间管理 ----
        self._last_t = None
        self._init = False
        self._stale_warned = False
        self._wheel_stamp_last = None      # 最近一次 /wheel_odom 的时间戳(用于断流检测)
        self._wheel_stale_warned = False

        # ---- 控制输入 / 观测缓存 ----
        self._ax = 0.0                     # 零偏校正 + 限幅后的纵向加速度
        self._wz_imu = 0.0                 # 零偏校正后的 IMU 角速度

        # ---- 打滑状态 ----
        self._slip_level = 0.0
        self._vx_imu = 0.0                 # IMU 加速度独立积分出的速度（打滑时的参考真值）
        self._slip_hold_t0 = None
        self._last_wheel_t = None
        self._last_vx_wheel = 0.0
        self._a_wheel_filt = 0.0

        # ---- IMU 零偏 ----
        self._bias = 0.0
        self._accel_bias = 0.0
        self._bias_buf = []
        self._acc_bias_buf = []
        self._bias_done = False
        self._bias_start = None
        self._bias_n = bias_n
        self._bias_t = bias_t

        # ---- QoS (IMU 用 BEST_EFFORT，和 imu_node 一致) ----
        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # ---- 订阅 ----
        self.create_subscription(Odometry, wheel_topic, self._on_wheel, 10)
        self.create_subscription(Imu, imu_topic, self._on_imu, sensor_qos)

        # ---- 发布 ----
        self._pub = self.create_publisher(Odometry, odom_topic, 10)
        self._pub_slip = self.create_publisher(Float32, slip_topic, 10)
        self._tf = TransformBroadcaster(self) if self._publish_tf else None

        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            f'里程计EKF启动 | wheel={wheel_topic} imu={imu_topic} -> {odom_topic} | '
            f'accel_axis={axis_key} slip_enable={self._slip_enable}'
        )

    # ============================================================
    # EKF 核心
    # ============================================================

    def _predict(self, t: float):
        if self._last_t is None:
            self._last_t = t
            self._init = True
            return

        dt = t - self._last_t
        self._last_t = t
        if dt <= 0.0:
            return

        # 上游断流：不做积分，只重置时间基准。
        # 宁可少走一小段，也不要让 odom 瞬跳把 AMCL 粒子推出地图。
        if dt > self._max_dt:
            if not self._stale_warned:
                self.get_logger().warn(
                    f'odom 输入间隔 {dt:.3f}s 超过 max_dt={self._max_dt}s，丢弃该间隔不积分')
                self._stale_warned = True
            return
        self._stale_warned = False

        # 轮速断流保护：底盘里程计停了就不能再靠 IMU 单独积分，
        # 否则现实静止的车会在 RViz 里被"推"着一直往前走。
        if self._wheel_timeout > 0.0:
            if (self._wheel_stamp_last is None
                    or (t - self._wheel_stamp_last) > self._wheel_timeout):
                if not self._wheel_stale_warned:
                    self.get_logger().warn(
                        f'/wheel_odom 断流 > {self._wheel_timeout:.2f}s，冻结里程计(不前进)。'
                        f'请检查底盘串口 /dev/ttyserial 和 odom_node')
                    self._wheel_stale_warned = True
                self._x[VX] = 0.0
                self._x[WZ] = 0.0
                self._vx_imu = 0.0
                return
            self._wheel_stale_warned = False

        x, y, yaw, vx, wz = self._x
        ax = self._ax

        # IMU 速度的独立积分通道：打滑期间它就是"轮子之外的第二个速度真相"
        self._vx_imu += ax * dt

        # 加速度作为控制输入外推 vx
        # 打滑时车通常在减速，补一个阻尼项，避免以虚高的 vx 持续累积位移
        vx_pred = vx + ax * dt
        if self._slip_level > 0.0 and self._slip_vx_tau > 1e-6:
            decay = math.exp(-dt / self._slip_vx_tau)
            vx_pred = vx_pred * (1.0 - self._slip_level * (1.0 - decay))
        if self._vx_max > 0.0:
            vx_pred = max(-self._vx_max, min(self._vx_max, vx_pred))

        # 位移用梯形积分（区间内平均速度）
        v_eff = 0.5 * (vx + vx_pred)
        dth = wz * dt
        mid = yaw + 0.5 * dth

        self._x[X] = x + v_eff * math.cos(mid) * dt
        self._x[Y] = y + v_eff * math.sin(mid) * dt
        self._x[YAW] = norm_angle(yaw + dth)
        self._x[VX] = vx_pred

        # 雅可比 F
        c, s = math.cos(mid), math.sin(mid)
        F = np.eye(N)
        F[X, YAW] = -v_eff * s * dt
        F[X, VX] = c * dt
        F[X, WZ] = -v_eff * s * 0.5 * dt * dt
        F[Y, YAW] = v_eff * c * dt
        F[Y, VX] = s * dt
        F[Y, WZ] = v_eff * c * 0.5 * dt * dt
        F[YAW, WZ] = dt

        # Q 按 dt 归一化：IMU 200Hz 时每帧只注入 1/200 份噪声
        self._P = F @ self._P @ F.T + self._Q * dt

    def _update(self, z: float, idx: int, r: float):
        H = np.zeros((1, N))
        H[0, idx] = 1.0
        y = z - (H @ self._x)[0]
        S = H @ self._P @ H.T + r
        K = self._P @ H.T / S[0, 0]
        self._x += (K * y).ravel()
        self._x[YAW] = norm_angle(self._x[YAW])
        self._P = (np.eye(N) - K @ H) @ self._P

    # ============================================================
    # 打滑检测
    # ============================================================

    def _update_slip(self, vx_wheel: float, wz_wheel: float, t: float):
        """
        用轮速与 IMU 的不一致度估计打滑程度 [0,1]（非对称低通，上升快下降慢）。

        三条判据取最大值：
          1) 速度水平差 |vx_wheel - vx_imu|  —— 主判据。
             必须要有它：持续打滑时轮速恒定，导数判据会归零，slip 会在 0.2s 内
             衰减掉，导致打滑全程只在开头被抑制了一瞬间，实测几乎没有收益。
          2) 加速度差  |d(vx_wheel)/dt - a_imu| —— 辅判据，起步/急停空转时响应最快。
          3) 航向差    |wz_wheel - wz_imu|      —— 抓单侧轮打滑。
        """
        if not self._slip_enable:
            self._slip_level = 0.0
            self._vx_imu = vx_wheel
            return

        if self._last_wheel_t is None:
            self._last_wheel_t = t
            self._last_vx_wheel = vx_wheel
            self._vx_imu = vx_wheel
            return

        dt = t - self._last_wheel_t
        self._last_wheel_t = t
        if dt <= 1e-6:
            return

        # 1) 速度水平差（主判据）
        lvl_v = (abs(vx_wheel - self._vx_imu) - self._slip_v_dead) / self._slip_v_full

        # 2) 加速度差。轮速只有 10Hz，差分要低通以抑制 dt 抖动
        a_wheel = (vx_wheel - self._last_vx_wheel) / dt
        self._last_vx_wheel = vx_wheel
        self._a_wheel_filt += 0.3 * (a_wheel - self._a_wheel_filt)
        lvl_acc = (abs(self._a_wheel_filt - self._ax)
                   - self._slip_acc_dead) / self._slip_acc_full

        # 3) 航向差
        lvl_yaw = (abs(wz_wheel - self._wz_imu)
                   - self._slip_yaw_dead) / self._slip_yaw_full

        target = max(0.0, min(1.0, max(lvl_v, lvl_acc, lvl_yaw)))
        k = self._slip_attack if target > self._slip_level else self._slip_release
        self._slip_level += k * (target - self._slip_level)
        self._slip_level = max(0.0, min(1.0, self._slip_level))

        # 超时保护：IMU 纯积分必然随时间漂移，连续打滑太久就强制退出回到轮速。
        # 宁可在长打滑时投降，也不要让一个漂掉的 vx_imu 长期把 odom 带偏。
        if self._slip_max_hold > 0.0:
            if self._slip_level >= self._slip_hold:
                if self._slip_hold_t0 is None:
                    self._slip_hold_t0 = t
                elif t - self._slip_hold_t0 > self._slip_max_hold:
                    self._vx_imu = vx_wheel
                    self._slip_level *= 0.5
            else:
                self._slip_hold_t0 = None

        # 未打滑时让 vx_imu 缓慢跟随轮速，防止 IMU 积分长期漂移；
        # 打滑期间保持纯积分，此时它才是唯一可信的速度来源
        if self._slip_level < self._slip_hold:
            self._vx_imu += self._vx_imu_leak * (vx_wheel - self._vx_imu)

    def _r_vx_eff(self) -> float:
        """轮速观测噪声：打滑时放大，EKF 自动改为信任 IMU。"""
        return self._r_vx * (1.0 + self._slip_gain * self._slip_level)

    def _r_vx_imu_eff(self) -> float:
        """IMU 积分速度的观测噪声：打滑越严重越可信。"""
        return self._r_vx_imu / max(1e-3, self._slip_level)

    # ============================================================
    # 回调
    # ============================================================

    def _on_imu(self, msg: Imu):
        raw_wz = msg.angular_velocity.z
        raw_ax = self._pick_accel(msg)
        now = self.get_clock().now()

        if not self._bias_done:
            if self._bias_start is None:
                self._bias_start = now
                self.get_logger().info('估计 IMU 零偏中，请保持静止...')
            self._bias_buf.append(raw_wz)
            self._acc_bias_buf.append(raw_ax)
            if (len(self._bias_buf) >= self._bias_n or
                    (now - self._bias_start).nanoseconds / 1e9 >= self._bias_t):
                self._bias = sum(self._bias_buf) / len(self._bias_buf)
                self._accel_bias = sum(self._acc_bias_buf) / len(self._acc_bias_buf)
                self._bias_done = True
                # 标定期间没在积分，时间基准要清掉，避免第一帧 dt 过大
                self._last_t = None
                self._last_wheel_t = None
                self.get_logger().info(
                    f'IMU 零偏: wz={self._bias:.6f} rad/s, '
                    f'ax={self._accel_bias:.4f} m/s² ({len(self._bias_buf)} 帧)'
                )
            return

        # 去零偏 + 限幅（打滑/碰撞会产生加速度野值）
        ax = raw_ax - self._accel_bias
        self._ax = max(-self._accel_max, min(self._accel_max, ax))
        self._wz_imu = raw_wz - self._bias

        self._predict(self._stamp(msg.header.stamp))
        self._update(self._wz_imu, WZ, self._r_wz)

    def _on_wheel(self, msg: Odometry):
        vx = self._wheel_vx_sign * msg.twist.twist.linear.x
        wz = self._wheel_wz_sign * msg.twist.twist.angular.z
        t = self._stamp(msg.header.stamp)

        self._wheel_stamp_last = t
        self._predict(t)
        self._update_slip(vx, wz, t)
        self._update(vx, VX, self._r_vx_eff())

        # 打滑时把 IMU 积分速度作为 vx 的正向观测。
        # 只把 r_vx 放大是不够的：打滑期间 P_vx 只被 Q 注入、不再被轮速收缩，
        # 协方差会一路膨胀，卡尔曼增益重新变大，虚高轮速照样灌进来。
        # 必须给一个可信的观测源把 vx 主动拉住，P_vx 也才有得收缩。
        if self._slip_level > 1e-3:
            self._update(self._vx_imu, VX, self._r_vx_imu_eff())

    # ============================================================
    # 定时发布
    # ============================================================

    def _publish(self):
        if not self._init or not self._bias_done:
            return

        now = self.get_clock().now()
        self._predict(now.nanoseconds * 1e-9)

        x, y, yaw, vx, wz = self._x
        stamp = now.to_msg()
        q = self._yaw_to_quat(yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.angular.z = float(wz)

        p = self._P
        odom.pose.covariance[0] = float(p[X, X])
        odom.pose.covariance[7] = float(p[Y, Y])
        odom.pose.covariance[35] = float(p[YAW, YAW])
        odom.twist.covariance[0] = float(p[VX, VX])
        odom.twist.covariance[35] = float(p[WZ, WZ])

        self._pub.publish(odom)

        slip = Float32()
        slip.data = float(self._slip_level)
        self._pub_slip.publish(slip)

        if self._tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            t.transform.rotation = q
            self._tf.sendTransform(t)

    # ============================================================
    # 工具
    # ============================================================

    def _pick_accel(self, msg: Imu) -> float:
        a = msg.linear_acceleration
        v = getattr(a, self._accel_comp, a.x)
        return self._accel_sign * float(v)

    def _stamp(self, stamp) -> float:
        t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if t <= 0.0:
            # 驱动没打时间戳时回退到 ROS 时钟，避免 dt 恒为负
            return self.get_clock().now().nanoseconds * 1e-9
        return t

    @staticmethod
    def _yaw_to_quat(yaw: float) -> Quaternion:
        q = Quaternion()
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q


def main(args=None):
    rclpy.init(args=args)
    node = OdomEkfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
