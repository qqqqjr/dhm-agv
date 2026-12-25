#!/usr/bin/env python3
"""
corridor_track.py  (中线跟随程序 —— 接近开环的弱修正前进版)
-----------------------------------------------------------
订阅 corridor_viz 发布的 /corridor_center (CorridorCenter),
沿走廊中线前进, 但采用"接近开环"策略:

  * 保持直线前进是基础: 前进速度恒定, 不主动减速规划
  * 仅保留极小的航偏/横偏闭环修正 (k_phi/k_e 大幅压低);
    主要靠左右墙的物理约束把车身推回中线, 而不是控制器强拉
  * 航偏 phi 与横偏 e 仍被限制在上限内(limit_phi / limit_e),
    但控制器本身对它们的修正很弱, 不再剧烈改变航向
  * 角速度限幅 max_omega 压到很小, 禁止急转; 控制频率也降低,
    进一步减小高频修正带来的抖动
  * 中心线无效或超时 -> 立即停车, 绝不盲走
  * 近墙停车: margin(最近墙余量)跌破 margin_stop -> 停车等待, 恢复自动继续;
    limit_e(正式 0.05~0.07)/limit_phi 为兜底二级判据
  * 残差检测状态机: 快检 raw 差值(与补偿通道同基准, 按最近 wheel_odom
    时间戳+t_off 插值 IMU)10Hz 入 0.2s 滑窗; D1 窗内峰值超 detect_thresh,
    D2 低速失配(|v_wheel|>v_min 且 |a_imu|<a_min); 任一判据连续 N 帧
    进入锁存 -> 打滑/万向轮卡死, 停车保持; 全部判据低于滞环阈值保持
    M 帧退出。margin/limit_e/limit_phi 等安全判据保持瞬时语义, 不走状态机
  * 万向轮拖距(caster trail)偏航补偿: 残差 = 低通(w_imu按wheel_odom时间戳插值对齐
    - w_wheel编码器), 叠加反向补偿 omega -= g*k_residual*残差 (enable_trail_comp 可关);
    检测锁存期间 g=0 且冻结残差低通(防 d_slip 污染), 退出后 g 按 comp_fade_time
    线性爬回 1, 避免补偿台阶
  * 传感器预热: 启动后先只收数据+打日志+发零速度, odom/imu 都到达且稳定
    sensor_settle_time 后才启动控制环 (规避 DDS 发现 1~2s 的盲控窗口)
  * 轮速里程计频率耦合: 本节点一订阅 /wheel_odom, odom_node
    (serial_control) 会按订阅者节点名识别到 corridor_track, 自动把
    /wheel_odom 从 10Hz 升到 20Hz; 本节点退出即回落。本节点名必须保持
    corridor_track, 改名/换话题需同步 odom_node._auto_rate_tick;
    升频后 alpha_residual / residual_time_offset 需重新整定标定(当前值
    仍是 10Hz 时代标定)。
  * 调试趋势日志: 控制各环节(中心线有效性/近墙/检测状态机/大偏差/微调输出/倒车开环)
    每拍采样入窗, 每 debug_log_interval(默认 2s, 0=关闭)输出一次窗口汇总:
    各结局拍数 + 每信号 均值/σ(抖动)/最值/趋势(升/降/稳/抖), 低频但信息完整
  * 倒车开环模式(reverse=true): 不依赖中心线, 恒定速度直线后退,
    用于 narrow corridor back; 仅受 finish_distance / max_run_time / 外部 stop 限制。

走完自动结束(无需 Ctrl+C), 满足任一条件即停车并退出:
  * 行驶距离达到 finish_distance (>0 启用)
  * 已正常跟随后走廊消失(中心线持续无效)超过 finish_lost_time  -> 判定已走出窄道
  * 运行时间超过 max_run_time (>0 启用, 兜底)

运行(需先 ros2 run corridor_nav corridor_viz.py):
    ros2 run corridor_nav corridor_track.py
    # 自定义: 走 3.5 m 后自动结束
    ros2 run corridor_nav corridor_track.py --ros-args -p finish_distance:=3.5
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from corridor_nav.msg import CorridorCenter


class _WinStat:
    """调试窗口统计: 收集一个报告窗口内的信号样本,
    汇总 均值/标准差(抖动)/最值/趋势(后半窗均值 - 前半窗均值)。"""

    def __init__(self):
        self._xs = []

    def add(self, x):
        if x is not None:
            self._xs.append(float(x))

    @property
    def n(self):
        return len(self._xs)

    def reset(self):
        self._xs = []

    def fmt(self, nd=3, scale=1.0, unit=''):
        if not self._xs:
            return '无数据'
        xs = self._xs
        n = len(xs)
        mean = sum(xs) / n
        std = math.sqrt(sum((x - mean) ** 2 for x in xs) / n)
        lo, hi = min(xs), max(xs)
        h = n // 2
        d = (sum(xs[h:]) / (n - h) - sum(xs[:h]) / h) if n >= 4 else 0.0
        if abs(d) <= 0.5 * std:
            trend = '稳'
        else:
            trend = '升' if d > 0 else '降'
        rng = hi - lo
        if rng > 0.0 and std / rng > 0.34:
            trend += '/抖'
        f = lambda v: '%+.*f' % (nd, v * scale)
        return '均%s σ%s [%s,%s] %s%s' % (
            f(mean), '%.*f' % (nd, std * scale), f(lo), f(hi), trend, unit)


class CorridorTrack(Node):
    def __init__(self):
        super().__init__('corridor_track')

        # ---- 参数 ----
        self.declare_parameter('center_topic', 'corridor_center')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('stop_topic', 'corridor_stop')  # 编排服务的停车指令 (Bool, true=停车退出)
        # 控制频率降低, 配合“接近开环”的弱修正策略, 避免高频抖动
        self.declare_parameter('control_rate', 10.0)
        # 前进速度保持恒定, 作为窄道行进的基础; 不在这里做减速规划
        self.declare_parameter('v_forward', 0.10)          # 前进速度 m/s                                      原0.2
        # 角速度限幅大幅压低, 禁止剧烈航向变化, 只允许小修正
        self.declare_parameter('max_omega', 0.08)          # 角速度限幅 rad/s                                  原0.3->0.2->0.08
        self.declare_parameter('limit_phi', 0.12)          # 允许的最大航偏 rad (~6.9°), 超过视为大角度, 停车
        """允许的最大横偏 m: 调试期 0.18 是放宽容错; 正式场景(左右各 0.1m,
        侧向总行程 10cm)必须压到 0.05~0.07——0.18 意味着允许偏出中心线 18cm,
        墙先于停车触发。阈值取下限+2~3cm 噪声余量(e 实测噪声 ±0.01~0.02m), 从 0.05 起步往上试"""
        self.declare_parameter('limit_e', 0.05)            # 允许的最大横偏 m, 超过视为偏离过大, 停车
        self.declare_parameter('lost_timeout', 0.4)        # 中心线无效超时 s -> 停车
        # 微调闭环增益: 压到接近开环, 只保留极小的修正量,
        # 主要靠左右墙物理约束保持直线, 不再强追 e/phi 收敛
        self.declare_parameter('k_phi', 0.3)               # 航偏修正增益 (omega = k_phi * phi)              原1.2
        self.declare_parameter('k_e', 0.1)                 # 横偏修正增益 (omega += k_e * e)                 原0.6
        """万向轮拖距(caster trail)偏航补偿: 拖距回正力矩持续推偏航,
        残差 = 低通(omega_imu - omega_wheel编码器) 捕捉该稳态扰动, 叠加反向补偿
        注意: w_wheel 必须来自纯编码器推算的 /wheel_odom;
              /odom 是 wt61_imu EKF 融合产物(角速度由 IMU 主导), 用它残差恒≈0"""
        self.declare_parameter('enable_trail_comp', True)  # 拖距偏航补偿开关
        self.declare_parameter('imu_topic', '/imu')        # IMU 话题 (取 angular_velocity.z)
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')  # 纯编码器轮速里程计话题
        """频率耦合(改这里必须同步 odom_node): 本节点一订阅 /wheel_odom,
        serial_control/serial_control/odom_node.py 会按订阅者节点名识别到
        corridor_track, 自动把发布频率从 10Hz 升到 20Hz (publish_rate_corridor
        参数); 本节点退出即回落。若修改本节点名(必须保持叫 corridor_track)、
        wheel_odom_topic 或订阅关系, 需同步检查 odom_node 的 _auto_rate_tick。
        本节点的残差低通/时间对齐参数均按 10Hz 时代标定, 升 20Hz 后
        alpha_residual / residual_time_offset 需重新整定标定。"""
        self.declare_parameter('k_residual', 0.2)          # 残差补偿增益 (<1, 防反馈震荡; 符号验证(TODO 1)未过先低增益, 验证后再拉 0.5)
        """时间对齐: /wheel_odom 只有 10Hz 且与 IMU 存在传输错位, 直接相减会把
        "角速度变化率 x 时间错位"当成残差(振荡时高达 0.03 rad/s, 量级与真扰动相当)。
        做法: 缓存 IMU 样本, 在 wheel_odom 到达时按其 header 时间戳线性插值取
        同一时刻的 w_imu, 再求差; 残差低通也在此时更新(10Hz)。"""
        self.declare_parameter('alpha_residual', 0.2)      # 残差低通系数 (10Hz 更新下时间常数约 0.45s)
        """residual_time_offset 本车已标定为 -0.1s (编码器串口链比 IMU 慢约 0.1s,
        不补偿则残差含 ~0.1*dw/dt 的伪影); 换底盘/换驱动时需重新标定"""
        self.declare_parameter('residual_time_offset', -0.1)  # 补偿 wheel_odom 固定延迟 s
        self.declare_parameter('comp_log_interval', 0.1)   # 残差/补偿日志节流间隔 s
        self.declare_parameter('debug_log_interval', 2.0)    # 控制调试窗口日志间隔 s, 0=关闭
        """传感器预热: 订阅先跑起来收数据+打日志, 数据稳定后才启动控制环
        (DDS 发现需 1~2s, 不预热则控制环启动初期 w_wheel/w_imu 全为 None)"""
        self.declare_parameter('sensor_settle_time', 0.5)    # 首条数据到达后再稳定这么久启动控制
        self.declare_parameter('sensor_warmup_timeout', 3.0) # 预热最长等待 s, 超时强制启动控制
        self.declare_parameter('warmup_log_interval', 0.1)   # 预热日志节流间隔 s
        """残差检测状态机: 补偿走慢信号(低通, 10Hz 下滞后~0.35s)没问题, 但安全检测
        必须用快信号——对齐后的 raw 差值在控制节拍(10Hz)入滑窗, 0.2s 窗口
        2 个样本; 1cm 裕量 0.1m/s 车速预算仅 0.1s, 等低通出来已经撞了。
        D1(窗内峰值)与 D2(低速失配)任一连续 enter_frames 帧进入锁存, 停车保持;
        全部判据低于滞环阈值保持 exit_frames 帧才退出, 退出后补偿渐变爬回。
        margin/limit_e/limit_phi 等安全判据保持瞬时语义, 不走本状态机"""
        self.declare_parameter('detect_enable', True)        # 残差检测(打滑/卡轮)状态机开关
        self.declare_parameter('detect_window', 0.2)         # 滑窗时长 s
        self.declare_parameter('detect_thresh', 0.05)        # D1 进入阈值: 窗内 |raw| 峰值 rad/s
        self.declare_parameter('detect_thresh_off', 0.03)    # D1 滞环退出阈值 rad/s (锁存期间判退出用)
        self.declare_parameter('detect_enter_frames', 2)     # 连续 N 帧成立进入锁存 (模型: 2~3)
        self.declare_parameter('detect_exit_frames', 5)      # 低于滞环阈值保持 M 帧退出 (模型: >=5)
        """D2 低速失配: 轮速在转但车身无加速度 -> 打滑空转。a_imu 取 x 分量
        (合模含 z 轴重力, 底盘俯仰时污染阈值); v_min/a_min 待推车实验标定,
        a_min 须高于静止噪声且低于正常行驶振动, 未标定前误触发方向是停车, 安全"""
        self.declare_parameter('d2_enable', True)            # D2 低速失配判据开关
        self.declare_parameter('d2_v_min', 0.05)             # D2: |v_wheel| 下限 m/s
        self.declare_parameter('d2_a_min', 0.03)             # D2: |a_imu.x| 上限 m/s^2
        """补偿门控: 检测锁存期间 g=0 且冻结残差低通(防 d_slip 污染),
        退出锁存后 g 在 fade_time 内从 0 线性爬回 1, 避免补偿台阶"""
        self.declare_parameter('comp_fade_time', 1.5)        # 退出锁存后补偿渐变时长 s (模型: 1~2)
        """近墙停车: margin(最近墙余量)是直接物理量, 跌破阈值停车等待(非锁死,
        条件恢复自动继续), 优先级与 limit_e 兜底同级。正式场景净裕量仅 ~1cm,
        阈值取 2~3cm(别更小): 雷达噪声 + 检测一帧响应 + 跌破阈值到停车执行
        之间车还会走 ~1cm, 都要算进阈值"""
        self.declare_parameter('margin_stop', 0.02)          # margin 停车阈值 m (正式 0.02~0.03)
        # 倒车模式: 不依赖实时中心线, 恒定速度直线后退, 用于 narrow corridor back
        self.declare_parameter('reverse', False)             # true=倒车开环模式

        # ---- 走完自动结束 ----
        self.declare_parameter('odom_topic', '/odom')      # 里程计话题(用于累计行驶距离)
        self.declare_parameter('finish_distance', 0.0)     # 行驶距离达到此值(m)即结束, 0=不启用
        self.declare_parameter('finish_lost_time', 3.0)    # 跟随后中心线持续失效超过此值(s)判定走出窄道, 0=不启用
        self.declare_parameter('lost_exit_min_dist', 1)  # 至少行驶这么远(m)才允许用"走廊消失"判定结束            原0.5
        self.declare_parameter('max_run_time', 0.0)        # 最长运行时间(s)兜底, 0=不启用

        p = lambda n: self.get_parameter(n).value
        self.center_topic = p('center_topic')
        self.cmd_topic = p('cmd_topic')
        self.stop_topic = p('stop_topic')
        self.control_rate = float(p('control_rate'))
        self.v_forward = float(p('v_forward'))
        self.max_omega = float(p('max_omega'))
        self.limit_phi = float(p('limit_phi'))
        self.limit_e = float(p('limit_e'))
        self.lost_timeout = float(p('lost_timeout'))
        self.k_phi = float(p('k_phi'))
        self.k_e = float(p('k_e'))
        self.enable_trail_comp = bool(p('enable_trail_comp'))
        self.imu_topic = p('imu_topic')
        self.wheel_odom_topic = p('wheel_odom_topic')
        self.k_residual = float(p('k_residual'))
        self.alpha_residual = float(p('alpha_residual'))
        self.residual_time_offset = float(p('residual_time_offset'))
        self.comp_log_interval = float(p('comp_log_interval'))
        self.debug_log_interval = float(p('debug_log_interval'))
        self.sensor_settle_time = float(p('sensor_settle_time'))
        self.sensor_warmup_timeout = float(p('sensor_warmup_timeout'))
        self.warmup_log_interval = float(p('warmup_log_interval'))
        self.detect_enable = bool(p('detect_enable'))
        self.detect_window = float(p('detect_window'))
        self.detect_thresh = float(p('detect_thresh'))
        self.detect_thresh_off = float(p('detect_thresh_off'))
        self.detect_enter_frames = int(p('detect_enter_frames'))
        self.detect_exit_frames = int(p('detect_exit_frames'))
        self.d2_enable = bool(p('d2_enable'))
        self.d2_v_min = float(p('d2_v_min'))
        self.d2_a_min = float(p('d2_a_min'))
        self.comp_fade_time = float(p('comp_fade_time'))
        self.margin_stop = float(p('margin_stop'))
        self.reverse = bool(p('reverse'))
        self.odom_topic = p('odom_topic')
        self.finish_distance = float(p('finish_distance'))
        self.finish_lost_time = float(p('finish_lost_time'))
        self.lost_exit_min_dist = float(p('lost_exit_min_dist'))
        self.max_run_time = float(p('max_run_time'))

        mode = '倒车开环' if self.reverse else '微调跟随'
        self.get_logger().info(
            'corridor_track(%s) 就绪' % mode)
        self.get_logger().info(
            '走完自动结束: finish_distance=%.2f m | finish_lost_time=%.1f s '
            '(至少行驶 %.2f m 后生效) | max_run_time=%.1f s'
            % (self.finish_distance, self.finish_lost_time,
               self.lost_exit_min_dist, self.max_run_time))

        # ---- 接口 ----
        self.center_sub = self.create_subscription(
            CorridorCenter, self.center_topic, self._center_cb, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_cb, 10)
        # 纯编码器轮速里程计: 拖距扰动不出现在其中, 残差的 wheel 端必须用它
        self.wheel_odom_sub = self.create_subscription(
            Odometry, self.wheel_odom_topic, self._wheel_odom_cb, 10)
        # IMU 驱动普遍发布 best-effort QoS, 必须用 sensor_data 配置订阅
        self.imu_sub = self.create_subscription(
            Imu, self.imu_topic, self._imu_cb, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.stop_sub = self.create_subscription(
            Bool, self.stop_topic, self._stop_cb, 10)

        # ---- 状态 ----
        self.e = 0.0
        self.phi = 0.0
        self.dist_l = -1.0
        self.dist_r = -1.0
        self.margin = -1.0
        self.has_center = False
        self.last_center_time = None

        # ---- 拖距补偿状态 ----
        self.w_wheel = None       # 编码器推算角速度 rad/s (来自 /wheel_odom twist)
        self.v_wheel = None       # 编码器推算线速度 m/s (D2 判据用)
        self.w_imu = None         # 最新 IMU 角速度 rad/s (原始, 仅日志参考)
        self.a_imu = None         # 最新 IMU 线加速度 x 分量 m/s^2 (D2 判据用)
        self.w_imu_aligned = None  # 按 wheel_odom 时间戳插值对齐后的 w_imu
        self.psi_dot_residual = 0.0  # 低通后的偏航残差 rad/s
        self._comp_warned = False
        # IMU 样本缓存 (header 时间戳秒, w), 供按 wheel_odom 时间戳插值
        self._imu_buf = deque(maxlen=1000)
        # 最近一次 wheel_odom 的 header 时间戳秒: 快检与补偿共用同一插值基准
        self._last_wheel_stamp = None
        # 快检测滑窗: (采样时刻秒, raw 差值), 控制节拍 10Hz 入窗
        self._raw_win = deque()
        self._margin_warn_t = None

        # ---- 检测状态机 ----
        self.detect_flag = False  # 锁存标志: True=停车保持, 并冻结补偿低通
        self._enter_cnt = 0       # 判据连续成立帧数 (达到 enter_frames 进入锁存)
        self._exit_cnt = 0        # 判据低于滞环阈值的连续帧数 (保持 exit_frames 退出)
        self._t_exit = None       # 最近一次退出锁存的时刻 (补偿渐变计时起点)

        # ---- 传感器预热状态 ----
        """订阅在 __init__ 已创建, 数据一发现就会进回调;
        预热阶段只接收+打日志+发零速度, 数据稳定后才创建控制定时器"""
        self.wheel_first_t = None    # odom 首条数据时刻
        self.imu_first_t = None      # imu 首条数据时刻
        self.wheel_count = 0         # 预热期 odom 累计条数(用于日志展示到达率)
        self.imu_count = 0
        self._warmup_t0 = self.get_clock().now()
        self._warmup_log_t = 0.0
        self.control_started = False

        # ---- 结束判定状态 ----
        self.odom = None              # 最近里程计位姿 (x, y)
        self.travelled = 0.0          # 累计行驶距离 m
        self.had_valid = False        # 是否曾经正常跟随过(用于区分"还没进窄道"和"已走出窄道")
        self.lost_since = None        # 中心线开始失效的时刻
        self.start_time = self.get_clock().now()
        self.finished = False         # 走完标志, 由 main 的 spin 循环检测后退出
        self.finish_reason = ''
        self._odom_warned = False

        # ---- 控制调试窗口统计 (低频趋势日志) ----
        self._dbg_t0 = None          # 当前统计窗口起点
        self._dbg_ticks = 0          # 窗口内控制拍数
        self._dbg_outcomes = {}      # 各结局(跟随/各类停车)拍数
        self._dbg_peak = None        # 本拍快检滑窗峰值 (未运行到检测环节为 None)
        self._dbg_d1 = 0             # 窗口内 D1/D2 命中拍数
        self._dbg_d2 = 0
        self._dbg_latch_in = 0       # 窗口内检测锁存进入/退出次数
        self._dbg_latch_out = 0
        self._st_e = _WinStat()
        self._st_phi = _WinStat()
        self._st_margin = _WinStat()
        self._st_omega = _WinStat()
        self._st_comp = _WinStat()
        self._st_g = _WinStat()
        self._st_residual = _WinStat()
        self._st_raw_peak = _WinStat()
        self._st_v_wheel = _WinStat()
        self._st_w_wheel = _WinStat()
        self._st_w_imu = _WinStat()

        # 先跑预热定时器(收数据+打日志), 控制定时器由预热完成后创建
        self._warmup_timer = self.create_timer(
            1.0 / self.control_rate, self._warmup_tick)

    # ------------------------------------------------------------------ #
    def _warmup_tick(self):
        """预热阶段: 持续发零速度保平安, 节流打印各数据源到达情况;
        odom 与 imu 首条数据都到达且稳定 settle_time 后(或超时), 启动控制环。"""
        twist = Twist()
        self.cmd_pub.publish(twist)

        now = self.get_clock().now()
        elapsed = (now - self._warmup_t0).nanoseconds / 1e9

        if elapsed - self._warmup_log_t >= self.warmup_log_interval:
            self._warmup_log_t = elapsed
            odom_st = ('%.1fs前到达 x%d' % (elapsed - self._odom_first_s, self.wheel_count)
                       if self.wheel_first_t is not None else '未到达')
            imu_st = ('%.1fs前到达 x%d' % (elapsed - self._imu_first_s, self.imu_count)
                      if self.imu_first_t is not None else '未到达')
            self.get_logger().info(
                '[预热] 已等 %.1fs | wheel_odom: %s | imu: %s'
                % (elapsed, odom_st, imu_st))

        # 两个数据源都必须有首条数据, 且最晚到达者再稳定 settle_time 才就绪
        both_arrived = self.wheel_first_t is not None and \
            self.imu_first_t is not None
        settled = both_arrived and \
            (now - max(self.wheel_first_t, self.imu_first_t)).nanoseconds / 1e9 \
            >= self.sensor_settle_time
        if settled or elapsed >= self.sensor_warmup_timeout:
            if not settled:
                missing = []
                if self.wheel_first_t is None:
                    missing.append(self.wheel_odom_topic)
                if self.imu_first_t is None:
                    missing.append(self.imu_topic)
                self.get_logger().warning(
                    '[预热] 等待 %.1fs %s 仍未到达, 超时强制启动控制'
                    % (elapsed, '/'.join(missing)))
            else:
                self.get_logger().info(
                    '[预热] 传感器就绪(wheel_odom x%d, imu x%d), 等待 %.1fs 后启动控制'
                    % (self.wheel_count, self.imu_count, elapsed))
            self._warmup_timer.cancel()
            self.control_started = True
            self._comp_log_t0 = self.get_clock().now()  # 控制启动即输出首条残差日志
            self.create_timer(1.0 / self.control_rate, self._control_tick)

    def _odom_cb(self, msg: Odometry):
        """累计行驶距离(用于"走完多长就结束"判定)。注意 /odom 是 EKF 融合产物,
        角速度不可用于拖距残差; 残差的 wheel 端见 _wheel_odom_cb。"""
        pos = msg.pose.pose.position
        x, y = float(pos.x), float(pos.y)
        if self.odom is None:
            self.odom = (x, y)
            return
        px, py = self.odom
        self.travelled += math.hypot(x - px, y - py)
        self.odom = (x, y)

    @staticmethod
    def _stamp_sec(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _interp_imu(self, t):
        """在 IMU 样本缓存中按时间戳线性插值取 w_imu; 超出缓存范围返回 None。"""
        buf = self._imu_buf
        if len(buf) < 2 or t < buf[0][0] or t > buf[-1][0]:
            return None
        # 样本少且单调, 线性扫即可 (136Hz x ~7s 也才约 1000 条)
        for i in range(len(buf) - 1, 0, -1):
            t1, w1 = buf[i]
            t0, w0 = buf[i - 1]
            if t0 <= t <= t1:
                if t1 - t0 < 1e-9:
                    return w1
                return w0 + (w1 - w0) * (t - t0) / (t1 - t0)
        return None

    def _imu_cb(self, msg: Imu):
        """取 IMU 角速度(绕 z 轴), 缓存带时间戳的样本供残差插值对齐。"""
        self.w_imu = float(msg.angular_velocity.z)
        self.a_imu = float(msg.linear_acceleration.x)  # D2 用 x 分量, 合模含 z 轴重力
        self._imu_buf.append((self._stamp_sec(msg.header.stamp), self.w_imu))
        if self.imu_first_t is None:
            self.imu_first_t = self.get_clock().now()
            self._imu_first_s = (self.imu_first_t - self._warmup_t0).nanoseconds / 1e9
        self.imu_count += 1

    def _wheel_odom_cb(self, msg: Odometry):
        """纯编码器轮速里程计: 取 twist.angular.z 作为残差的 wheel 端。
        编码器只反映驱动轮运动, 万向轮拖距带动的偏航不会出现在其中,
        因此 (w_imu - w_wheel) 才包含拖距扰动。
        残差在此计算: 按本消息 header 时间戳(+固定偏移)在 IMU 缓存里插值取
        同一时刻的 w_imu, 消除 10Hz 更新率与传输错位带来的伪残差。"""
        self.w_wheel = float(msg.twist.twist.angular.z)
        self.v_wheel = float(msg.twist.twist.linear.x)  # D2 低速失配判据用
        if self.wheel_first_t is None:
            self.wheel_first_t = self.get_clock().now()
            self._odom_first_s = (self.wheel_first_t - self._warmup_t0).nanoseconds / 1e9
        self.wheel_count += 1

        # 快检与补偿共用同一插值基准: 记录本消息时间戳, 供控制节拍里的快检使用
        self._last_wheel_stamp = self._stamp_sec(msg.header.stamp)
        t_w = self._last_wheel_stamp + self.residual_time_offset
        w_aligned = self._interp_imu(t_w)
        if w_aligned is not None:
            self.w_imu_aligned = w_aligned
            raw = w_aligned - self.w_wheel
            """检测锁存期间冻结低通: 打滑时残差被 d_slip 污染, 冻结保持退出前值,
            解除锁存后由 g 渐变消台阶 (模型第六层门控); 正常态持续更新"""
            if not self.detect_flag:
                self.psi_dot_residual = (1.0 - self.alpha_residual) * self.psi_dot_residual \
                    + self.alpha_residual * raw

    def _center_ok(self, now):
        """中心线当前是否可用, 返回 (ok, reason)。"""
        if self.last_center_time is None:
            return False, 'no_msg'
        if not self.has_center:
            return False, 'invalid'
        dt = (now - self.last_center_time).nanoseconds / 1e9
        if dt > self.lost_timeout:
            return False, 'timeout'
        return True, ''

    def _check_finish(self, now):
        """判定是否已走完窄道; 走完则停车并置 finished 标志。返回 True 表示本 tick 结束。"""
        # 1) 行驶距离达标 (最直观: 已知窄道长度)
        if self.finish_distance > 0.0 and self.travelled >= self.finish_distance:
            self._finish('已行驶 %.2f m, 达到设定的窄道长度 %.2f m'
                         % (self.travelled, self.finish_distance))
            return True

        # 2) 运行时间兜底
        if self.max_run_time > 0.0:
            run_t = (now - self.start_time).nanoseconds / 1e9
            if run_t >= self.max_run_time:
                self._finish('运行达到最大时长 %.1f s' % run_t)
                return True

        # 3) 正常跟随过且确实在走, 之后走廊持续消失 -> 判定已走出窄道
        if self.finish_lost_time > 0.0 and self.had_valid:
            if self.odom is None and not self._odom_warned:
                self._odom_warned = True
                self.get_logger().warn(
                    '[结束判定] 无 %s 数据, 无法按距离屏蔽误判, 仅靠消失时长判定'
                    % self.odom_topic)
            moved_enough = (self.odom is None) or \
                (self.travelled >= self.lost_exit_min_dist)
            if moved_enough:
                ok, _ = self._center_ok(now)
                if not ok:
                    if self.lost_since is None:
                        self.lost_since = now
                    lost_t = (now - self.lost_since).nanoseconds / 1e9
                    if lost_t >= self.finish_lost_time:
                        self._finish(
                            '中心线已消失 %.1f s (阈值 %.1f s), 判定已走出窄道'
                            % (lost_t, self.finish_lost_time))
                        return True
                else:
                    self.lost_since = None
        return False

    def _finish(self, reason):
        """停车并把 finished 置位, 由 main 的 spin 循环安全退出(不在回调里 shutdown)。"""
        twist = Twist()
        for _ in range(3):
            self.cmd_pub.publish(twist)
        self.finish_reason = reason
        self.finished = True
        self.get_logger().info(
            '[完成] %s (共行驶 %.2f m) -> 停车并退出 corridor_track'
            % (reason, self.travelled))

    def _stop_cb(self, msg: Bool):
        """编排服务的停车指令: 复用走完停车逻辑, 由 main 的 spin 循环安全退出。
        走 ROS 通道而非进程信号, 无论本节点被 python3 直接拉起还是经 ros2 run
        包装层拉起都能收到 (与 agv_nav 执行层的协作式 stop 同理)。"""
        if not msg.data or self.finished:
            return
        self.get_logger().warning('[指令] 收到 stop, 停车并退出 corridor_track')
        self._finish('收到外部 stop 指令')

    def _dbg(self, now, outcome, extra=None):
        """控制调试统计入口: 每拍记录信号样本与结局分类,
        距上次报告满 debug_log_interval 则输出一次窗口汇总并重置。"""
        if self._dbg_t0 is None:
            self._dbg_t0 = now
        self._dbg_ticks += 1
        self._dbg_outcomes[outcome] = self._dbg_outcomes.get(outcome, 0) + 1
        self._st_e.add(self.e)
        self._st_phi.add(self.phi)
        self._st_margin.add(self.margin if self.margin >= 0.0 else None)
        self._st_v_wheel.add(self.v_wheel)
        self._st_w_wheel.add(self.w_wheel)
        self._st_w_imu.add(self.w_imu_aligned)
        self._st_residual.add(self.psi_dot_residual)
        self._st_raw_peak.add(self._dbg_peak)
        if extra:
            self._st_omega.add(extra.get('omega'))
            self._st_comp.add(extra.get('comp'))
            self._st_g.add(extra.get('g'))
        if self.debug_log_interval <= 0.0:
            return
        if (now - self._dbg_t0).nanoseconds / 1e9 >= self.debug_log_interval:
            self._dbg_report(now)

    def _dbg_report(self, now):
        """输出本窗口汇总并重置: 结局分布 + 每信号 均值/σ/最值/趋势。"""
        dt = (now - self._dbg_t0).nanoseconds / 1e9
        oc = ' '.join('%s:%d' % kv for kv in
                      sorted(self._dbg_outcomes.items(), key=lambda kv: -kv[1]))
        lines = ['[控制] %.1fs/%d拍 | %s' % (dt, self._dbg_ticks, oc)]
        lines.append('  e: %s | phi: %s'
                     % (self._st_e.fmt(),
                        self._st_phi.fmt(nd=1, scale=57.2958, unit='°')))
        lines.append('  margin: %s' % self._st_margin.fmt())
        lines.append('  检测: raw峰 %s | D1中%d拍 D2中%d拍 锁存入%d/出%d'
                     % (self._st_raw_peak.fmt(), self._dbg_d1, self._dbg_d2,
                        self._dbg_latch_in, self._dbg_latch_out))
        if self._st_omega.n:
            lines.append('  ω: %s | 补偿: %s | g: %s'
                         % (self._st_omega.fmt(), self._st_comp.fmt(),
                            self._st_g.fmt(nd=2)))
        lines.append('  v轮: %s | w轮: %s | w_imu(对齐): %s | 残差: %s'
                     % (self._st_v_wheel.fmt(nd=2), self._st_w_wheel.fmt(),
                        self._st_w_imu.fmt(), self._st_residual.fmt()))
        self.get_logger().info('\n'.join(lines))
        self._dbg_t0 = now
        self._dbg_ticks = 0
        self._dbg_outcomes = {}
        self._dbg_d1 = self._dbg_d2 = 0
        self._dbg_latch_in = self._dbg_latch_out = 0
        for st in (self._st_e, self._st_phi, self._st_margin, self._st_omega,
                   self._st_comp, self._st_g, self._st_residual,
                   self._st_raw_peak, self._st_v_wheel, self._st_w_wheel,
                   self._st_w_imu):
            st.reset()

    def _center_cb(self, msg: CorridorCenter):
        self.last_center_time = self.get_clock().now()
        self.has_center = bool(msg.valid)
        if not msg.valid:
            return
        self.had_valid = True
        self.e = float(msg.e)
        self.phi = float(msg.phi)
        self.dist_l = float(msg.dist_l)
        self.dist_r = float(msg.dist_r)
        self.margin = float(msg.margin)

    def _control_tick(self):
        if self.finished:
            return
        twist = Twist()
        now = self.get_clock().now()
        self._dbg_peak = None

        # 0) 走完判定: 满足即停车并结束节点(无需 Ctrl+C)
        if self._check_finish(now):
            return

        # 倒车开环模式: 不依赖中心线, 恒定速度直线后退, 仅受距离/时间/外部 stop 限制
        if self.reverse:
            twist.linear.x = -self.v_forward
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            self._dbg(now, '倒车开环', {'omega': 0.0, 'comp': 0.0, 'g': 1.0})
            return

        # 1) 完全没收到过消息 / 中心线无效 / 超时 -> 停车
        if self.last_center_time is None:
            self.cmd_pub.publish(twist)
            self._dbg(now, '无消息')
            return
        if not self.has_center:
            self.cmd_pub.publish(twist)
            self._dbg(now, '无效')
            return
        if (now - self.last_center_time).nanoseconds / 1e9 > self.lost_timeout:
            self.cmd_pub.publish(twist)
            self._dbg(now, '超时')
            return

        """2) 近墙停车: margin(最近墙余量, 直接物理量)跌破阈值 -> 停车等待,
        条件恢复自动继续; 与 limit_e 兜底同级, 正式场景下它先于撞墙触发"""
        if self.margin >= 0.0 and self.margin < self.margin_stop:
            self.cmd_pub.publish(twist)
            if self._margin_warn_t is None or \
                    (now - self._margin_warn_t).nanoseconds / 1e9 > 0.5:
                self._margin_warn_t = now
                self.get_logger().warn(
                    '[停车] 近墙: margin=%.3f m < 阈值 %.3f m, 停车等待'
                    % (self.margin, self.margin_stop))
            self._dbg(now, '近墙停')
            return

        """2b) 残差检测状态机: D1(滑窗峰值) / D2(低速失配), N 帧进 M 帧出, 锁存停车。
        快检残差与补偿通道同基准: 按最近一次 wheel_odom 时间戳(+t_off)插值 IMU,
        减保持的 w_wheel; 两通道共用同一对齐对, 快检即补偿残差的未低通版本。
        与补偿通道分离: 补偿用低通慢信号(稳), 检测必须用快信号
        (1cm 裕量 0.1m/s 时预算 0.1s, 慢信号滞后 ~0.2s 来不及)。"""
        t_now = now.nanoseconds * 1e-9
        if self._last_wheel_stamp is not None and len(self._imu_buf) >= 2:
            fast_imu = self._interp_imu(self._last_wheel_stamp + self.residual_time_offset)
            if fast_imu is not None:
                self._raw_win.append((t_now, fast_imu - self.w_wheel))
        while self._raw_win and t_now - self._raw_win[0][0] > self.detect_window:
            self._raw_win.popleft()
        # D1: 窗内 |raw| 峰值; 未锁存用进入阈值, 锁存期间用滞环退出阈值
        peak = max((abs(w) for _, w in self._raw_win), default=0.0)
        self._dbg_peak = peak if self._raw_win else None
        d1 = bool(self._raw_win) and peak > \
            (self.detect_thresh_off if self.detect_flag else self.detect_thresh)
        # D2: 轮速在转但车身无加速度 -> 打滑空转
        d2 = self.d2_enable and self.v_wheel is not None and self.a_imu is not None \
            and abs(self.v_wheel) > self.d2_v_min and abs(self.a_imu) < self.d2_a_min
        if d1:
            self._dbg_d1 += 1
        if d2:
            self._dbg_d2 += 1
        if not self.detect_enable:
            self.detect_flag = False
            self._enter_cnt = 0
            self._exit_cnt = 0
        elif not self.detect_flag:
            self._enter_cnt = self._enter_cnt + 1 if (d1 or d2) else 0
            if self._enter_cnt >= self.detect_enter_frames:
                self.detect_flag = True
                self._enter_cnt = 0
                self._dbg_latch_in += 1
                self.get_logger().warn(
                    '[检测] 锁存: %s 连续 %d 帧成立 (峰值 %.3f rad/s), 停车保持并冻结补偿低通'
                    % ('D1' if d1 else 'D2', self.detect_enter_frames, peak))
        else:
            self._exit_cnt = 0 if (d1 or d2) else self._exit_cnt + 1
            if self._exit_cnt >= self.detect_exit_frames:
                self.detect_flag = False
                self._exit_cnt = 0
                self._t_exit = now
                self._dbg_latch_out += 1
                self.get_logger().warn(
                    '[检测] 解除: 判据低于滞环阈值保持 %d 帧, 补偿在 %.1f s 内渐变恢复'
                    % (self.detect_exit_frames, self.comp_fade_time))
        if self.detect_flag:
            self.cmd_pub.publish(twist)
            self._dbg(now, '检测锁存')
            return

        # 3) 大角度 / 大横偏 -> 不允许大转弯, 直接停车等待检测/手动介入
        aphi = abs(self.phi)
        aep = abs(self.e)
        if aphi > self.limit_phi or aep > self.limit_e:
            self.cmd_pub.publish(twist)
            self.get_logger().warn(
                '[停车] 偏差过大, 拒绝大角度修正: phi=%.1f deg(限%.1f) e=%.3f m(限%.3f)'
                % (math.degrees(self.phi), math.degrees(self.limit_phi),
                   self.e, self.limit_e))
            self._dbg(now, '大偏差停')
            return

        # 4) 仅微调: omega = k_phi*phi + k_e*e [- g*k_residual*残差], 限幅, 恒定前进
        omega = self.k_phi * self.phi + self.k_e * self.e

        """4a) 万向轮拖距偏航观测与补偿:
        残差已在 _wheel_odom_cb 内按时间戳插值对齐后低通更新(锁存期间冻结);
        此处只读取+节流日志(即使关了补偿也打印, 便于纯观测采集数据);
        仅 enable_trail_comp=true 时叠加反向补偿。
        门控 g: 解除锁存后 comp_fade_time 内从 0 线性爬回 1, 避免补偿台阶;
        锁存期间本分支不可达(detect_flag 已在 2b 停车返回), 冻结在回调里完成"""
        comp = 0.0
        g = 1.0
        if self.w_imu_aligned is not None and self.w_wheel is not None:
            if self.enable_trail_comp:
                if self._t_exit is not None:
                    dt_exit = (now - self._t_exit).nanoseconds / 1e9
                    if dt_exit < self.comp_fade_time:
                        g = dt_exit / self.comp_fade_time
                    else:
                        self._t_exit = None  # 渐变结束, 回到正常态 g=1
                comp = g * self.k_residual * self.psi_dot_residual
                omega -= comp
            log_dt = (now - self._comp_log_t0).nanoseconds / 1e9
            if log_dt >= self.comp_log_interval:
                self._comp_log_t0 = now
                self.get_logger().info(
                    '[拖距] v=%.2f w_imu(对齐)=%+.3f w_wheel=%+.3f '
                    '残差=%+.3f rad/s g=%.2f 补偿=%+.3f %s'
                    % (self.v_forward, self.w_imu_aligned, self.w_wheel,
                       self.psi_dot_residual, g, comp,
                       'ON' if self.enable_trail_comp else 'OFF'))
        elif not self._comp_warned:
            self._comp_warned = True
            self.get_logger().warn(
                '[拖距补偿] 缺少 %s 或 %s 角速度数据, 观测与补偿均未生效'
                % (self.imu_topic, self.wheel_odom_topic))

        omega = max(-self.max_omega, min(self.max_omega, omega))
        self._dbg(now, '跟随', {'omega': omega, 'comp': comp, 'g': g})
        twist.linear.x = self.v_forward
        twist.angular.z = omega

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = CorridorTrack()
    try:
        # 用 spin_once 轮询, 检测到"走完"标志后自动安全退出 (与 corridor_follower 一致)
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

# ------------------------------------------------------------------ #
"""TODO (拖距补偿待验证项, 实车验证后逐项确认并删除):
 1. 符号验证: 关补偿(enable_trail_comp:=false)跑一次直线, 记录残差,
    确认拖距偏航方向与 omega -= k_residual*residual 的抵消方向一致;
    IMU 装反或 /wheel_odom 符号约定相反时补偿会放大扰动。
 2. ~~/odom 来源确认~~ 已确认: /odom 是 wt61_imu EKF 融合产物(角速度
    IMU 主导, 残差恒≈0); w_wheel 已改读纯编码器 /wheel_odom。
    若换底盘, 需重新确认 wheel_odom_topic 指向纯编码器里程计。
 3. imu_topic 确认: 默认 /imu, 按实际话题名启动时 -p imu_topic:=<name>。
 4. 增益整定: 先用 k_residual:=0.2 低增益试跑, 正常再拉到 0.5;
    若 phi 收敛变慢, 检查补偿是否占满 max_omega 限幅(0.2 rad/s),
    考虑提 max_omega 或给补偿项加独立小限幅。
 5. 滤波参数: alpha_residual(0.2, 10Hz 更新时间常数约 0.45s) 太慢则补偿滞后,
    太快则误吃正常修正, 与 k_residual 成组整定。
 6. ~~时间对齐验证~~ 已标定: 编码器串口链比 IMU 慢约 0.1s,
    residual_time_offset 默认 -0.1 已烘焙; 换底盘/换驱动需重新标定
    (判据: 残差仍与 dw/dt 同相摆动时调 offset, 每次 ±0.02 微调)。"""
