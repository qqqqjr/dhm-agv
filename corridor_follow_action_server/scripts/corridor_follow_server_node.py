#!/usr/bin/env python3
"""
corridor_follow_server_node.py
--------------------------------
单传感器(默认 /scan)窄道居中跟随节点。

思路:
  1. 入口前: /scan 已经能看到前方窄道两侧的墙(通道), 拟合两条墙线 ->
     算横向偏移 e 与航偏 phi, 边接近边把车吸到中心线、车头对正走廊方向。
     (此时还没进 1.5cm 区, 修正余量充足, 不依赖 AMCL 精度)
  2. 进窄道: 同样用 /scan 左右扇区拟合两侧墙, 做亚厘米级精密居中。
  3. 出窄道: 两侧墙丢失 -> 停车, 由上层用二维码重定位。

可移植性: 所有 frame / topic / 增益 / 速度 / 余量阈值均为参数, 不写死。

=====================================================================
[MOD srv -> action] 改造说明 (本次修改)
---------------------------------------------------------------------
原接口:  ROS2 Service  FollowCorridor.srv (一次调用, 车走到出口才返回,
        无法中途停、无法取消、无过程反馈)
现接口:  ROS2 Action    FollowCorridor.action (支持:
        - 中途按条件停车: travel_distance 到达 / 扫码匹配 stop_on_barcode
        - 客户端随时 cancel (如 boxio 完成后续走)
        - 过程反馈 Feedback: state / 已走里程 / 横偏航偏 / 最近条码
各改动处均以 [MOD srv->action] 标注, 并附原始代码便于对照。
=====================================================================
"""
import math
import time
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import MarkerArray, Marker
from tf2_ros import Buffer, TransformListener
# [MOD srv->action] 原: from corridor_follow_server.srv import FollowCorridor
#       现: 改用 action 接口, 以获得 cancel / feedback / 中间停靠能力
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from corridor_follow_action_server.action import FollowCorridor
# [MOD srv->action] 新增: 订阅扫码结果话题, 用于 stop_on_barcode 匹配停车
from std_msgs.msg import String


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class CorridorFollowServer(Node):
    def __init__(self):
        super().__init__('corridor_follow_action_server')

        # ---- 参数(全部可配, 便于移植到不同底盘) ----
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('cmd_rate', 50.0)          # 控制频率 Hz
        self.declare_parameter('approach_speed', 0.06)    # 入口前前进速度 m/s(慢)
        self.declare_parameter('follow_speed', 0.03)      # 走廊内速度 m/s(慢)
        self.declare_parameter('margin_safe', 0.010)      # 安全余量(急停) m
        self.declare_parameter('margin', 0.015)           # 名义余量 1.5cm
        self.declare_parameter('kp', 4.0)                 # 横向增益 (1/s, 调温和)
        self.declare_parameter('ktheta', 1.0)              # 航向增益
        self.declare_parameter('k_head', 0.8)             # 入口前航向保持增益
        self.declare_parameter('w_max', 0.2)              # 角速度限幅 rad/s(调温和)
        self.declare_parameter('viz_topic', 'corridor_viz')
        self.declare_parameter('dry_run', False)          # 只拟合+可视化, 不动车
        self.declare_parameter('settle_time', 1.0)        # 启动后静止拟合时长 s
        self.declare_parameter('max_wall_range', 3.0)     # 仅考虑此范围内的墙
        self.declare_parameter('min_points', 8)           # 拟合一条墙最少点数
        self.declare_parameter('confirm_frames', 5)       # 连续几帧确认"已进窄道"
        self.declare_parameter('timeout', 60.0)           # 总超时 s
        # [MOD srv->action] 新增参数: 扫码话题 + 反馈频率
        self.declare_parameter('barcode_topic', '/barcode')
        self.declare_parameter('feedback_rate', 10.0)     # Feedback 发布频率 Hz
        # [safety, 仿 corridor_track.py] 进窄道后墙丢失/大偏差的硬停保护
        self.declare_parameter('lost_timeout', 0.4)       # 墙连续丢失超过此值(s)才判出窄道, 防瞬时掉线误判
        self.declare_parameter('max_e', 0.18)             # 允许最大横偏 m, 超过硬停(仿 track.py limit_e)
        self.declare_parameter('max_phi', 0.12)           # 允许最大航偏 rad(~6.9°), 超过硬停(仿 track.py limit_phi)

        p = lambda n: self.get_parameter(n).value
        self.scan_topic = p('scan_topic')
        self.robot_frame = p('robot_frame')
        self.cmd_rate = p('cmd_rate')
        self.approach_speed = p('approach_speed')
        self.follow_speed = p('follow_speed')
        self.viz_topic = p('viz_topic')
        self.dry_run = p('dry_run')
        self.settle_time = p('settle_time')
        self.margin_safe = p('margin_safe')
        self.margin = p('margin')
        self.kp = p('kp')
        self.ktheta = p('ktheta')
        self.k_head = p('k_head')
        self.w_max = p('w_max')
        self.max_wall_range = p('max_wall_range')
        self.min_points = p('min_points')
        self.confirm_frames = p('confirm_frames')
        self.timeout = p('timeout')
        # [MOD srv->action] 读取新增参数
        self.barcode_topic = p('barcode_topic')
        self.feedback_rate = p('feedback_rate')
        self.lost_timeout = p('lost_timeout')
        self.max_e = p('max_e')
        self.max_phi = p('max_phi')
        self.dt = 1.0 / self.cmd_rate
        self.fb_dt = 1.0 / max(self.feedback_rate, 1.0)

        # ---- 接口 ----
        # [MOD srv->action] 原:
        #   self.srv = self.create_service(
        #       FollowCorridor, 'follow_corridor', self._follow_cb)
        # 现: 订阅扫码 + 起 ActionServer (goal/cancel/execute 回调)
        self.cmd_pub = self.create_publisher(Twist, p('cmd_topic'), 10)
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.barcode_sub = self.create_subscription(
            String, self.barcode_topic, self._barcode_cb, 10)
        self.action_server = ActionServer(
            self, FollowCorridor, 'follow_corridor',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb)

        # ---- TF ----
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- 状态 ----
        self._scan_lock = threading.Lock()
        self.latest_scan = None
        # [MOD srv->action] 原 _busy 仅保护同步 srv; 现用锁保护 action 并发
        self._goal_lock = threading.Lock()
        self._busy = False
        # [MOD srv->action] 新增: 扫码状态 (content + 单调递增序号便于按 goal 隔离)
        self._barcode_lock = threading.Lock()
        self._barcode_content = ''
        self._barcode_seq = 0
        self._last_barcode_seen = ''

        self.get_logger().info('corridor_follow_action_server 就绪, 监听 %s' % self.scan_topic)

    # ------------------------------------------------------------------ #
    def _scan_cb(self, msg: LaserScan):
        with self._scan_lock:
            self.latest_scan = msg

    # [MOD srv->action] 新增: 接收扫码结果, 记内容 + 递增序号
    def _barcode_cb(self, msg: String):
        with self._barcode_lock:
            self._barcode_content = (msg.data or '').strip()
            if self._barcode_content:
                self._barcode_seq += 1
                self._last_barcode_seen = self._barcode_content

    def _publish_stop(self):
        tw = Twist()
        for _ in range(3):
            try:
                self.cmd_pub.publish(tw)
            except Exception:
                break
            if rclpy.ok():
                time.sleep(0.02)

    def _get_yaw_in_map(self):
        """取 robot_frame 在 map 下的 yaw(入口前保持航向用)"""
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', self.robot_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.3))
            q = tf.transform.rotation
            return math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)
        except Exception:
            return None

    def _scan_to_robot_points(self):
        """把 /scan 转到 robot_frame, 返回 Nx2 的 (x前, y左) 点云(已按范围过滤)"""
        with self._scan_lock:
            scan = self.latest_scan
        if scan is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.robot_frame, scan.header.frame_id,
                rclpy.time.Time(),                     # 取最新变换, 避免 extrapolation
                timeout=rclpy.duration.Duration(seconds=0.2))
        except Exception:
            return None
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)
        c, s = math.cos(yaw), math.sin(yaw)

        rmin, rmax = scan.range_min, min(scan.range_max, self.max_wall_range)
        pts = []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < rmin or r > rmax:
                continue
            a = scan.angle_min + i * scan.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            # lidar -> robot_frame
            rx = c * lx - s * ly + tx
            ry = s * lx + c * ly + ty
            pts.append((rx, ry))
        if not pts:
            return None
        return np.array(pts, dtype=float)

    @staticmethod
    def _fit_wall(pts):
        """对一侧墙点做全最小二乘直线拟合。
        返回 signed_dist(原点到线的有符号距离) 与 线方向角 phi。
        约定: 左侧墙点 y>0 -> signed_dist 为负; 右侧墙 y<0 -> 为正。"""
        if len(pts) < 2:
            return None
        mean = pts.mean(axis=0)
        u, _, vt = np.linalg.svd(pts - mean)
        dirv = vt[0]
        if dirv[0] < 0:           # 方向统一指向 +x(前方)
            dirv = -dirv
        normal = vt[1]
        a, b = normal
        c = -normal.dot(mean)
        norm = math.hypot(a, b)
        if norm < 1e-6:
            return None
        sd = c / norm
        phi = math.atan2(dirv[1], dirv[0])
        return sd, phi

    def _compute_corridor_error(self, pts):
        """从点云算 (e, phi, distL, distR)。
        e = (sd_left + sd_right)/2 : 机器人相对中心线的横向偏移,
            正=偏右(需左转), 负=偏左(需右转)。
        phi : 机器人航向相对走廊的偏差(rad)。"""
        left = pts[pts[:, 1] > 0.0]
        right = pts[pts[:, 1] < 0.0]
        fl = self._fit_wall(left) if len(left) >= self.min_points else None
        fr = self._fit_wall(right) if len(right) >= self.min_points else None
        if fl is None and fr is None:
            return None
        sd_l = fl[0] if fl else None
        sd_r = fr[0] if fr else None
        phi_l = fl[1] if fl else None
        phi_r = fr[1] if fr else None

        if sd_l is not None and sd_r is not None:
            e = (sd_l + sd_r) / 2.0          # 见文件头符号约定
            phi = (phi_l + phi_r) / 2.0
            distL = -sd_l
            distR = sd_r
        elif sd_l is not None:                # 仅左墙: 只做航向, 不横向
            e = 0.0
            phi = phi_l
            distL = -sd_l
            distR = float('inf')
        else:                                 # 仅右墙
            e = 0.0
            phi = phi_r
            distL = float('inf')
            distR = sd_r
        return e, phi, distL, distR

    # ------------------------------------------------------------------ #
    # [MOD srv->action] 原 _follow_cb (同步 srv, 阻塞到结束才返回):
    #   def _follow_cb(self, req, resp):
    #       if self._busy:
    #           resp.success = False; resp.message = 'busy'; resp.distance_traveled = 0.0
    #           return resp
    #       self._busy = True
    #       try:
    #           ok, msg, dist = self._run_loop(req.corridor_dir, req.travel_distance)
    #       finally:
    #           self._publish_stop(); self._busy = False
    #       resp.success = ok; resp.message = msg; resp.distance_traveled = dist
    #       return resp
    # 现拆为 action 的三个回调: _goal_cb / _cancel_cb / _execute_cb
    def _goal_cb(self, goal_request):
        # 已有任务运行则拒绝新 goal (rclpy 在 executor 线程回调, 用锁防止竞态)
        with self._goal_lock:
            if self._busy:
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        goal = goal_handle.request
        self.get_logger().info(
            'FollowCorridor goal: dir=%.2f dist=%.2f barcode=%r'
            % (goal.corridor_dir, goal.travel_distance, goal.stop_on_barcode))
        fb = FollowCorridor.Feedback()
        try:
            # status: exit_corridor / reached_distance / barcode_matched (成功)
            #         timeout / too_close wall / canceled (失败/中止)
            status, msg, dist = self._run_loop(goal_handle, goal, fb)
        finally:
            self._publish_stop()
            with self._goal_lock:
                self._busy = False

        result = FollowCorridor.Result()
        result.message = msg
        result.distance_traveled = dist
        if status == 'canceled':
            goal_handle.canceled()
            result.success = False
        elif status in ('exit_corridor', 'reached_distance', 'barcode_matched'):
            goal_handle.succeed()
            result.success = True
        else:
            goal_handle.abort()
            result.success = False
        return result

    # [MOD srv->action] 原签名: _run_loop(self, corridor_dir, travel_distance)
    # 现签名: _run_loop(self, goal_handle, goal, fb)
    # 改动点:
    #   1) 每轮检查 goal_handle.is_cancel_requested -> 取消返回
    #   2) 订阅扫码, 命中 goal.stop_on_barcode 即停 (出库找货)
    #   3) 发布 Feedback (状态/里程/横偏航偏/最近条码)
    #   4) 入口接近段也累计 traveled (原仅墙线闭环段累计)
    def _run_loop(self, goal_handle, goal, fb):
        dt = self.dt
        fb_dt = self.fb_dt
        t_start = self.get_clock().now()
        traveled = 0.0
        log_t = 0.0
        fb_t = 0.0

        # 入口前航向: 没给就用当前 map 下 yaw
        corridor_dir = goal.corridor_dir
        if abs(corridor_dir) < 1e-6:
            y0 = self._get_yaw_in_map()
            corridor_dir = y0 if y0 is not None else 0.0

        travel_distance = goal.travel_distance

        # 扫码序号快照: 只匹配本 goal 接收期间的新码, 避免历史残留触发
        with self._barcode_lock:
            start_seq = self._barcode_seq

        in_corridor_cnt = 0
        followed = False
        lost_since = None        # 最近一次"看到墙"之后, 连续丢墙的起始时刻
        state = FollowCorridor.Feedback.STATE_APPROACH

        while rclpy.ok():
            # [MOD srv->action] 取消检查
            if goal_handle.is_cancel_requested:
                self._publish_stop()
                return 'canceled', 'canceled', traveled

            if (self.get_clock().now() - t_start).nanoseconds / 1e9 > self.timeout:
                return 'timeout', 'timeout', traveled

            pts = self._scan_to_robot_points()
            err = self._compute_corridor_error(pts) if pts is not None else None

            cmd = Twist()
            if err is None:
                # 没看到墙 -> 入口前/出口
                if followed:
                    # 已进过窄道, 现在墙没了: 持续丢失才判出窄道,
                    # 短时丢失保持不动等检测恢复(仿 track.py: 丢失即停, 不盲走)
                    if lost_since is None:
                        lost_since = self.get_clock().now()
                    lost_dur = (self.get_clock().now() - lost_since).nanoseconds / 1e9
                    if lost_dur >= self.lost_timeout:
                        # 持续丢墙 = 真正出窄道(或检测彻底丢失)
                        self._publish_stop()
                        return 'exit_corridor', 'exit_corridor', traveled
                    # 短时丢失: 不盲走, 停车等待检测恢复
                    self._publish_stop()
                    in_corridor_cnt = 0
                    state = FollowCorridor.Feedback.STATE_APPROACH
                    time.sleep(dt)
                    continue
                # 入口前还没进窄道: 保持航向直行寻找墙
                yaw = self._get_yaw_in_map()
                if yaw is None:
                    yaw = corridor_dir
                w = self.k_head * normalize_angle(corridor_dir - yaw)
                cmd.angular.z = max(min(w, self.w_max), -self.w_max)
                cmd.linear.x = self.approach_speed
                in_corridor_cnt = 0
                state = FollowCorridor.Feedback.STATE_APPROACH
                # [MOD srv->action] 原: 入口段不累计 traveled; 现累计, 统一里程口径
                traveled += self.approach_speed * dt
            else:
                e, phi, distL, distR = err
                lost_since = None   # 看到墙, 清丢失计时
                in_corridor_cnt += 1
                if in_corridor_cnt >= self.confirm_frames:
                    followed = True
                state = FollowCorridor.Feedback.STATE_FOLLOWING

                # [safety] 仿 corridor_track.py: 进窄道后横偏/航偏超阈 -> 硬停,
                # 拒绝大角度修正(防盲走/卡死). 仅 followed 后生效, 入口对齐阶段不触发
                if followed and (abs(e) > self.max_e or abs(phi) > self.max_phi):
                    self._publish_stop()
                    return 'deviation_too_large', 'deviation_too_large', traveled

                v = self.follow_speed
                m = min(distL, distR)
                if m < self.margin_safe:
                    self._publish_stop()
                    return 'too_close wall', 'too_close wall', traveled

                # 按余量动态降速: 越挤越慢
                scale = max(min((m - self.margin_safe) /
                                (self.margin - self.margin_safe), 1.0), 0.0)
                v = self.follow_speed * scale
                w = self.kp * e + self.ktheta * phi
                cmd.linear.x = v
                cmd.angular.z = max(min(w, self.w_max), -self.w_max)
                traveled += v * dt

                if 0 < travel_distance <= traveled:
                    self._publish_stop()
                    return 'reached_distance', 'reached_distance', traveled

                # [MOD srv->action] 扫码匹配停车 (出库: 走到目标货位码即停)
                if goal.stop_on_barcode:
                    with self._barcode_lock:
                        seq = self._barcode_seq
                        content = self._barcode_content
                    if seq > start_seq and content == goal.stop_on_barcode.strip():
                        self._publish_stop()
                        return 'barcode_matched', 'barcode_matched', traveled

            self.cmd_pub.publish(cmd)

            # [MOD srv->action] 发布 Feedback (节流到 feedback_rate)
            now_s = (self.get_clock().now() - t_start).nanoseconds / 1e9
            if now_s - fb_t >= fb_dt:
                fb_t = now_s
                fb.state = state
                fb.distance_traveled = traveled
                if err is not None:
                    fb.e = float(e)
                    fb.phi = float(phi)
                else:
                    fb.e = 0.0
                    fb.phi = 0.0
                with self._barcode_lock:
                    fb.last_barcode = self._last_barcode_seen
                goal_handle.publish_feedback(fb)

            if now_s - log_t > 0.3:
                log_t = now_s
                if err is not None:
                    self.get_logger().info(
                        'e=%.3f phi=%.3f v=%.3f w=%.3f' %
                        (e, phi, cmd.linear.x, cmd.angular.z))
                else:
                    self.get_logger().info('no wall, approach')

            time.sleep(dt)


def main(args=None):
    rclpy.init(args=args)
    node = CorridorFollowServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._publish_stop()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
