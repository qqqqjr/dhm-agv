#!/usr/bin/env python3
"""
corridor_pipeline.py  (对齐 -> 前进 调度器)
-----------------------------------------------------------
流程:
  1. 启动 corridor_follower.py (仅对中), 等它对齐完成后退出
  2. 解析 follower 退出时打印的 "e=0.XXXX m" 得到最终横偏
  3. 若 e < align_ok_e (默认 0.008 m):
        认为已对齐到中心线, 启动 corridor_track.py 做中线微调前进
  4. 若 e >= align_ok_e:
        未对齐到位, 重新跑 follower, 最多重试 max_retry 次(默认 3)
  5. 任意阶段 Ctrl+C 都会清理子进程并退出

前置: corridor_viz.py 必须已在运行并发布 /corridor_center

运行:
    ros2 run corridor_follow_action_server corridor_pipeline.py
    # 自定义
    ros2 run corridor_follow_action_server corridor_pipeline.py \
        --ros-args -p align_ok_e:=0.008 -p max_retry:=3
"""
import math
import os
import re
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class CorridorPipeline(Node):
    def __init__(self):
        super().__init__('corridor_pipeline')

        self.declare_parameter('follower_bin',
                                'corridor_follower.py')
        self.declare_parameter('track_bin',
                                'corridor_track.py')
        self.declare_parameter('align_ok_e', 0.021)   # 对齐判定阈值 m
        self.declare_parameter('max_retry', 3)        # follower 最大重复次数
        self.declare_parameter('follower_extra_args', '')   # 透传给 follower 的额外参数字符串
        self.declare_parameter('track_extra_args', '')       # 透传给 track 的额外参数字符串

        # ---- 启动时左转 90° (读里程计原地左转, 转够即停, 再进入流程) ----
        self.declare_parameter('odom_topic', '/odom')        # 里程计话题
        self.declare_parameter('turn_enable', True)          # 是否在流程开始前左转 90°
        self.declare_parameter('turn_deg', 90.0)             # 左转角度(正=左转) °
        self.declare_parameter('turn_speed', 0.35)           # 转向角速度 rad/s(正值左转)
        self.declare_parameter('turn_tolerance_deg', 2.0)    # 到位容差 °
        self.declare_parameter('turn_timeout', 10.0)         # 转向超时 s
        self.declare_parameter('turn_wait_odom', 1.0)        # 启动后等 odom 稳定时长 s

        p = lambda n: self.get_parameter(n).value
        self.follower_bin = str(p('follower_bin'))
        self.track_bin = str(p('track_bin'))
        self.align_ok_e = float(p('align_ok_e'))
        self.max_retry = int(p('max_retry'))
        self.follower_extra = str(p('follower_extra_args')).split()
        self.track_extra = str(p('track_extra_args')).split()
        self.odom_topic = str(p('odom_topic'))
        self.turn_enable = bool(p('turn_enable'))
        self.turn_deg = float(p('turn_deg'))
        self.turn_speed = float(p('turn_speed'))
        self.turn_tolerance = math.radians(float(p('turn_tolerance_deg')))
        self.turn_timeout = float(p('turn_timeout'))
        self.turn_wait_odom = float(p('turn_wait_odom'))

        # 用 ROS 包前缀定位安装目录下的脚本(不写死路径, 跨板子通用)
        self.pkg_name = 'corridor_follow_action_server'
        self.follower_path = self._resolve(self.follower_bin)
        self.track_path = self._resolve(self.track_bin)

        self._proc = None
        self._running = True
        self._started = False

        # ---- 里程计 / 速度接口 (用于启动时左转 90°) ----
        self._odom_yaw = None          # 最近一次里程计航向 (rad)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_cb, 10)

        # Ctrl+C 清理
        signal.signal(signal.SIGINT, self._sigint)

        self.get_logger().info(
            'corridor_pipeline 就绪: align_ok_e=%.4f m, max_retry=%d'
            % (self.align_ok_e, self.max_retry))

        # 主流程 (在 spin 之外顺序执行, 用定时器触发避免阻塞 __init__)
        self.create_timer(0.1, self._on_tick)

    # ---------- 工具 ----------
    def _resolve(self, name):
        """用包安装前缀拼出脚本绝对路径。

        install(PROGRAMS ...) 会把脚本装到
            <prefix>/lib/<package>/<name>
        跨板子/跨 workspace 都一致, 不写死路径。
        """
        try:
            prefix = get_package_prefix(self.pkg_name)
        except Exception as e:
            self.get_logger().warn('找不到包 %s: %s' % (self.pkg_name, e))
            return name  # 退化: 直接用名字, 靠 PATH
        cand = os.path.join(prefix, 'lib', self.pkg_name, name)
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
        # 退化: 退而用 ros2 run 的方式 (packagename + script)
        self.get_logger().warn('未找到脚本 %s, 退化用 ros2 run' % cand)
        return name

    @staticmethod
    def _normalize_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _odom_cb(self, msg: Odometry):
        """记录最近一次里程计航向(绕 z 轴 yaw)。"""
        q = msg.pose.pose.orientation
        self._odom_yaw = math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)

    def _turn_left(self, deg, speed):
        """读里程计原地左转 deg 度: 发布 /cmd_vel, 直到相对初始航向转过 deg 即停。

        返回 True=转到位, False=超时/里程计不可用。
        """
        # 1) 先等里程计有数据, 否则无法知道转了多少
        t0 = time.time()
        while self._odom_yaw is None:
            if time.time() - t0 > self.turn_wait_odom:
                self.get_logger().error(
                    '[turn] 等待 %s 超时, 无法读取里程计, 跳过左转' % self.odom_topic)
                return False
            time.sleep(0.05)

        start_yaw = self._odom_yaw
        # 左转正角度; 目标 = 初始 + deg
        target_yaw = self._normalize_angle(start_yaw + math.radians(deg))

        self.get_logger().info(
            '[turn] 开始原地左转 %.1f° (起始 yaw=%.1f°, 目标 yaw=%.1f°)'
            % (deg, math.degrees(start_yaw), math.degrees(target_yaw)))

        tw = Twist()
        tw.angular.z = speed if deg >= 0 else -speed

        spin_done = False
        t_start = time.time()
        while rclpy.ok() and not spin_done:
            # 若中途里程计丢了就停车
            if self._odom_yaw is None:
                break
            err = self._normalize_angle(target_yaw - self._odom_yaw)
            if abs(err) <= self.turn_tolerance:
                spin_done = True
                break
            # 未到目标前持续发布角速度
            self.cmd_pub.publish(tw)
            if time.time() - t_start > self.turn_timeout:
                break
            time.sleep(0.02)

        # 停车
        self.cmd_pub.publish(Twist())
        if spin_done:
            self.get_logger().info(
                '[turn] 左转完成, 当前 yaw=%.1f°' % math.degrees(self._odom_yaw))
            return True
        self.get_logger().warn('[turn] 左转未到位(超时或里程计丢失), 继续流程')
        return False

    def _sigint(self, signum, frame):
        self.get_logger().info('[pipeline] 收到 Ctrl+C, 清理子进程...')
        self._running = False
        self._kill_child()
        if rclpy.ok():
            rclpy.shutdown()

    def _kill_child(self):
        if self._proc is not None and self._proc.poll() is None:
            self._proc.send_signal(signal.SIGINT)
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._proc.kill()

    def _build_cmd(self, resolved_path, pkg, bin_name, extra):
        """构造子进程命令:

        - 若 resolved_path 是绝对路径(来自 install/lib/...), 用 python3 直接跑
        - 否则退化为 `ros2 run <pkg> <bin_name>` (跨 workspace 都能找到)
        """
        if resolved_path and os.path.isabs(resolved_path) \
                and os.path.isfile(resolved_path):
            return ['python3', resolved_path] + extra
        return ['ros2', 'run', pkg, bin_name] + extra

    def _on_tick(self):
        # 只触发一次: 把主流程放到后台线程, 避免阻塞 spin
        if self._started:
            return
        self._started = True
        import threading
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def _run(self):
        # 流程最开头: 先读里程计左转 90°, 转完才进入对齐/前进流程
        if self.turn_enable:
            self._turn_left(self.turn_deg, self.turn_speed)
            # 左转后稍作停留, 让车身稳定, 再跑 follower
            time.sleep(0.5)

        attempt = 0
        while self._running and attempt <= self.max_retry:
            attempt += 1
            self.get_logger().info(
                '[pipeline] === 第 %d/%d 次对齐 (follower) ==='
                % (attempt, self.max_retry + 1))

            e_val = self._run_follower()
            if e_val is None:
                self.get_logger().warn(
                    '[pipeline] follower 未输出 e 值(可能异常退出), 重试')
                continue

            self.get_logger().info(
                '[pipeline] follower 返回 e=%.4f m (|e|=%.4f, 阈值 %.4f)'
                % (e_val, abs(e_val), self.align_ok_e))

            if abs(e_val) < self.align_ok_e:
                self.get_logger().info(
                    '[pipeline] 已对齐 (|e|<阈值), 启动 track 前进...')
                self._run_track()
                # track 退出(手动 Ctrl+C 或异常)后, 整个流程结束
                self.get_logger().info('[pipeline] track 已退出, 流程结束')
                self._running = False  # 通知 main 退出 spin
                return
            else:
                self.get_logger().warn(
                    '[pipeline] 未对齐到位 (|e|>=阈值), '
                    '%s' % ('重试 follower...' if attempt <= self.max_retry
                            else '已达最大重试次数, 退出'))
                if attempt <= self.max_retry:
                    time.sleep(1.0)  # 稍作停顿再重试

        self.get_logger().info(
            '[pipeline] 已达到最大重试次数仍未对齐, 退出')
        self._running = False  # 通知 main 退出 spin

    def _run_follower(self):
        """启动 follower, 阻塞等待退出, 返回解析到的 e 值(float) 或 None。"""
        cmd = self._build_cmd(self.follower_path, self.pkg_name,
                              self.follower_bin, self.follower_extra)
        self.get_logger().info('[pipeline] 执行: %s' % ' '.join(cmd))
        self._proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1)

        e_val = None
        # 实时转发日志, 并捕获 "e=0.XXXX m" (允许负号, 兼容 follower 的完成行/ALIGN_DONE 行)
        e_pat = re.compile(r'e=\s*([-+]?[0-9]*\.?[0-9]+)\s*m')
        try:
            for line in self._proc.stdout:
                line = line.rstrip('\n')
                # 转发到 pipeline 日志
                self.get_logger().info('[follower] %s' % line)
                m = e_pat.search(line)
                if m is not None:
                    e_val = float(m.group(1))
                if not self._running:
                    break
        except Exception:
            pass

        self._proc.wait()
        rc = self._proc.returncode
        self._proc = None
        self.get_logger().info(
            '[pipeline] follower 退出, returncode=%s, 解析 e=%s'
            % (rc, e_val))
        return e_val

    def _run_track(self):
        """启动 track, 阻塞等待退出(Ctrl+C 或 track 自身结束)。"""
        cmd = self._build_cmd(self.track_path, self.pkg_name,
                              self.track_bin, self.track_extra)
        self.get_logger().info('[pipeline] 执行: %s' % ' '.join(cmd))
        self._proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1)
        try:
            for line in self._proc.stdout:
                self.get_logger().info('[track] %s' % line.rstrip('\n'))
                if not self._running:
                    break
        except Exception:
            pass
        self._proc.wait()
        rc = self._proc.returncode
        self._proc = None
        self.get_logger().info('[pipeline] track 退出, returncode=%s' % rc)


def main(args=None):
    rclpy.init(args=args)
    node = CorridorPipeline()
    try:
        while rclpy.ok() and node._running:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node._kill_child()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
