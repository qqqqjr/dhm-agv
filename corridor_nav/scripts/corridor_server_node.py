#!/usr/bin/env python3
"""窄道任务编排服务。

本节点不再实现墙线拟合或窄道跟随控制，只负责：
  1. 保持 corridor_viz 常驻；
  2. 顺序启动 corridor_follower.py 和 corridor_track.py；
  3. 通过 /corridor_cmd 管理当前任务，支持 stop / resume / back 状态机。

状态流转：
  IDLE/DONE -> start -> FOLLOWING (follower -> track 前进)
  FOLLOWING -> stop  -> PAUSED_MANUAL (记录已走路程与剩余路程)
  PAUSED_MANUAL -> resume -> FOLLOWING (track 前进剩余路程, 跳过 follower)
  PAUSED_MANUAL -> back   -> FOLLOWING (track 倒车回起点, 跳过 follower)

真正的运动控制由 corridor_follower.py 和 corridor_track.py 完成。
旧的 /scan 墙线控制算法已归档到 corridor_server_motion_algorithm_archive.md。
"""
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool

from corridor_nav.srv import CorridorCommand, FollowCorridor


COMMAND_SERVICE_NAME = '/corridor_cmd'
# 给控制子进程 (corridor_follower / corridor_track) 的协作式停车话题:
# 子进程收到后自己发零速并走正常退出路径, 不依赖进程信号
CHILD_STOP_TOPIC = '/corridor_stop'
# viz 专用退出话题: 任务 stop 绝不能杀 viz, 只有 quit / 服务关闭才发这个话题
VIZ_STOP_TOPIC = '/corridor_viz_stop'
COMMAND_ALIASES = {
    'stop': 'stop', 's': 'stop',
    'resume': 'resume', 'r': 'resume', 'c': 'resume', 'continue': 'resume',
    'back': 'back', 'b': 'back',
    'status': 'status', 'st': 'status',
    'quit': 'quit', 'q': 'quit', 'exit': 'quit',
}


def normalize_command(text):
    if not text:
        return None
    return COMMAND_ALIASES.get(str(text).strip().lower())


class CorridorServer(Node):
    IDLE = 'IDLE'
    FOLLOWING = 'FOLLOWING'
    PAUSED_MANUAL = 'PAUSED_MANUAL'
    DONE = 'DONE'

    def __init__(self):
        super().__init__('corridor_follow_server')

        self.declare_parameter('viz_bin', 'corridor_viz.py')
        self.declare_parameter('follower_bin', 'corridor_follower.py')
        self.declare_parameter('track_bin', 'corridor_track.py')
        self.declare_parameter('finish_distance', 0.0)
        self.declare_parameter('child_log_interval', 1.0)
        # 透传给 corridor_track 子进程: 万向轮拖距偏航补偿相关
        self.declare_parameter('enable_trail_comp', True)
        self.declare_parameter('k_residual', 0.5)
        # 与 corridor_track 的标定默认值保持一致, 仅在需要覆盖时才透传
        self.declare_parameter('residual_time_offset', -0.1)
        self.declare_parameter('odom_topic', '/odom')          # 里程计话题, 用于 stop/resume/back 记录路程
        # 透传给 corridor_track 的速度/控制参数(避免直接跑 track)
        self.declare_parameter('track_v_forward', 0.10)        # m/s
        self.declare_parameter('track_max_omega', 0.20)        # rad/s
        self.declare_parameter('track_k_phi', 1.2)             # 航偏增益
        self.declare_parameter('track_k_e', 0.6)               # 横偏增益
        self.declare_parameter('track_control_rate', 20.0)     # Hz

        parameter = lambda name: self.get_parameter(name).value
        self.viz_bin = str(parameter('viz_bin'))
        self.follower_bin = str(parameter('follower_bin'))
        self.track_bin = str(parameter('track_bin'))
        self.finish_distance = float(parameter('finish_distance'))
        self.child_log_interval = float(parameter('child_log_interval'))
        self.enable_trail_comp = bool(parameter('enable_trail_comp'))
        self.k_residual = float(parameter('k_residual'))
        self.residual_time_offset = float(parameter('residual_time_offset'))
        self.odom_topic = str(parameter('odom_topic'))
        self.track_v_forward = float(parameter('track_v_forward'))
        self.track_max_omega = float(parameter('track_max_omega'))
        self.track_k_phi = float(parameter('track_k_phi'))
        self.track_k_e = float(parameter('track_k_e'))
        self.track_control_rate = float(parameter('track_control_rate'))

        self._prefix = self._get_package_prefix()
        self._state = self.IDLE
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._task_thread = None
        self._active_process = None
        self._viz_process = None
        self._phase = 'idle'
        self._last_result = ''
        # start 请求参数与状态机记忆
        self._travel_distance = 0.0      # 用户请求的总距离
        self._corridor_dir = 0.0         # 入口前保持航向
        self._reverse = False            # 当前 leg 是否倒车
        self._did_follower = False       # 是否已完成入口对中(暂停后 resume/back 跳过)
        # 路程记录(用于 stop/resume/back)
        self._forward_traveled = 0.0     # 到暂停点为止的净前进里程
        self._leg_remaining = 0.0        # 暂停后剩余前进里程(<=0 表示自动)
        self._odom_start = None          # 当前 leg 起始 odom 位姿 (x, y)
        self._current_leg_traveled = 0.0 # 当前 leg 累计里程
        self._last_odom = None           # 最近 odom 位姿 (x, y)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.child_stop_pub = self.create_publisher(Bool, CHILD_STOP_TOPIC, 10)
        self.viz_stop_pub = self.create_publisher(Bool, VIZ_STOP_TOPIC, 10)
        self.follow_srv = self.create_service(
            FollowCorridor, '/follow_corridor', self._follow_cb)
        self.command_srv = self.create_service(
            CorridorCommand, COMMAND_SERVICE_NAME, self._command_cb)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_cb, 10)

        self.get_logger().info(
            'corridor 编排服务就绪: /follow_corridor + %s + 子进程停车话题 %s'
            % (COMMAND_SERVICE_NAME, CHILD_STOP_TOPIC))

    def _get_package_prefix(self):
        try:
            return get_package_prefix('corridor_nav')
        except Exception as exc:
            self.get_logger().warning('无法解析 corridor_nav 安装目录: %s' % exc)
            return ''

    def _resolve_script(self, name):
        candidate = os.path.join(self._prefix, 'lib', 'corridor_nav', name)
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
        return name

    def _script_command(self, name, extra=None):
        resolved = self._resolve_script(name)
        if os.path.isabs(resolved) and os.path.isfile(resolved):
            command = ['python3', resolved]
        else:
            command = ['ros2', 'run', 'corridor_nav', name]
        return command + (extra or [])

    def _start_viz(self):
        if self._viz_process is not None and self._viz_process.poll() is None:
            return True
        command = self._script_command(self.viz_bin)
        self.get_logger().info('[编排] 启动并保持 viz: %s' % ' '.join(command))
        try:
            self._viz_process = subprocess.Popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1)
            threading.Thread(
                target=self._forward_viz_log,
                args=(self._viz_process,),
                daemon=True).start()
            return True
        except OSError as exc:
            self.get_logger().error('[编排] 启动 viz 失败: %s' % exc)
            self._viz_process = None
            return False

    def _forward_viz_log(self, process):
        for line in process.stdout:
            self.get_logger().info('[viz] %s' % line.rstrip())

    def _run_child(self, phase, command):
        self._phase = phase
        self.get_logger().info('[编排] 启动 %s: %s' % (phase, ' '.join(command)))
        try:
            process = subprocess.Popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1)
        except OSError as exc:
            self.get_logger().error('[编排] 启动 %s 失败: %s' % (phase, exc))
            return -1

        self._active_process = process
        last_routine_log = 0.0
        routine_markers = ('[状态]', '[微调]', '[停车]')
        try:
            for line in process.stdout:
                line = line.rstrip()
                now = time.monotonic()
                is_routine = any(marker in line for marker in routine_markers)
                if (not is_routine or
                        now - last_routine_log >= self.child_log_interval):
                    self.get_logger().info('[%s] %s' % (phase, line))
                    if is_routine:
                        last_routine_log = now
                if self._stop_event.is_set():
                    break
        finally:
            # 停车统一由 _stop_active_child 处理 (ROS stop 通道 + 信号兜底),
            # 这里只负责等子进程收尸; 能走到这说明兜底已失败, 再发单 PID SIGINT 无意义
            process.wait()
            self._active_process = None
        self.get_logger().info('[编排] %s 退出, returncode=%s' % (phase, process.returncode))
        return process.returncode

    def _get_track_distance(self):
        """计算当前 leg 应让 corridor_track 跑的距离。
        前进初始/自动距离用请求总距离; 前进 resume 用剩余距离;
        倒车用已积累的净前进里程(回到起点)。"""
        if self._reverse:
            if self._forward_traveled > 0.0:
                return self._forward_traveled
            # 初始请求就是 reverse 的罕见情况: 按请求距离倒车
            return self._travel_distance
        return self._leg_remaining if self._did_follower else self._travel_distance

    def _build_track_args(self, finish_distance, reverse):
        """构造 corridor_track 子进程的启动参数。"""
        track_args = []
        if finish_distance > 0.0:
            track_args += ['-p', 'finish_distance:=%.6f' % finish_distance]
        if reverse:
            track_args += ['-p', 'reverse:=true']
        # 速度/控制参数: 统一由 server 透传, 不直接跑 track
        track_args += ['-p', 'v_forward:=%.6f' % self.track_v_forward]
        track_args += ['-p', 'max_omega:=%.6f' % self.track_max_omega]
        track_args += ['-p', 'k_phi:=%.6f' % self.track_k_phi]
        track_args += ['-p', 'k_e:=%.6f' % self.track_k_e]
        track_args += ['-p', 'control_rate:=%.6f' % self.track_control_rate]
        if not self.enable_trail_comp:
            track_args += ['-p', 'enable_trail_comp:=false']
        if abs(self.k_residual - 0.5) > 1e-9:
            track_args += ['-p', 'k_residual:=%.6f' % self.k_residual]
        if abs(self.residual_time_offset - (-0.1)) > 1e-9:
            track_args += ['-p', 'residual_time_offset:=%.6f'
                           % self.residual_time_offset]
        if track_args:
            track_args = ['--ros-args'] + track_args
        return track_args

    def _run_track(self, finish_distance, reverse):
        """启动 corridor_track 子进程并等待结束。"""
        track_args = self._build_track_args(finish_distance, reverse)
        phase = 'track_back' if reverse else 'track'
        self.get_logger().info(
            '[编排] 进入 %s: finish_distance=%.3f m' % (phase, finish_distance))
        return self._run_child(
            phase, self._script_command(self.track_bin, track_args))

    def _task_worker(self):
        result = 'completed'
        try:
            self.get_logger().info('[编排] 任务开始')
            if not self._start_viz():
                result = 'viz_start_failed'
                self.get_logger().error('[编排] 任务停止: viz 启动失败')
            elif self._stop_event.is_set():
                result = 'stopped'
                self.get_logger().warning('[编排] 任务停止: 收到 stop/quit')
            else:
                # 入口对中只在首次启动且前进时做; 暂停后 resume/back 跳过
                need_follower = (not self._did_follower) and (not self._reverse)
                if need_follower:
                    self.get_logger().info('[编排] viz 就绪，进入 follower 对中阶段')
                    follower_code = self._run_child(
                        'follower', self._script_command(self.follower_bin))
                    if self._stop_event.is_set():
                        result = 'stopped'
                        self.get_logger().warning('[编排] follower 阶段被停止')
                    elif follower_code is None:
                        pass
                    elif follower_code != 0:
                        result = 'follower_failed'
                        self.get_logger().error(
                            '[编排] follower 失败，returncode=%s，不启动 track' % follower_code)
                    else:
                        self._did_follower = True

                if result == 'completed' and not self._stop_event.is_set():
                    track_distance = self._get_track_distance()
                    track_code = self._run_track(track_distance, self._reverse)
                    result = 'completed' if track_code == 0 else 'track_failed'
                    self.get_logger().info(
                        '[编排] track 阶段结束，returncode=%s' % track_code)
        except Exception as exc:
            self.get_logger().error('[编排] 任务异常: %s' % exc)
            result = 'exception: %s' % exc
        finally:
            with self._state_lock:
                self._last_result = result
                self._phase = 'idle'
                if self._state == self.FOLLOWING:
                    self._state = self.DONE
                # 正常完成前进时, 把本 leg 里程累加到净前进里程
                if result == 'completed' and not self._reverse:
                    self._forward_traveled += self._current_leg_traveled
                    if self._travel_distance > 0.0:
                        self._leg_remaining = max(
                            0.0, self._travel_distance - self._forward_traveled)
                    else:
                        self._leg_remaining = 0.0
            self.get_logger().info(
                '[编排] 任务结束: result=%s state=%s phase=%s (viz 保持运行)' % (
                    result, self._state, self._phase))

    def _follow_cb(self, request, response):
        with self._state_lock:
            if self._state not in (self.IDLE, self.DONE):
                response.success = False
                response.message = 'busy (%s)' % self._state
                response.distance_traveled = 0.0
                return response
            self._travel_distance = float(request.travel_distance)
            self._corridor_dir = float(request.corridor_dir)
            self._reverse = bool(request.reverse)
            self._did_follower = False
            self._forward_traveled = 0.0
            self._leg_remaining = self._travel_distance if self._travel_distance > 0.0 else 0.0
            self._current_leg_traveled = 0.0
            self._odom_start = self._last_odom
            self._last_result = ''
            self._stop_event.clear()
            self._state = self.FOLLOWING
            self._task_thread = threading.Thread(
                target=self._task_worker, daemon=True)
            self._task_thread.start()
        response.success = True
        response.message = 'started orchestration'
        response.distance_traveled = 0.0
        return response

    def _odom_cb(self, msg: Odometry):
        """累计当前 leg 的行驶距离, 供 stop/resume/back 计算剩余/倒车路程。
        里程累计在锁内完成, 避免与任务线程竞态。"""
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        with self._state_lock:
            if self._last_odom is None:
                self._last_odom = (x, y)
                self._odom_start = (x, y)
                return
            ox, oy = self._last_odom
            self._current_leg_traveled += math.hypot(x - ox, y - oy)
            self._last_odom = (x, y)

    def _stop_active_child(self):
        """让当前子进程停车退出。

        优先走 ROS 通道 (CHILD_STOP_TOPIC): 子进程自己发零速并置退出标志,
        与进程树无关 (即使子进程是 ros2 run 包装层拉起的也收得到),
        参考 agv_nav 执行层 stop = 置标志 + 协作式取消的做法。
        信号只作为 ROS 通道失效后的兜底。
        """
        process = self._active_process
        if process is None:
            return
        msg = Bool()
        msg.data = True
        for _ in range(5):
            if process.poll() is not None:
                return
            self.child_stop_pub.publish(msg)
            time.sleep(0.1)
        try:
            process.wait(timeout=3.0)
            return
        except subprocess.TimeoutExpired:
            pass
        if process.poll() is None:
            self.get_logger().warning(
                '[编排] 子进程未响应 ROS stop, 退回信号兜底')
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.terminate()

    def _stop_task(self):
        with self._state_lock:
            if self._state != self.FOLLOWING:
                return False, '当前状态 %s, 无需停车' % self._state, ''
            self._state = self.PAUSED_MANUAL
            self._stop_event.set()
        self._stop_active_child()
        # 连发零速, 压住子进程退出前可能残留的最后一个非零 cmd_vel
        stop = Twist()
        for _ in range(5):
            self.cmd_pub.publish(stop)
            time.sleep(0.05)
        with self._state_lock:
            # 根据当前 leg 方向更新净前进里程
            if self._current_leg_reverse:
                self._forward_traveled = max(
                    0.0, self._forward_traveled - self._current_leg_traveled)
            else:
                self._forward_traveled += self._current_leg_traveled
            if self._travel_distance > 0.0:
                self._leg_remaining = max(
                    0.0, self._travel_distance - self._forward_traveled)
            else:
                self._leg_remaining = 0.0
            self._current_leg_traveled = 0.0
            self._odom_start = self._last_odom
            msg = ('已停止当前编排任务，可 resume 续走或 back 倒车 | '
                   '已走=%.3f m 剩余=%.3f m' % (
                       self._forward_traveled, self._leg_remaining))
        return True, msg, ''

    def _stop_viz(self):
        """经 ROS 通道退出 viz 子进程 (协作式, 与 _stop_active_child 同理)。

        只有 quit / 服务关闭时才调用: 任务运行期间 viz 必须保持常驻。
        超时未退才退回信号兜底。
        """
        process = self._viz_process
        if process is None:
            return
        msg = Bool()
        msg.data = True
        for _ in range(5):
            if process.poll() is not None:
                return
            self.viz_stop_pub.publish(msg)
            time.sleep(0.1)
        try:
            process.wait(timeout=3.0)
            return
        except subprocess.TimeoutExpired:
            pass
        if process.poll() is None:
            self.get_logger().warning(
                '[编排] viz 未响应 ROS stop, 退回信号兜底')
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.terminate()

    def _resume_task(self):
        with self._state_lock:
            if self._state != self.PAUSED_MANUAL:
                return False, '当前状态 %s, 不能 resume' % self._state, ''
            self._reverse = False
            self._current_leg_traveled = 0.0
            self._odom_start = self._last_odom
            self._stop_event.clear()
            self._state = self.FOLLOWING
            self._task_thread = threading.Thread(
                target=self._task_worker, daemon=True)
            self._task_thread.start()
            msg = '已重新启动编排流程(前进), 剩余 %.3f m' % self._leg_remaining
        return True, msg, ''

    def _status(self):
        with self._state_lock:
            detail = ('已走=%.3f m | 剩余=%.3f m | 当前leg=%.3f m' % (
                self._forward_traveled, self._leg_remaining,
                self._current_leg_traveled))
            return (True,
                    '状态=%s | 阶段=%s | 上次结果=%s' % (
                        self._state, self._phase, self._last_result or '无'),
                    detail)

    def _back_task(self):
        with self._state_lock:
            if self._state not in (self.PAUSED_MANUAL, self.DONE):
                return False, '当前状态 %s, 不能 back' % self._state, ''
            # DONE 状态倒车: 若未记录净里程, 用请求总距离兜底
            if self._state == self.DONE and self._forward_traveled <= 0.0 \
                    and self._travel_distance > 0.0:
                self._forward_traveled = self._travel_distance
            back_distance = self._forward_traveled
            if back_distance <= 0.0:
                return False, '没有已记录的前进里程, 无法后退', ''
            self._reverse = True
            self._current_leg_traveled = 0.0
            self._odom_start = self._last_odom
            self._stop_event.clear()
            self._state = self.FOLLOWING
            self._task_thread = threading.Thread(
                target=self._task_worker, daemon=True)
            self._task_thread.start()
            msg = '已启动倒车, 目标距离 %.3f m' % back_distance
        return True, msg, ''

    def _quit_task(self):
        self._stop_event.set()
        self._stop_active_child()
        self._stop_viz()
        self.cmd_pub.publish(Twist())
        threading.Timer(0.3, rclpy.shutdown).start()
        return True, '已停止任务并关闭 viz/编排服务', ''

    def _command_cb(self, request, response):
        command = normalize_command(request.command)
        handlers = {
            'stop': self._stop_task,
            'resume': self._resume_task,
            'back': self._back_task,
            'status': self._status,
            'quit': self._quit_task,
        }
        if command not in handlers:
            response.success = False
            response.message = '未知指令: %s (支持 stop/resume/back/status/quit)' % request.command
            response.state = self._state
            response.detail = ''
            return response
        ok, message, detail = handlers[command]()
        response.success = ok
        response.message = message
        response.state = self._state
        response.detail = detail if detail else ''
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CorridorServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._stop_event.set()
        node._stop_active_child()
        node._stop_viz()
        node.cmd_pub.publish(Twist())
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
