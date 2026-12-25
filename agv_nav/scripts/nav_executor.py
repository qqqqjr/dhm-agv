#!/usr/bin/env python3
"""导航执行层: FollowPath 跟踪 + 雷达避障停车 + 出发原地旋转对准 + 手动暂停/继续.

从 nav2_planner_client.py 拆出的"执行"部分; 规划与平滑不在这里.

状态机:
    IDLE ──start()──> ALIGNING ──> FOLLOWING ⇄ PAUSED_MANUAL
                                       ⇅
                                 PAUSED_OBSTACLE
    (到达终点 / 退出) ──> DONE

对外只通过 ROS 服务 /agv_nav_cmd 接受指令 (stop / resume / status / quit / help),
命令行客户端与其它脚本都走这条通道; 执行结果通过服务响应返回.

手动暂停/继续的设计要点:
  - 软停: stop 只取消当前 FollowPath goal, 不占用 /cmd_vel (车靠控制器自然减速)
  - 继续: 把缓存的完整路径从机器人当前位置截断 -> 原地旋转对准剩余段走向 -> 重新跟踪,
          不重新规划, 严格沿原路径剩余段走
  - 手动暂停优先于雷达: 暂停期间即使前方障碍消失, 也不会被雷达自动"恢复"开走
  - 截断单调推进: 记录上次匹配的路径索引, 只允许向前推进/小幅回退, 防止路径
    自交或平行折返段时串线到错误的段上
"""

import math
import os
import signal
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import FollowPath
from tf2_ros import Buffer, TransformListener

from agv_nav.srv import AgvCommand

# action 结果状态: 4 = SUCCEEDED
GOAL_SUCCEEDED = 4

# 外部指令服务名: 命令行客户端与其它脚本都通过它下发 stop / resume / status / quit
SERVICE_NAME = '/agv_nav_cmd'

# 指令别名 -> 归一化指令
COMMAND_ALIASES = {
    'stop': 'stop', 's': 'stop',
    'resume': 'resume', 'r': 'resume', 'c': 'resume', 'continue': 'resume',
    'status': 'status', 'st': 'status',
    'help': 'help', 'h': 'help',
    'quit': 'quit', 'q': 'quit', 'exit': 'quit',
}


def normalize_command(text):
    """把任意写法的指令归一化, 无法识别返回 None"""
    if not text:
        return None
    return COMMAND_ALIASES.get(str(text).strip().lower())


COMMAND_HELP = (
    'stop   / s   停车: 取消当前导航任务 (软停); 障碍消失后也不会自动前进\n'
    'resume / r   继续: 沿之前规划好的路径剩余段继续行驶 (不重新规划)\n'
    'status / st  查询: 状态 / 位置 / 距终点距离 / 剩余路径点数\n'
    'quit   / q   停车并退出导航节点\n'
    'help   / h   显示本帮助'
)


class NavExecutor:
    """导航执行器: 跟踪一条已规划好的路径, 并支持运行时手动暂停/继续.

    不是 rclpy Node, 而是"寄生"在一个 Node 上 (由 node 提供 create_timer /
    create_publisher / create_subscription / get_logger 等能力), 这样可以把
    执行逻辑与规划逻辑彻底分开, 又不需要跨节点传递 action goal handle.
    """

    # ---------- 状态 ----------
    IDLE = 'IDLE'                      # 空闲 / 尚未开始
    ALIGNING = 'ALIGNING'              # 出发或恢复前的原地旋转对准
    FOLLOWING = 'FOLLOWING'            # 正常跟踪中
    PAUSED_MANUAL = 'PAUSED_MANUAL'    # 手动指令停车
    PAUSED_OBSTACLE = 'PAUSED_OBSTACLE'  # 雷达检测到前方障碍停车
    DONE = 'DONE'                      # 已到达终点 / 正在退出

    def __init__(self, node, global_frame='map', enable_follow=True):
        self._node = node
        self.global_frame = global_frame
        self.enable_follow = enable_follow

        logger = node.get_logger()
        self._logi = logger.info
        self._logw = logger.warn
        self._loge = logger.error
        self._logd = logger.debug

        # ---------- 状态机 ----------
        self._state = self.IDLE
        self._shutdown_requested = False
        self._exit_reason = '已到达目标点'

        # ---------- 缓存路径 / 目标 ----------
        self._path = None          # 完整的平滑路径 (nav_msgs/Path)
        self._goal_point = None    # 终点 (x, y), 用于到达校验
        self._progress_idx = 0     # 上次截断匹配到的路径索引 (单调推进用)
        # 允许回退的点数 (≈1m @0.04m 点距): 容忍停车期间车被小幅推动
        self._backtrack_pts = 25

        # ---------- FollowPath ----------
        self._follow_path_client = None
        self._follow_goal_handle = None
        self._follow_retry_count = 0
        self._follow_max_retries = 30
        self._retry_timer = None
        self._exit_timer = None
        # resume 撞上"上一个 goal 还没取消完"时挂起意图, 由结果回调触发
        self._pending_resume = False
        self._resume_watchdog = None
        self._resume_watchdog_sec = 3.0
        # 在 goal 还处于"已发送但未接受"的窗口内收到停车指令时置位,
        # 等 goal 被接受后立刻补一次取消 (否则车会照常起步)
        self._cancel_pending = False

        # ---------- 到达判定 ----------
        # Nav2 返回 SUCCEEDED 时, 校验机器人是否真的在终点附近
        self._arrive_tolerance = 1.0

        # ---------- 定位 ----------
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)
        self._amcl_yaw = None
        self._amcl_pose = None
        self._amcl_pose_sub = node.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_cb, 10)

        # ---------- /cmd_vel ----------
        # 只用于原地旋转对准和收尾停车, 停车保持期间不占用
        self._cmd_vel_pub = node.create_publisher(Twist, '/cmd_vel', 10)

        # ---------- 出发前原地旋转对准 ----------
        # 转身空间半径(m): 机器人宽60cm长100cm矩形, 需以对角线一半为半径的圆内无障碍
        #   R = sqrt(0.5^2 + 0.3^2) = sqrt(0.34) ≈ 0.583
        self._turn_radius = math.sqrt(0.5 ** 2 + 0.3 ** 2)
        self._turn_yaw_tol = 0.3        # 出发朝向容差(rad), ≈17°
        self._turn_space_timeout = 60.0  # 等待转身空间的最大时长(s)
        self._rot_max_ang = 0.2         # 最大角速度(rad/s)
        self._rot_min_ang = 0.05        # 最小角速度(rad/s)
        self._rot_kp = 1.0              # 比例增益
        self._rot_kd = 0.1              # 微分(阻尼)
        self._rot_tol = 0.0262          # 到位精度容差(rad ≈ 1.5°)
        self._rot_timeout = 60.0        # 旋转超时(s)
        self._rot_cmd_rate = 20.0       # 角速度发布频率(Hz)
        self._rotating = False          # 正在旋转: 暂停正前方雷达停车
        # 计算目标朝向时沿路径取的弧长(m): 不用相邻两点(仅0.04m)算方向, 避免数值脆弱
        self._align_arc = 0.4

        # ---------- 雷达停车 ----------
        self._scan_topic = '/scan'
        self._stop_distance = 0.1       # 停车距离阈值(m)
        self._front_angle = 32.0        # 前方检测角度范围(度, 半角)
        self._last_scan_full = None     # 最近一帧全向扫描 (转身空间检查用)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._scan_sub = node.create_subscription(
            LaserScan, self._scan_topic, self._scan_callback, qos)

        # ---------- FollowPath action client ----------
        # 与改造前一致: 在 spin 之前同步等待服务, 避免在回调里等待导致卡死
        if self.enable_follow:
            self._follow_path_client = ActionClient(node, FollowPath, '/follow_path')
            self._logi('等待 Nav2 跟踪服务 /follow_path...')
            if not self._follow_path_client.wait_for_server(timeout_sec=10.0):
                self._loge('无法连接 /follow_path, 请先启动 nav_launch.py')
                raise SystemExit(1)
            self._logi('已连接 /follow_path 跟踪服务')

        self._logi(
            f'雷达停车已订阅 {self._scan_topic} '
            f'(停车距离 {self._stop_distance}m, 前方 ±{self._front_angle}°)')

        # 外部指令服务: 命令行 / 其它脚本通过它下发 stop / resume / status / quit
        self._cmd_srv = node.create_service(
            AgvCommand, SERVICE_NAME, self._cmd_service_cb)
        self._logi(f'指令服务已就绪: {SERVICE_NAME} (stop / resume / status / quit)')

        self._setup_signal_handler()

    # ============================================================
    # 一、状态机对外接口
    # ============================================================
    @property
    def state(self):
        return self._state

    def start(self, path, goal_point):
        """开始跟踪一条新路径: 出发前先原地旋转对准路径起始方向."""
        if not self.enable_follow:
            self._logi('未启用跟踪模式(follow), 仅规划发布路径')
            return
        if path is None or not path.poses:
            self._loge('路径为空, 无法启动跟踪')
            return
        self._path = path
        self._goal_point = goal_point
        self._progress_idx = 0
        self._follow_retry_count = 0
        self._retry_timer = self._destroy_timer(self._retry_timer)
        self._state = self.ALIGNING
        self._prepare_and_start(path, do_truncate=True)

    def _pause_requested(self):
        """是否已被手动停车指令打断 (阻塞循环检查用)"""
        return self._state == self.PAUSED_MANUAL

    # ============================================================
    # 二、手动暂停 / 继续
    # ============================================================
    def cmd_stop(self):
        """软停: 取消当前 FollowPath goal, 进入手动暂停. 不占用 /cmd_vel.

        可以从 FOLLOWING / ALIGNING / PAUSED_OBSTACLE 三种状态触发:
        从 PAUSED_OBSTACLE 触发表示"即使障碍消失也别自动开走".
        """
        if self._state not in (self.FOLLOWING, self.ALIGNING, self.PAUSED_OBSTACLE):
            return False, (f'当前状态 {self._state}, 无需停车 '
                           f'(仅在 FOLLOWING / ALIGNING / PAUSED_OBSTACLE 下有效)')
        prev_state = self._state
        self._state = self.PAUSED_MANUAL
        # 清掉所有可能让车重新起步的待触发定时器 / 挂起意图
        self._pending_resume = False
        self._retry_timer = self._destroy_timer(self._retry_timer)
        self._resume_watchdog = self._destroy_timer(self._resume_watchdog)
        if prev_state == self.ALIGNING:
            msg = '停车: 正在打断出发对准流程'
        elif prev_state == self.PAUSED_OBSTACLE:
            msg = '停车: 已升级为手动暂停 (障碍消失后也不再自动前进)'
        else:
            msg = '停车: 已取消当前导航任务 (软停)'
        self._cancel_goal()
        return True, msg

    def cmd_resume(self):
        """继续: 沿之前规划好的路径剩余段继续走 (不重新规划)."""
        if self._state != self.PAUSED_MANUAL:
            return False, (f'当前状态 {self._state}, resume 无效 '
                           f'(需先 stop 进入 {self.PAUSED_MANUAL})')
        if self._path is None or not self._path.poses:
            return False, '没有缓存的路径, 无法继续'
        # 上一个 goal 尚未被确认终止: 挂起意图, 避免新旧 goal 打架
        if self._follow_goal_handle is not None:
            self._pending_resume = True
            if self._resume_watchdog is None:
                self._resume_watchdog = self._node.create_timer(
                    self._resume_watchdog_sec, self._resume_watchdog_cb)
            return True, ('上一个 goal 尚未取消完成, 已挂起恢复请求, '
                          '取消完成后自动继续')
        self._do_resume()
        return True, '继续: 已沿原路径剩余段重新下发跟踪任务'

    def _do_resume(self):
        """真正执行恢复: 截断缓存路径 -> 原地旋转对准剩余段走向 -> 重新跟踪"""
        self._pending_resume = False
        self._cancel_pending = False
        self._resume_watchdog = self._destroy_timer(self._resume_watchdog)

        self._follow_retry_count = 0
        self._retry_timer = self._destroy_timer(self._retry_timer)

        # 关键: 必须先截断再交给 _prepare_and_start.
        # 因为目标朝向是取 path.poses[0] -> poses[1] 的方向, 若传整条路径,
        # 算出来的是"整条路径的起始方向"(即已经走过来的方向), 而不是剩余段走向.
        trunc = self.truncate_path_from_robot(self._path)
        if trunc is None or not trunc.poses:
            self._loge('截断后路径为空, 无法继续')
            return
        self._state = self.ALIGNING
        self._logi(f'[指令] 继续: 沿原路径剩余 {len(trunc.poses)} 点行驶')
        self._prepare_and_start(trunc, do_truncate=False)

    def _resume_watchdog_cb(self):
        """恢复看门狗: goal 取消迟迟不回调时, 强制恢复, 避免 resume 卡死"""
        self._resume_watchdog = self._destroy_timer(self._resume_watchdog)
        if not self._pending_resume:
            return
        self._logw('等待 goal 取消超时, 强制恢复跟踪')
        self._do_resume()

    def _cancel_goal(self):
        """取消当前的 FollowPath goal, 让机器人停车.

        goal 若还处于"已发送但未被接受"的窗口, 此时还没有 goal handle 可取消,
        置 _cancel_pending, 由 _follow_goal_response_cb 在接受到后补取消.
        """
        if self._follow_goal_handle is not None:
            self._cancel_pending = False
            try:
                self._follow_goal_handle.cancel_goal_async()
                self._logi('已发送取消 FollowPath goal (停车)')
            except Exception as e:
                self._loge(f'取消 FollowPath goal 异常: {e}')
        else:
            self._cancel_pending = True
            self._logi('goal 尚未被接受, 已记录取消请求, 待接受后立即取消')

    # ============================================================
    # 三、FollowPath 跟踪
    # ============================================================
    def _send_path_via_action(self, path, do_truncate=True):
        """发送路径给 /follow_path action, 让 Nav2 controller_server 跟踪.

        do_truncate: 是否先从机器人当前位置截断路径 (只跟踪剩余部分).
        恢复流程传 False, 因为 _do_resume 已经截断过了, 重复截断会把
        _progress_idx 覆盖成"截断后路径的相对索引", 破坏单调推进.
        """
        # 兜底门禁: 手动暂停期间, 任何来源(重发/雷达恢复/到达重发)都不得重新起步.
        # 所有会让车动起来的路径最终都要经过这里, 所以这是最后一道保险.
        if self._state == self.PAUSED_MANUAL:
            self._logw('手动暂停中, 拒绝发送路径 (需先输入 resume 才能继续)')
            return
        if path is None or not path.poses:
            self._loge('平滑路径为空, 无法发送跟踪')
            return

        send_path = path
        if do_truncate:
            send_path = self.truncate_path_from_robot(path)
        if send_path is None or not send_path.poses:
            self._loge('截断后路径为空, 无法发送')
            return

        goal_msg = FollowPath.Goal()
        goal_msg.path = send_path
        self._state = self.FOLLOWING
        self._cancel_pending = False
        self._logi(f'发送 FollowPath 跟踪, {len(send_path.poses)} 点')
        send_future = self._follow_path_client.send_goal_async(
            goal_msg, feedback_callback=self._follow_feedback_cb)
        send_future.add_done_callback(self._follow_goal_response_cb)

    def _follow_goal_response_cb(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self._loge(f'FollowPath 发送异常: {e}')
            self._state = self.IDLE
            self._cancel_pending = False
            return
        if not goal_handle.accepted:
            self._loge('FollowPath goal 被拒绝')
            self._state = self.IDLE
            self._cancel_pending = False
            return
        self._logi('FollowPath goal 已接受, 开始跟踪...')
        self._follow_goal_handle = goal_handle
        # 补取消: 在"已发送未接受"窗口内收到的停车指令, 此刻才能真正取消掉,
        # 否则车会在按下 stop 之后照样起步
        if self._cancel_pending:
            self._cancel_pending = False
            self._logw('补取消: goal 刚被接受, 立即取消 (手动停车)')
            self._cancel_goal()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._follow_result_cb)

    def _follow_result_cb(self, future):
        status = future.result().status
        self._follow_goal_handle = None

        # 1. 手动停车导致的终止: 保持暂停, 等 resume
        if self._state == self.PAUSED_MANUAL:
            if self._pending_resume:
                self._logi('取消已完成, 执行挂起的恢复指令')
                self._do_resume()
            else:
                self._logi('已停车, 等待 resume 指令继续')
            return

        # 2. 雷达停车导致的终止: 保持暂停, 等障碍消失由 scan_callback 恢复
        if self._state == self.PAUSED_OBSTACLE:
            self._logi('已因前方障碍停车, 等待障碍消失后恢复')
            return

        # 3. 正常结束
        if status == GOAL_SUCCEEDED:
            self._follow_retry_count = 0
            dist = self.distance_to_goal()
            if dist is not None and dist > self._arrive_tolerance:
                # Nav2 误判成功: 实际没到终点, 继续重发缓存路径
                self._logw(
                    f'Nav2 返回 SUCCEEDED 但实际距终点 {dist:.2f}m > '
                    f'{self._arrive_tolerance}m, 判定为误判, 继续跟踪!')
                self._retry_follow_path()
                return
            if dist is None:
                self._logw('Nav2 SUCCEEDED 但无法获取机器人位置, 按到达处理')
            if self._path is not None and self._path.poses:
                ep = self._path.poses[-1].pose.position
                self._logi(
                    f'SUCCEEDED, 路径终点=({ep.x:.2f},{ep.y:.2f}), '
                    f'路径共{len(self._path.poses)}点')
            self._logi(f'Nav2 跟踪完成! (SUCCEEDED), 距终点 '
                       f'{dist if dist is not None else "未知"}m')
            self._state = self.DONE
            self._exit_reason = '已到达目标点'
            self._schedule_exit()
        else:
            # 失败(ABORTED 等): 不重新规划, 间隔 1s 后重发缓存路径
            self._logw(f'Nav2 跟踪结束, status={status}, 1s 后重发缓存路径')
            self._follow_retry_count += 1
            if self._follow_retry_count >= self._follow_max_retries:
                self._loge(f'重发次数达到上限 {self._follow_max_retries}, 放弃跟踪')
                self._state = self.IDLE
                return
            self._retry_timer = self._destroy_timer(self._retry_timer)
            self._retry_timer = self._node.create_timer(1.0, self._retry_follow_path)

    def _retry_follow_path(self):
        """失败 / 障碍消失后重发缓存的平滑路径 (不重新规划), 执行一次后销毁定时器"""
        self._retry_timer = self._destroy_timer(self._retry_timer)
        if self._state == self.PAUSED_MANUAL:
            # 手动暂停中: 即使定时器在 stop 之前就已挂起, 也绝不能把车重新开动
            self._logw('手动暂停中, 已阻止自动重发路径 (需先输入 resume 才能继续)')
            return
        if not self.enable_follow:
            return
        if self._path is None or not self._path.poses:
            self._loge('缓存的平滑路径为空, 无法重发')
            return
        self._logi(f'重发缓存的平滑路径 {len(self._path.poses)} 点')
        self._path.header.stamp = self._node.get_clock().now().to_msg()
        self._send_path_via_action(self._path, do_truncate=True)

    def _follow_feedback_cb(self, feedback_msg):
        feedback = feedback_msg.feedback
        self._logd(f'距离目标: {feedback.distance_to_goal:.2f} m, '
                   f'速度: {feedback.speed:.2f} m/s')

    # ============================================================
    # 四、雷达停车 (前方障碍)
    # ============================================================
    def _scan_callback(self, msg):
        """订阅融合全向扫描, 检测前方 ±front_angle° 内是否有障碍靠近.

        有障碍 -> 停车(取消 FollowPath goal); 障碍消失 -> 恢复跟踪.
        手动暂停期间完全不介入: 否则障碍一消失就会把车自动开走, 无视 stop 指令.
        """
        # 无论什么状态都缓存最近一帧全向扫描 (出发前转身空间检查用)
        if len(msg.ranges) > 0:
            self._last_scan_full = msg

        # 正在原地旋转对准期间: 跳过正前方雷达停车.
        # 旋转时机器人朝向在变, 正前方探测不准, 且旋转控制正在用 /cmd_vel.
        if self._rotating:
            return

        # 关键门禁: 只有正常跟踪 / 雷达暂停这两种状态才参与自动停车与恢复.
        # 手动暂停(PAUSED_MANUAL)、对准中(ALIGNING)、空闲、已完成 -> 一律不介入.
        if self._state not in (self.FOLLOWING, self.PAUSED_OBSTACLE):
            if self._state == self.PAUSED_MANUAL:
                self._logd('手动暂停中, 雷达自动恢复已禁用')
            return
        if len(msg.ranges) == 0:
            return

        front_rad = self._front_angle * math.pi / 180.0
        obstacle = False
        min_dist = float('inf')
        for i in range(len(msg.ranges)):
            angle = msg.angle_min + i * msg.angle_increment
            # 只检测前方 ±front_angle 范围 (雷达在 base_link 原点, 0 角度即正前方)
            if abs(angle) > front_rad:
                continue
            r = msg.ranges[i]
            if not math.isfinite(r) or r <= msg.range_min or r >= msg.range_max:
                continue
            if r < min_dist:
                min_dist = r
            if r < self._stop_distance:
                obstacle = True

        if obstacle:
            if self._state == self.FOLLOWING:
                self._state = self.PAUSED_OBSTACLE
                self._logw(
                    f'检测到前方障碍 (最近 {min_dist:.2f}m < '
                    f'{self._stop_distance}m), 停车等待')
                self._cancel_goal()
        else:
            if self._state == self.PAUSED_OBSTACLE:
                self._state = self.FOLLOWING
                self._logi('前方障碍已消失, 恢复跟踪')
                self._follow_retry_count = 0
                self._retry_follow_path()

    # ============================================================
    # 五、路径截断 (从机器人当前位置起, 只保留剩余部分)
    # ============================================================
    def truncate_path_from_robot(self, path):
        """从机器人当前位置截断路径, 只保留其后的部分作为导航目标.

        单调推进: 只允许在上次匹配索引之后搜索 (留 _backtrack_pts 个点的回退余量),
        防止路径自交 / 有平行折返段时匹配到错误的段上导致车突然往回走.
        """
        if path is None or not path.poses:
            return path
        pos = self.get_robot_position()
        if pos is None:
            self._logw('无法获取机器人位置, 不截断路径')
            return path
        rx, ry = pos
        poses = path.poses
        n = len(poses)
        if n < 2:
            return path

        # 单调推进的搜索起点
        start_i = self._progress_idx - self._backtrack_pts
        if start_i < 0 or start_i >= n - 1:
            start_i = 0

        best_idx = start_i
        best_dist = float('inf')
        for i in range(start_i, n - 1):
            ax = poses[i].pose.position.x
            ay = poses[i].pose.position.y
            bx = poses[i + 1].pose.position.x
            by = poses[i + 1].pose.position.y
            dx, dy = bx - ax, by - ay
            seg_len2 = dx * dx + dy * dy
            if seg_len2 < 1e-12:
                continue
            # 机器人到该段的投影参数
            t = ((rx - ax) * dx + (ry - ay) * dy) / seg_len2
            t = max(0.0, min(1.0, t))
            d = math.hypot(rx - (ax + t * dx), ry - (ay + t * dy))
            if d < best_dist:
                best_dist = d
                best_idx = i

        self._progress_idx = best_idx
        trunc_poses = poses[best_idx:]
        if not trunc_poses:
            trunc_poses = poses

        new_path = Path()
        new_path.header.frame_id = path.header.frame_id
        new_path.header.stamp = self._node.get_clock().now().to_msg()
        new_path.poses = trunc_poses
        self._logi(
            f'截断路径: 原{len(poses)}点 -> 剩余{len(trunc_poses)}点, '
            f'从点{best_idx}开始 (机器人({rx:.2f},{ry:.2f}))')
        return new_path

    # ============================================================
    # 六、出发 / 恢复前的原地旋转对准
    # ============================================================
    def _prepare_and_start(self, path, do_truncate=True):
        """出发前流程: 计算目标朝向 -> 已在容差内则直接跟踪;
        否则检查转身空间 -> 原地旋转 -> 再跟踪.

        每个阶段之间都检查是否已被手动停车指令打断.
        """
        if path is None or not path.poses:
            self._loge('路径为空, 无法启动跟踪')
            return

        # 1. 计算目标朝向 (路径起始段走向)
        target_yaw = self._compute_target_yaw_from_path(path)
        if target_yaw is None:
            self._logw('无法计算目标朝向, 直接开始跟踪')
            self._send_path_via_action(path, do_truncate=do_truncate)
            return

        # 2. 获取当前朝向, 判断是否已在容差内
        self._logi('等待获取定位朝向 (AMCL/TF)...')
        current_yaw = self._wait_for_yaw(timeout=10.0)
        if self._pause_requested():
            self._logi('出发对准被停车指令打断')
            return
        if current_yaw is None:
            self._logw('无法获取当前朝向, 跳过旋转对准直接跟踪')
            self._send_path_via_action(path, do_truncate=do_truncate)
            return

        err = abs(self._normalize_angle(target_yaw - current_yaw))
        self._logi(
            f'出发对准: 当前朝向={math.degrees(current_yaw):.2f}°, '
            f'目标朝向={math.degrees(target_yaw):.2f}°, 误差={math.degrees(err):.2f}°')

        if err <= self._turn_yaw_tol:
            self._logi(
                f'初始朝向已在容差 ±{math.degrees(self._turn_yaw_tol):.1f}° 内, 直接开始跟踪')
            if self._pause_requested():
                self._logi('出发对准被停车指令打断')
                return
            self._send_path_via_action(path, do_truncate=do_truncate)
            return

        # 3. 需要旋转: 先检查转身空间
        if not self._wait_rotation_space():
            if self._pause_requested():
                self._logi('等待转身空间时被停车指令打断')
                return
            self._loge('转身空间不足, 放弃本次导航')
            return

        # 4. 脚本内自控原地旋转对准 (直接发 /cmd_vel)
        self._rotating = True
        try:
            ok, msg = self._rotate_to_yaw_blocking(target_yaw)
        finally:
            self._rotating = False
            self._publish_cmd_vel_stop()
        if self._pause_requested():
            self._logi('旋转对准被停车指令打断')
            return
        if not ok:
            self._loge(f'旋转对准失败: {msg}')
            return
        self._logi(f'旋转对准完成: {msg}')

        # 5. 旋转完成后开始跟踪
        self._send_path_via_action(path, do_truncate=do_truncate)

    def _compute_target_yaw_from_path(self, path, arc=None):
        """计算旋转对准的目标朝向: 沿路径从起点走 arc 米后的方向.

        不用相邻两点算方向: 平滑后点距只有 0.04m, 数值上太脆弱.
        """
        if arc is None:
            arc = self._align_arc
        if path is None or not path.poses or len(path.poses) < 2:
            return None
        p0 = path.poses[0].pose.position
        for i in range(1, len(path.poses)):
            p = path.poses[i].pose.position
            dx = p.x - p0.x
            dy = p.y - p0.y
            if math.hypot(dx, dy) >= arc:
                return math.atan2(dy, dx)
        # 路径总长不足 arc, 用最后一点
        p = path.poses[-1].pose.position
        dx = p.x - p0.x
        dy = p.y - p0.y
        if math.hypot(dx, dy) < 1e-6:
            return None
        return math.atan2(dy, dx)

    def _rotation_space_clear(self):
        """检查机器人周围是否允许转身: 以 base_link 为中心, 半径 = 对角线一半的圆内无障碍."""
        if self._last_scan_full is None or len(self._last_scan_full.ranges) == 0:
            return False  # 尚无 scan 数据, 保守视为不可转身
        msg = self._last_scan_full
        for r in msg.ranges:
            if not math.isfinite(r):
                continue
            if r <= msg.range_min or r >= msg.range_max:
                continue
            if r < self._turn_radius:
                return False
        return True

    def _wait_rotation_space(self):
        """等待转身空间足够. 超时 / 被停车指令打断返回 False."""
        self._logi(f'等待转身空间: 需半径 {self._turn_radius:.3f}m 圆内无障碍...')
        t_start = self._node.get_clock().now()
        while rclpy.ok():
            if self._shutdown_requested or self._pause_requested():
                return False
            # 处理挂起的 ROS 回调, 保证 scan_callback 更新最新帧
            rclpy.spin_once(self._node, timeout_sec=0.1)
            if self._rotation_space_clear():
                self._logi('转身空间已满足, 可以原地旋转')
                return True
            elapsed = (self._node.get_clock().now() - t_start).nanoseconds / 1e9
            if elapsed > self._turn_space_timeout:
                self._loge(f'等待转身空间超时 ({self._turn_space_timeout}s), 放弃本次导航')
                return False
        return False

    def _rotate_to_yaw_blocking(self, target_yaw):
        """脚本内自控原地旋转: 直接发 /cmd_vel 做角度闭环. 返回 (success, message).

        每轮循环检查全向圆内空间, 有障碍就发 0 速度卡住, 障碍消失再恢复旋转.
        """
        dt = 1.0 / self._rot_cmd_rate
        self._logi(f'开始脚本内原地旋转对准: 目标={math.degrees(target_yaw):.2f}°')

        current = self._get_current_yaw()
        if current is None:
            return False, '无法获取起始朝向'
        start_yaw = current
        t_start = time.monotonic()
        last_log = 0.0

        while rclpy.ok():
            # 退出 / 手动停车: 立即停止并退出旋转
            if self._shutdown_requested:
                self._publish_cmd_vel_stop()
                return False, '已请求退出'
            if self._pause_requested():
                self._publish_cmd_vel_stop()
                return False, '被手动停车指令打断'

            # 超时保护
            if time.monotonic() - t_start > self._rot_timeout:
                self._publish_cmd_vel_stop()
                final = self._get_current_yaw() or start_yaw
                err = self._normalize_angle(target_yaw - final)
                return False, f'旋转超时, 误差 {math.degrees(abs(err)):.2f}° 未到位'

            # 圆内出现障碍: 发 0 速度卡住, 等障碍消失
            if not self._rotation_space_clear():
                self._logw(
                    f'旋转中圆内有障碍 (半径 {self._turn_radius:.3f}m), '
                    f'发0速度卡住, 等待障碍消失...')
                while rclpy.ok() and not self._rotation_space_clear():
                    if self._shutdown_requested or self._pause_requested():
                        self._publish_cmd_vel_stop()
                        return False, '已请求退出' if self._shutdown_requested else '被手动停车指令打断'
                    self._cmd_vel_pub.publish(Twist())
                    rclpy.spin_once(self._node, timeout_sec=0.02)
                    time.sleep(dt)
                if self._pause_requested():
                    self._publish_cmd_vel_stop()
                    return False, '被手动停车指令打断'
                self._logi('圆内障碍已消失, 恢复旋转')
                continue

            # 处理挂起的 ROS 回调 (amcl_pose 订阅 / scan), 否则朝向永远停在首帧
            rclpy.spin_once(self._node, timeout_sec=0.05)

            current = self._get_current_yaw()
            if current is None:
                self._publish_cmd_vel_stop()
                time.sleep(dt)
                continue
            err = self._normalize_angle(target_yaw - current)

            # 到位判定: 进容差后停车复检, 防震荡误判
            if abs(err) <= self._rot_tol:
                self._publish_cmd_vel_stop()
                time.sleep(0.3)
                rclpy.spin_once(self._node, timeout_sec=0.05)
                current2 = self._get_current_yaw() or current
                err2 = self._normalize_angle(target_yaw - current2)
                if abs(err2) <= self._rot_tol:
                    self._publish_cmd_vel_stop()
                    return True, f'旋转对准成功 yaw={math.degrees(current2):.2f}°'
                current = current2
                err = err2

            direction = 1.0 if err >= 0 else -1.0
            mag = abs(self._rot_kp * err)
            if mag < self._rot_min_ang:
                mag = self._rot_min_ang
            if mag > self._rot_max_ang:
                mag = self._rot_max_ang

            cmd = Twist()
            cmd.angular.z = direction * mag
            self._cmd_vel_pub.publish(cmd)

            now = time.monotonic()
            if now - last_log > 0.5:
                self._logi(
                    f'  旋转对准: 当前={math.degrees(current):.2f}°, '
                    f'误差={math.degrees(err):+.2f}°, 角速度={direction * mag:.3f}rad/s')
                last_log = now

            time.sleep(dt)

        self._publish_cmd_vel_stop()
        return False, 'rclpy 已关闭'

    # ============================================================
    # 七、定位 / 位姿工具
    # ============================================================
    def get_robot_position(self):
        """获取机器人在 map 坐标系下的实际位置 (x, y), 失败返回 None"""
        try:
            trans = self._tf_buffer.lookup_transform(
                self.global_frame, 'base_link', rclpy.time.Time())
            return trans.transform.translation.x, trans.transform.translation.y
        except Exception:
            return None

    def _get_robot_pose(self):
        """获取机器人在 map 系下的完整位姿 (x, y, yaw), 失败返回 None.
        优先 TF (map->base_link), 无数据时回退 /amcl_pose 缓存.
        """
        try:
            t = self._tf_buffer.lookup_transform(
                self.global_frame, 'base_link', rclpy.time.Time())
            tr = t.transform.translation
            q = t.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return tr.x, tr.y, yaw
        except Exception:
            if self._amcl_pose is not None:
                return self._amcl_pose
            return None

    def distance_to_goal(self):
        """计算机器人实际位置 到 终点 的距离, 失败返回 None"""
        if self._goal_point is not None:
            tx, ty = self._goal_point
        elif self._path is not None and self._path.poses:
            ep = self._path.poses[-1].pose.position
            tx, ty = ep.x, ep.y
        else:
            return None
        pos = self.get_robot_position()
        if pos is None:
            return None
        return math.hypot(tx - pos[0], ty - pos[1])

    def _quat_to_yaw(self, q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _amcl_pose_cb(self, msg):
        """缓存 /amcl_pose 位姿, 供出发旋转对准 / 新目标指令取机器人当前位姿."""
        q = msg.pose.pose.orientation
        yaw = self._quat_to_yaw(q)
        self._amcl_yaw = yaw
        p = msg.pose.pose.position
        self._amcl_pose = (p.x, p.y, yaw)

    def _get_current_yaw(self):
        """获取机器人当前 yaw (map 系), 失败返回 None.
        优先读 /amcl_pose 定位话题; 无数据时回退到 TF (map->base_link).
        """
        if self._amcl_yaw is not None:
            return self._amcl_yaw
        try:
            t = self._tf_buffer.lookup_transform(
                self.global_frame, 'base_link', rclpy.time.Time())
            return self._quat_to_yaw(t.transform.rotation)
        except Exception:
            return None

    def _wait_for_yaw(self, timeout=10.0):
        """等待获取到定位朝向 (AMCL 或 TF 就绪), 返回 yaw 或 None."""
        t_start = self._node.get_clock().now()
        while rclpy.ok():
            if self._shutdown_requested or self._pause_requested():
                return None
            yaw = self._get_current_yaw()
            if yaw is not None:
                return yaw
            elapsed = (self._node.get_clock().now() - t_start).nanoseconds / 1e9
            if elapsed > timeout:
                self._logw(f'等待定位朝向超时 ({timeout:.0f}s), AMCL/TF 仍无数据')
                return None
            rclpy.spin_once(self._node, timeout_sec=0.1)
        return None

    @staticmethod
    def _normalize_angle(a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def _publish_cmd_vel_stop(self):
        """发布多次 /cmd_vel 停车指令"""
        stop = Twist()
        for _ in range(3):
            self._cmd_vel_pub.publish(stop)

    # ============================================================
    # 八、外部指令 (ROS 服务)
    # ============================================================
    def _cmd_service_cb(self, request, response):
        """指令服务回调: 执行 stop / resume / status / quit / help 并返回执行结果.

        服务在 ROS 线程里回调, 因此可以直接操作状态机, 无需额外同步.
        """
        raw = request.command
        cmd = normalize_command(raw)

        if cmd is None:
            response.success = False
            response.message = (
                f'未知指令: "{raw}", 可用: stop / resume / status / quit / help')
            response.state = self._state
            response.detail = ''
            self._logw(f'[指令服务] {response.message}')
            return response

        try:
            success, message = self.handle_command(cmd)
        except Exception as e:
            success, message = False, f'执行指令异常: {e}'

        response.success = success
        response.message = message
        response.state = self._state
        response.detail = self._status_detail() if cmd == 'status' else ''

        (self._logi if success else self._logw)(
            f'[指令服务] {cmd} -> {"成功" if success else "失败"}: {message}')
        return response

    def handle_command(self, cmd):
        """执行一条已归一化的指令, 返回 (success, message)"""
        if cmd == 'stop':
            return self.cmd_stop()
        if cmd == 'resume':
            return self.cmd_resume()
        if cmd == 'status':
            return True, self._status_detail()
        if cmd == 'help':
            return True, COMMAND_HELP
        if cmd == 'quit':
            return self.cmd_quit()
        return False, f'未知指令: {cmd}'

    def _status_detail(self):
        """状态详情: 状态 / 位置 / 距终点 / 剩余点数 / 重发次数"""
        pose = self._get_robot_pose()
        if pose is not None:
            pos_txt = f'({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.1f}°)'
        else:
            pos_txt = '未知'
        dist = self.distance_to_goal()
        dist_txt = f'{dist:.2f}m' if dist is not None else '未知'
        left = len(self._path.poses) if self._path is not None else 0
        return (f'状态={self._state} | 位置={pos_txt} | 距终点={dist_txt} | '
                f'缓存路径={left}点 | 已重发={self._follow_retry_count}次')

    def cmd_quit(self):
        """停车并退出节点"""
        self._shutdown('手动退出')
        return True, '退出: 正在取消导航任务并关闭节点'

    # ============================================================
    # 九、退出处理
    # ============================================================
    def _setup_signal_handler(self):
        try:
            signal.signal(signal.SIGINT, self._signal_handler)
        except Exception:
            pass

    def _signal_handler(self, signum, frame):
        """Ctrl+C: 置退出标志 + 发停车, 让阻塞循环(旋转/等待)感知并尽快退出"""
        if self._shutdown_requested:
            # 第二次 Ctrl+C: 强制立即退出
            self._loge('再次收到 Ctrl+C, 强制退出')
            os._exit(1)
        self._logw('收到 Ctrl+C, 正在取消导航任务并停止...')
        self._shutdown('Ctrl+C')

    def _shutdown(self, reason=''):
        """请求退出: 打断阻塞循环 + 取消 goal + 延迟触发 rclpy.shutdown"""
        self._shutdown_requested = True
        self._state = self.DONE
        self._pending_resume = False
        if reason:
            self._exit_reason = reason
        # 立即发停车指令 (让机器人停下)
        try:
            self._publish_cmd_vel_stop()
        except Exception:
            pass
        self._cancel_goal()
        # 延迟退出: 阻塞循环检查到 _shutdown_requested 后提前退出, 再由定时器收尾
        self._schedule_exit(delay=0.5)

    def _schedule_exit(self, delay=0.1):
        self._exit_timer = self._destroy_timer(self._exit_timer)
        self._exit_timer = self._node.create_timer(delay, self._exit_after_goal)

    def _exit_after_goal(self):
        if self._exit_timer is not None:
            self._node.destroy_timer(self._exit_timer)
            self._exit_timer = None
        self._logi(f'{self._exit_reason}, 节点退出')
        # 通过定时器回调在事件循环中退出, 避免在 action 回调线程直接 shutdown 的时序问题
        rclpy.shutdown()

    def _destroy_timer(self, timer):
        """销毁定时器并返回 None (便于 self.x = self._destroy_timer(self.x) 写法)"""
        if timer is not None:
            try:
                self._node.destroy_timer(timer)
            except Exception:
                pass
        return None
