#!/usr/bin/env python3
"""Nav2 全局路径规划调用端 (规划 + 平滑), 执行层已拆到 nav_executor.py.

功能:
  - 从 yaml 读取多个路点
  - 规划前先清空全局 costmap 障碍
  - 调用 Nav2 planner_server 的 compute_path_through_poses action (多点 A*)
  - 对规划结果做平滑处理 (路径简化 + 样条/贝塞尔/Theta* 等, 见 path_smoother.py)
  - 发布平滑路径到 /path_agv (供跟踪算法使用), 同时保留原始 /path
  - 可选: 启用 Nav2 跟踪, 把平滑路径交给 NavExecutor 跟踪
  - 对外提供 /agv_nav_cmd 服务, 接受 stop / resume / status / quit 指令

模块划分:
  path_smoother.py  平滑算法 (纯计算, 不依赖 ROS)
  nav_executor.py   执行层: FollowPath 跟踪 / 雷达避障停车 / 出发对准 /
                    手动暂停与继续 / 指令服务

用法 1: 启动导航 (常驻进程, 负责规划、平滑、跟踪、执行指令)
  ros2 run agv_nav nav2_planner_client.py <yaml路径> [模式] [跟踪]
  模式: spline(Catmull-Rom, 默认) / linear(纯线性加密) / hybrid(样条->加密->稀疏->样条)
        / bezier(简化->贝塞尔) / rawbezier(原始路径->贝塞尔)
        / theta(Theta*式直线拟合) / thetab(样条圆滑+Theta*直线拟合)
        / thetac(Theta直线拟合+硬转角圆弧优化)
  跟踪: follow(开启 Nav2 FollowPath 跟踪) / 省略或其它(仅规划发布, 不跟踪)
  例:  ros2 run agv_nav nav2_planner_client.py wp.yaml thetac follow

用法 2: 下发指令 (一次性进程, 通过服务发给上面那个常驻节点, 发完即退)
  ros2 run agv_nav nav2_planner_client.py <yaml路径> <指令>
  指令 (大小写不敏感):
    stop   / s    停车: 取消当前导航任务 (障碍消失后也不自动前进)
    resume / r    继续: 沿之前规划好的路径剩余段继续行驶 (不重新规划)
    status / st   查询: 状态 / 位置 / 距终点距离 / 剩余路径点数
    help   / h    查看指令帮助
    quit   / q    停车并退出导航节点
  例:  ros2 run agv_nav nav2_planner_client.py /home/ztl/agv_robot/src/agv_nav/path/210.yaml stop

  注: 指令模式下 yaml 路径不会被读取, 只是为了兼容写法; 指令通过全局服务送达,
      与具体哪份路点文件无关.
"""

import os
import sys
import math
import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathThroughPoses
from nav2_msgs.srv import ClearEntireCostmap

# 保证从源码目录或 install 目录运行时都能 import 同目录下的模块
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from path_smoother import PathSmoother, compute_yaws            # noqa: E402
from nav_executor import (                                      # noqa: E402
    NavExecutor, SERVICE_NAME, normalize_command, COMMAND_HELP)

from agv_nav.srv import AgvCommand                             # noqa: E402


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class Nav2PlannerClient(Node):
    def __init__(self, yaml_path, mode='spline', enable_follow=False):
        super().__init__('nav2_planner_client')
        self.global_frame = 'map'
        self.spline_res = 0.04      # 平滑采样间距(m)
        # 平滑模式: spline / linear / hybrid / bezier / rawbezier / theta / thetab / thetac
        self.smoothing_mode = mode
        # 平滑器 (纯计算, 可单独测试)
        self._smoother = PathSmoother(
            mode=mode,
            spline_res=self.spline_res,
            log=self.get_logger().debug)
        # 是否启用 Nav2 FollowPath 跟踪
        self.enable_follow = enable_follow
        self.get_logger().info(f'平滑模式: {mode}, 启用FollowPath跟踪: {enable_follow}')

        # 1. 读路点
        self.keypoints = self.load_keypoints_from_yaml(yaml_path)
        if not self.keypoints:
            self.get_logger().error(f'未从 {yaml_path} 读到路点')
            raise SystemExit(1)
        self.get_logger().info(f'读取 {len(self.keypoints)} 个路点')
        # 是否把 keypoints[0] 当作规划起点:
        # True(默认, yaml 第一个点为起点) / False(交给 Nav2 用机器人当前位姿作为起点)
        self._use_start_pose = True

        # 2. 规划 action client (Nav2)
        self._planner_client = ActionClient(
            self, ComputePathThroughPoses, 'compute_path_through_poses')
        self.get_logger().info('等待 Nav2 规划服务 compute_path_through_poses...')
        if not self._planner_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('无法连接 Nav2 规划服务, 请先启动 nav_launch.py')
            raise SystemExit(1)
        self.get_logger().info('已连接 Nav2 规划服务')

        # 3. 清空 costmap 障碍 client
        self._clear_client = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self._clear_client.wait_for_service(timeout_sec=5.0)

        # 4. 发布: 原始路径 /path, 平滑路径 /path_agv
        self._path_pub = self.create_publisher(Path, '/path', 10)
        self._path_agv_pub = self.create_publisher(Path, '/path_agv', 10)
        # 缓存最近一次平滑路径, 供周期重发布 (保证 RViz 一直显示)
        self._last_smooth_path = None

        # 5. 执行层: FollowPath 跟踪 / 雷达停车 / 出发对准 / 手动暂停与继续 / 终端指令
        #    必须在 rclpy.spin 之前构造 (内部会同步等待 /follow_path 服务)
        self._executor = NavExecutor(
            self, global_frame=self.global_frame, enable_follow=enable_follow)

        # 6. 周期发布平滑路径到 /path_agv (保证 RViz 一直显示, 即使规划后无新数据)
        self._repub_timer = self.create_timer(0.5, self.republish_path)

        # 7. 开始: 先清空障碍, 再规划
        self.clear_then_plan()

    # ---------- 读 yaml ----------
    def load_keypoints_from_yaml(self, filepath):
        try:
            with open(filepath, 'r') as f:
                data = yaml.safe_load(f)
        except Exception as e:
            self.get_logger().error(f'读取 yaml 失败: {e}')
            return []

        points = data.get('path_points', data) if isinstance(data, dict) else data
        if not isinstance(points, list):
            self.get_logger().error('yaml 里没有路点列表')
            return []

        keypoints = []
        for item in points:
            if isinstance(item, dict):
                pos = item.get('position', {})
                ori = item.get('orientation', {})
                keypoints.append({
                    'position': {
                        'x': float(pos.get('x', 0.0)),
                        'y': float(pos.get('y', 0.0)),
                        'z': float(pos.get('z', 0.0)),
                    },
                    'orientation': {
                        'x': float(ori.get('x', 0.0)),
                        'y': float(ori.get('y', 0.0)),
                        'z': float(ori.get('z', 0.0)),
                        'w': float(ori.get('w', 1.0)),
                    }
                })
        return keypoints

    def create_pose_from_keypoint(self, kp):
        p = PoseStamped()
        p.header.frame_id = self.global_frame
        p.pose.position.x = kp['position']['x']
        p.pose.position.y = kp['position']['y']
        p.pose.position.z = kp['position']['z']
        p.pose.orientation.x = kp['orientation']['x']
        p.pose.orientation.y = kp['orientation']['y']
        p.pose.orientation.z = kp['orientation']['z']
        p.pose.orientation.w = kp['orientation']['w']
        return p

    # ---------- 先清空障碍, 再规划 (异步回调链) ----------
    def clear_then_plan(self):
        self.get_logger().info('规划前清空全局 costmap 障碍...')
        req = ClearEntireCostmap.Request()
        future = self._clear_client.call_async(req)
        future.add_done_callback(self.clear_done_callback)

    def clear_done_callback(self, future):
        try:
            if future.result() is not None:
                self.get_logger().info('全局 costmap 障碍已清空')
            else:
                self.get_logger().warn('清空全局 costmap 失败, 继续规划')
        except Exception as e:
            self.get_logger().warn(f'清空全局 costmap 异常: {e}')
        self.call_planner_action()

    # ---------- Nav2 多点规划 (异步回调) ----------
    def call_planner_action(self):
        goal_msg = ComputePathThroughPoses.Goal()
        if self._use_start_pose and len(self.keypoints) > 1:
            # 第一个路点作为起点, 其余作为途经/终点
            goal_msg.start = self.create_pose_from_keypoint(self.keypoints[0])
            goal_msg.goals = [self.create_pose_from_keypoint(kp)
                              for kp in self.keypoints[1:]]
            goal_msg.use_start = True
        else:
            # 不指定起点 (use_start=False), Nav2 自动用机器人当前位姿作为起点
            goal_msg.goals = [self.create_pose_from_keypoint(kp)
                              for kp in self.keypoints]
            goal_msg.use_start = False

        self.get_logger().info(
            f'发送 Nav2 多点规划: '
            f'{"start + " if goal_msg.use_start else "当前位姿起 + "}'
            f'{len(goal_msg.goals)} 个途经点')
        send_future = self._planner_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.planner_response_callback)

    def planner_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav2 规划 goal 被拒绝')
            return
        self.get_logger().info('Nav2 规划 goal 已接受, 等待结果...')
        get_result = goal_handle.get_result_async()
        get_result.add_done_callback(self.planner_result_callback)

    def planner_result_callback(self, future):
        status = future.result().status
        result = future.result().result

        if status != 4:  # SUCCEEDED
            self.get_logger().error(f'Nav2 规划失败, status={status}')
            # 不强制 shutdown, 保持节点运行便于排查
            return

        raw_path = result.path
        raw_path.header.frame_id = self.global_frame
        raw_path.header.stamp = self.get_clock().now().to_msg()
        self._path_pub.publish(raw_path)
        self.get_logger().info(f'Nav2 原始路径 {len(raw_path.poses)} 点, 已发布 /path')

        # 调试: 打印路径起点/终点 vs 路点 (确认路径是否完整覆盖所有路点)
        if raw_path.poses:
            start_p = raw_path.poses[0].pose.position
            end_p = raw_path.poses[-1].pose.position
            self.get_logger().info(
                f'[调试] 规划路径: 起点({start_p.x:.2f},{start_p.y:.2f}) -> '
                f'终点({end_p.x:.2f},{end_p.y:.2f})')
        if self.keypoints and raw_path.poses:
            last_kp = self.keypoints[-1]
            end_p = raw_path.poses[-1].pose.position
            kx = last_kp['position']['x']
            ky = last_kp['position']['y']
            dx = kx - end_p.x
            dy = ky - end_p.y
            self.get_logger().info(
                f'[调试] 最后一个路点({kx:.2f},{ky:.2f}) '
                f'vs 路径终点({end_p.x:.2f},{end_p.y:.2f}), 偏差({dx:.2f},{dy:.2f})')

        # 平滑处理 -> /path_agv
        smooth_path = self.smooth_path(raw_path)
        self._last_smooth_path = smooth_path
        self._path_agv_pub.publish(smooth_path)
        self.get_logger().info(f'平滑路径 {len(smooth_path.poses)} 点, 已发布 /path_agv')

        # 若启用 Nav2 跟踪, 交给执行层: 出发前先原地旋转对准, 再跟踪
        if self.enable_follow:
            goal_point = self.final_goal_point()
            self._executor.start(smooth_path, goal_point)

        self.get_logger().info('规划+平滑完成, 节点保持运行 (Ctrl+C 退出)')

    def final_goal_point(self):
        """取最后一个路点作为终点 (用于到达校验)"""
        if not self.keypoints:
            return None
        kp = self.keypoints[-1]
        return kp['position']['x'], kp['position']['y']

    def republish_path(self):
        """周期重新发布缓存的平滑路径到 /path_agv, 保证 RViz 一直显示路径."""
        if self._last_smooth_path is None or not self._last_smooth_path.poses:
            return
        # 更新时间戳再发布, 保证 RViz 不因旧时间戳而丢弃
        self._last_smooth_path.header.stamp = self.get_clock().now().to_msg()
        self._path_agv_pub.publish(self._last_smooth_path)

    # ---------- 平滑处理 ----------
    def smooth_path(self, path):
        """对 Nav2 原始路径做平滑, 返回平滑后的 Path (带 yaw).

        算法本身在 path_smoother.PathSmoother 里 (纯计算, 不依赖 ROS),
        这里只负责 点列 <-> nav_msgs/Path 的转换.
        """
        if not path.poses:
            return path

        pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        smooth_pts = self._smoother.smooth(pts)
        yaws = compute_yaws(smooth_pts)

        out = Path()
        out.header.frame_id = self.global_frame
        out.header.stamp = self.get_clock().now().to_msg()
        for (x, y), yaw in zip(smooth_pts, yaws):
            pose = PoseStamped()
            pose.header = out.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation = yaw_to_quaternion(yaw)
            out.poses.append(pose)
        return out


def _extract_command(argv):
    """扫描命令行参数, 若出现已知指令则返回归一化后的指令, 否则返回 None.

    与"模式/跟踪"参数不会冲突: 平滑模式是 spline/linear/hybrid/bezier/rawbezier/
    theta/thetab/thetac, 跟踪参数是 follow, 与指令词无交集.
    """
    for arg in argv:
        cmd = normalize_command(arg)
        if cmd is not None:
            return cmd
    return None


def _run_command_client(command, timeout=10.0):
    """一次性指令客户端: 连上常驻节点的指令服务, 发指令, 打印结果后退出.

    返回进程退出码: 0 成功 / 1 连接或调用失败 / 2 服务端拒绝执行.
    """
    node = rclpy.create_node('agv_nav_cmd_client')
    cli = node.create_client(AgvCommand, SERVICE_NAME)
    try:
        if not cli.wait_for_service(timeout_sec=timeout):
            print(
                f'[FAIL] 找不到指令服务 {SERVICE_NAME} (等待 {timeout}s 超时)\n'
                f'       请确认导航节点已用 follow 模式启动, 例如:\n'
                f'       ros2 run agv_nav nav2_planner_client.py <yaml> thetac follow')
            return 1

        request = AgvCommand.Request()
        request.command = command
        future = cli.call_async(request)
        if not rclpy.spin_until_future_complete(node, future, timeout_sec=timeout):
            print(f'[FAIL] 调用 {SERVICE_NAME} 超时 ({timeout}s), 指令: {command}')
            return 1

        result = future.result()
        if result is None:
            print(f'[FAIL] 服务 {SERVICE_NAME} 返回空响应, 指令: {command}')
            return 1

        tag = 'OK  ' if result.success else 'FAIL'
        print(f'[{tag}] {command} | state={result.state} | {result.message}')
        if result.detail:
            print(f'       {result.detail}')
        return 0 if result.success else 2
    finally:
        node.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]

    try:
        if not argv:
            print(__doc__)
            return

        # 指令模式: 参数里出现已知指令 -> 变身为一次性客户端, 发完即退
        command = _extract_command(argv)
        if command is not None:
            if command == 'help':
                print(COMMAND_HELP)
                return
            sys.exit(_run_command_client(command))

        # 正常启动: nav2_planner_client <yaml路径> [模式] [跟踪]
        yaml_path = argv[0]
        mode = argv[1] if len(argv) > 1 else 'spline'
        enable_follow = (argv[2].lower() == 'follow') if len(argv) > 2 else False

        node = Nav2PlannerClient(yaml_path, mode=mode, enable_follow=enable_follow)
        try:
            rclpy.spin(node)
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
