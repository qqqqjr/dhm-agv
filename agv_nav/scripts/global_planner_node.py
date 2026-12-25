#!/usr/bin/env python3
"""
AGV 自研全局路径规划节点 (考虑车体大小, 平滑)

功能:
  - 订阅 /global_costmap/costmap_raw (含 scan 实时障碍 + keepout_points 虚拟墙)
  - 用矩形 footprint (车体大小) 做障碍膨胀, 替代圆形膨胀
  - 自研 A* + 矩形碰撞检测 (检查车体 4 个角点是否都在非障碍栅格)
  - Catmull-Rom 样条平滑 (路径更柔顺)
  - 每点输出 yaw (沿切线), 跟踪器可基于航向
  - 提供服务 plan_path: 一次传多个路点
  - 发布平滑后的路径到 /path
"""

import math
import heapq
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
from nav2_msgs.msg import Costmap
from agv_nav.srv import PlanPath


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class GlobalPlannerNode(Node):
    def __init__(self):
        super().__init__('global_planner_node')

        # ---- 参数 ----
        self.declare_parameter('costmap_topic', '/global_costmap/costmap_raw')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('obstacle_threshold', 200)
        self.declare_parameter('treat_unknown_as_obstacle', False)
        # 车体尺寸 (m): 长沿 x 轴, 宽沿 y 轴
        self.declare_parameter('vehicle_length', 0.80)
        self.declare_parameter('vehicle_width', 0.27)
        # 额外安全边距 (m): 在车体大小外再加一圈缓冲
        self.declare_parameter('footprint_padding', 0.03)
        # 远离层半径 (m): 碰撞层之外, 路径尽量远离障碍的缓冲范围
        self.declare_parameter('inflation_radius', 0.35)
        # A* 碰撞阈值 (代价>=该值视为禁止). 默认 253 (避障); 调高(如 999)临时关闭避障
        self.declare_parameter('astar_block_threshold', 253)
        # 是否启用车体体积膨胀 (true: 按 0.8x0.57m 车体膨胀; false: 只避原始障碍, 不做体积约束)
        self.declare_parameter('enable_vehicle_inflation', True)
        # 平滑: 样条采样间距 (m)
        self.declare_parameter('spline_resolution', 0.05)
        # 平滑: Catmull-Rom 张力 (0~1, 越小越贴控制点, 越大越平滑)
        self.declare_parameter('spline_tension', 0.5)

        self.costmap_topic = self.get_parameter('costmap_topic').get_parameter_value().string_value
        self.global_frame = self.get_parameter('global_frame').get_parameter_value().string_value
        self.obstacle_threshold = self.get_parameter('obstacle_threshold').get_parameter_value().integer_value
        self.treat_unknown = self.get_parameter('treat_unknown_as_obstacle').get_parameter_value().bool_value
        self.veh_len = self.get_parameter('vehicle_length').get_parameter_value().double_value
        self.veh_wid = self.get_parameter('vehicle_width').get_parameter_value().double_value
        self.padding = self.get_parameter('footprint_padding').get_parameter_value().double_value
        self.inflation_radius = self.get_parameter('inflation_radius').get_parameter_value().double_value
        self.astar_block_threshold = self.get_parameter(
            'astar_block_threshold').get_parameter_value().integer_value
        self.enable_vehicle_inflation = self.get_parameter(
            'enable_vehicle_inflation').get_parameter_value().bool_value
        self.spline_res = self.get_parameter('spline_resolution').get_parameter_value().double_value
        self.tension = self.get_parameter('spline_tension').get_parameter_value().double_value

        # 状态
        self.costmap = None
        self._costmap_received = False
        # 双层代价表: (size_x, size_y) 二维 int, 0=自由, 1~252=远离层, 253~255=禁止
        self._cost_table = None
        self._meta = None

        # 订阅
        self._costmap_sub = self.create_subscription(
            Costmap, self.costmap_topic, self.costmap_callback, 1)

        # 发布 /path
        self._path_pub = self.create_publisher(Path, '/path', 10)

        # 服务
        self._srv = self.create_service(PlanPath, 'plan_path', self.plan_path_callback)
        self.get_logger().info('自研 A* 全局规划(车体+平滑)已启动: plan_path')
        self.get_logger().info(f'等待 costmap: {self.costmap_topic}')

    # ============================================================
    # costmap 回调: 用车体矩形做障碍膨胀
    # ============================================================
    def costmap_callback(self, msg):
        self.costmap = msg
        meta = msg.metadata
        self._meta = meta
        size_x = meta.size_x
        size_y = meta.size_y
        resolution = meta.resolution
        data = msg.data

        # 双层膨胀生成代价表
        self._cost_table = self.inflate_rect(data, size_x, size_y, resolution)
        self._costmap_received = True

        if not hasattr(self, '_logged_costmap'):
            self._logged_costmap = True
            self.get_logger().info(
                f'已收到 costmap: {size_x}x{size_y} @ {resolution:.3f} m/格, '
                f'车体 {self.veh_len:.2f}x{self.veh_wid:.2f}m (+{self.padding:.2f})')

    def inflate_rect(self, data, size_x, size_y, resolution):
        """双层膨胀, 返回二维代价表 (int), 参考 PythonRobotics 高效思路

        代价含义:
          255     : 原始障碍/致死区 (完全禁止走)
          253~254 : 碰撞层 (车体矩形内, 完全禁止走)
          1~252   : 远离层 (碰撞层外, 可走但 A* 会加权远离)
          0       : 自由区域

        高效实现:
          - 碰撞层: 对每个障碍格做矩形膨胀 (标记禁行)
          - 远离层: 用两遍 BFS/距离传播近似, 避免 O(障碍数*膨胀区) 的暴力嵌套
        """
        size = size_x * size_y
        # 车体半尺寸 (含 padding), 单位格
        if self.enable_vehicle_inflation:
            half_lx_cells = int(math.ceil(((self.veh_len / 2.0) + self.padding) / resolution))
            half_ly_cells = int(math.ceil(((self.veh_wid / 2.0) + self.padding) / resolution))
        else:
            # 去掉体积约束: 碰撞层就是原始障碍本身, 不做车体矩形膨胀
            half_lx_cells = 0
            half_ly_cells = 0
        inflate_cells = int(math.ceil(self.inflation_radius / resolution))

        # 1. 原始障碍 -> 一维 bool
        raw = [False] * size
        for gy in range(size_y):
            base = gy * size_x
            for gx in range(size_x):
                v = data[base + gx]
                if v >= self.obstacle_threshold:
                    raw[base + gx] = True
                elif self.treat_unknown and v == 100:
                    raw[base + gx] = True

        # 2. 碰撞层膨胀 (矩形): 对每个障碍格扩散其矩形邻域
        #    用"行扫描"思想, 先标记原始障碍格, 再对每个障碍格向四周扩散矩形
        collide = [0] * size  # 0=自由, 254=碰撞层, 255=原始障碍
        # 先放原始障碍
        for i in range(size):
            if raw[i]:
                collide[i] = 255

        # 矩形膨胀: 对每个原始障碍, 在其 (half_lx, half_ly) 矩形内标 254
        # 优化: 只对原始障碍点扩散, 用范围循环
        for gy in range(size_y):
            for gx in range(size_x):
                if not raw[gy * size_x + gx]:
                    continue
                x0 = max(0, gx - half_lx_cells)
                x1 = min(size_x - 1, gx + half_lx_cells)
                y0 = max(0, gy - half_ly_cells)
                y1 = min(size_y - 1, gy + half_ly_cells)
                for ny in range(y0, y1 + 1):
                    base = ny * size_x
                    for nx in range(x0, x1 + 1):
                        if collide[base + nx] != 255:
                            collide[base + nx] = 254

        # 3. 远离层: 对碰撞层边界外 inflate_cells 内, 用固定缓行代价
        #    简化: 对每个碰撞层格, 向外扩 inflate_cells 的方形/圆形, 标一个固定远离代价
        #    为提速, 只标一个中间档位代价 (不做逐格距离衰减), 效果接近且快很多
        cost = collide[:]
        safe_cost = 40  # 远离层固定代价 (1~252 之间)
        for gy in range(size_y):
            for gx in range(size_x):
                if collide[gy * size_x + gx] == 0:
                    continue
                x0 = max(0, gx - inflate_cells)
                x1 = min(size_x - 1, gx + inflate_cells)
                y0 = max(0, gy - inflate_cells)
                y1 = min(size_y - 1, gy + inflate_cells)
                inflate_sq = inflate_cells * inflate_cells
                for ny in range(y0, y1 + 1):
                    base = ny * size_x
                    for nx in range(x0, x1 + 1):
                        if cost[base + nx] != 0:
                            continue  # 已是禁止区, 不覆盖
                        dx = nx - gx
                        dy = ny - gy
                        if dx * dx + dy * dy <= inflate_sq:
                            cost[base + nx] = safe_cost

        # 转二维数组返回 (保持与调用方兼容)
        cost2d = [[0] * size_y for _ in range(size_x)]
        for gy in range(size_y):
            base = gy * size_x
            for gx in range(size_x):
                cost2d[gx][gy] = cost[base + gx]
        return cost2d

    # ============================================================
    # 服务回调
    # ============================================================
    def plan_path_callback(self, request, response):
        waypoints = request.waypoints
        if not waypoints:
            response.success = False
            response.message = '路点列表为空'
            return response
        if not self._costmap_received or self._cost_table is None:
            response.success = False
            response.message = f'尚未收到 costmap: {self.costmap_topic}'
            return response

        self.get_logger().info(f'收到规划请求, 共 {len(waypoints)} 个路点')
        try:
            path = self.plan_through_poses(waypoints)
        except Exception as e:
            self.get_logger().error(f'规划异常: {e}')
            response.success = False
            response.message = f'规划异常: {e}'
            return response

        if not path.poses:
            response.success = False
            response.message = '规划失败: 未找到可行路径'
            return response

        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        self._path_pub.publish(path)

        response.success = True
        response.message = f'规划成功, {len(path.poses)} 个路径点'
        response.path = path
        self.get_logger().info(f'规划成功, {len(path.poses)} 个点, 已发布 /path')
        return response

    # ============================================================
    # 依次 A* 连接所有路点
    # ============================================================
    def plan_through_poses(self, waypoints):
        meta = self._meta
        resolution = meta.resolution
        size_x = meta.size_x
        size_y = meta.size_y
        ox = meta.origin.position.x
        oy = meta.origin.position.y
        cost_table = self._cost_table

        full_path = Path()
        full_path.header.frame_id = self.global_frame

        for i in range(len(waypoints) - 1):
            sp = waypoints[i]
            ep = waypoints[i + 1]
            sx, sy = sp.pose.position.x, sp.pose.position.y
            ex, ey = ep.pose.position.x, ep.pose.position.y
            sa = self.yaw_from_quat(sp.pose.orientation)

            seg = self.astar_between(
                (sx, sy), (ex, ey), sa, resolution, size_x, size_y, ox, oy, cost_table)
            if seg is None:
                self.get_logger().error(f'路段 {i}->{i+1} 规划失败')
                return Path()
            full_path.poses.extend(seg.poses)

        return full_path

    def yaw_from_quat(self, q):
        # 四元数 -> yaw (绕 z)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _sign(self, v):
        """返回 v 的符号 (-1, 0, 1), 用于方向比较"""
        if v > 0:
            return 1
        elif v < 0:
            return -1
        return 0

    # ============================================================
    # A* 搜索 + 矩形碰撞检测
    # ============================================================
    def astar_between(self, start, goal, start_yaw, res, size_x, size_y, ox, oy, cost_table):
        """A* 搜索, 参考 PythonRobotics 思路:
        - 节点用 int 索引 (gx + gy*size_x), g_score/came_from 用 list 而非 dict -> 快
        - 碰撞检测只查中心点代价 (膨胀已处理车体) -> 快且准确
        """
        def world_to_grid(wx, wy):
            return int(round((wx - ox) / res)), int(round((wy - oy) / res))

        # 节点 int 索引
        def qidx(gx, gy):
            return gy * size_x + gx

        s_gx, s_gy = world_to_grid(start[0], start[1])
        g_gx, g_gy = world_to_grid(goal[0], goal[1])

        def in_bounds(gx, gy):
            return 0 <= gx < size_x and 0 <= gy < size_y

        if not in_bounds(s_gx, s_gy) or not in_bounds(g_gx, g_gy):
            self.get_logger().error(f'路点超出 costmap: start=({s_gx},{s_gy}), goal=({g_gx},{g_gy})')
            return None

        # 中心点碰撞检测 (膨胀已处理车体)
        def is_blocked(gx, gy):
            if not in_bounds(gx, gy):
                return True
            return cost_table[gx][gy] >= self.astar_block_threshold

        if is_blocked(s_gx, s_gy) or is_blocked(g_gx, g_gy):
            self.get_logger().error(
                f'起点/终点在禁止区: start=({s_gx},{s_gy}), goal=({g_gx},{g_gy})')
            return None

        start_idx = qidx(s_gx, s_gy)
        goal_idx = qidx(g_gx, g_gy)

        # 运动模型 (8 邻域, 含对角)
        motions = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                   (-1, -1, math.hypot(1, 1)), (1, -1, math.hypot(1, 1)),
                   (-1, 1, math.hypot(1, 1)), (1, 1, math.hypot(1, 1))]

        # 启发式: 欧氏距离 (到终点)
        def h(gx, gy):
            return math.hypot(gx - g_gx, gy - g_gy)

        # 搜索范围限制: 起点-终点包围盒外扩 margin, 大幅减少搜索空间
        # margin 自适应: 跨距越大, 预留的绕行空间越大 (至少 60 格 ≈ 2.4m)
        span = max(abs(g_gx - s_gx), abs(g_gy - s_gy))
        search_margin = max(60, int(span * 0.5))  # 跨距一半作 margin, 保证能绕行
        min_sx = max(0, min(s_gx, g_gx) - search_margin)
        max_sx = min(size_x - 1, max(s_gx, g_gx) + search_margin)
        min_sy = max(0, min(s_gy, g_gy) - search_margin)
        max_sy = min(size_y - 1, max(s_gy, g_gy) + search_margin)

        # 用 list 存 g_score / came_from (比 dict 快)
        INF = float('inf')
        g_score = [INF] * (size_x * size_y)
        came_from = [-1] * (size_x * size_y)
        g_score[start_idx] = 0.0

        # 远离层代价权重 (加大 + 平方放大, 让贴墙格子代价显著高于通道中间, 从而走中间)
        cost_weight = 0.03
        # 转弯惩罚 (格单位): 方向改变时额外加代价, 让路径少转向、走直线, 减少扭动
        turn_penalty = 2.0

        open_heap = [(h(s_gx, s_gy), start_idx)]
        iterations = 0
        max_iter = (max_sx - min_sx + 1) * (max_sy - min_sy + 1) * 3

        # 诊断: 记录搜索范围
        self.get_logger().info(
            f'  A* 路段 start=({s_gx},{s_gy}) goal=({g_gx},{g_gy}), '
            f'搜索范围 x:[{min_sx},{max_sx}] y:[{min_sy},{max_sy}]')

        while open_heap:
            iterations += 1
            if iterations > max_iter:
                self.get_logger().error(
                    f'A* 超过迭代上限 ({max_iter}), 已探索 {iterations} 格仍无路, 放弃')
                return None

            _, cur = heapq.heappop(open_heap)
            if cur == goal_idx:
                # 重建路径
                cells = []
                c = cur
                while c != start_idx:
                    cells.append(c)
                    c = came_from[c]
                cells.append(start_idx)
                cells.reverse()
                # 转世界坐标
                world_pts = [(ox + (c % size_x) * res, oy + (c // size_x) * res) for c in cells]
                # 第一层: 路径简化 - 去除锯齿/共线点, 保留真正拐点
                world_pts = self.simplify_path(world_pts)
                # 第二层: Catmull-Rom 样条平滑
                smoothed = self.catmull_rom(world_pts)
                smoothed = self.resample_by_distance(smoothed)
                return self.to_path(smoothed)

            cx = cur % size_x
            cy = cur // size_x

            # 计算当前节点的来向 (从 parent 到 cur 的方向), 用于转弯惩罚
            cur_dir = (0, 0)
            parent_idx = came_from[cur]
            if parent_idx >= 0:
                p_cx = parent_idx % size_x
                p_cy = parent_idx // size_x
                # 归一化方向
                cur_dir = (self._sign(cx - p_cx), self._sign(cy - p_cy))

            for (dx, dy, step_cost) in motions:
                nx, ny = cx + dx, cy + dy
                # 搜索范围限制
                if nx < min_sx or nx > max_sx or ny < min_sy or ny > max_sy:
                    continue
                if is_blocked(nx, ny):
                    continue
                # 对角移动防穿角: 两个正交邻格必须可走
                if dx != 0 and dy != 0:
                    if is_blocked(cx + dx, cy) or is_blocked(cx, cy + dy):
                        continue

                nidx = qidx(nx, ny)
                # 基础移动成本 + 离障碍代价 (平方放大, 走中间)
                cell_cost = cost_table[nx][ny]
                move_cost = step_cost * (1.0 + cell_cost * cell_cost * cost_weight)
                # 转弯惩罚: 方向改变则额外加代价 (减少扭动)
                if cur_dir != (0, 0):
                    new_dir = (self._sign(dx), self._sign(dy))
                    if new_dir != cur_dir:
                        move_cost += turn_penalty * step_cost

                tentative = g_score[cur] + move_cost
                if tentative < g_score[nidx]:
                    g_score[nidx] = tentative
                    came_from[nidx] = cur
                    heapq.heappush(open_heap, (tentative + h(nx, ny), nidx))

        # 搜索范围穷尽仍未找到
        self.get_logger().error(
            f'A* 未找到路径: ({s_gx},{s_gy}) -> ({g_gx},{g_gy}), 已探索 {iterations} 格')
        return None

    # ============================================================
    # 路径简化: 去除锯齿/共线点, 保留真正拐点
    # ============================================================
    def simplify_path(self, points, dp_tolerance=None):
        """两阶段路径简化, 让样条不再扭动:
          1) 去除共线点: 三个连续点共线则删中间
          2) Douglas-Peucker: 距直线段偏差 < tolerance 的点删除
        简化后保留真正的转向点, 平滑出来不再扭.
        """
        if len(points) < 3:
            return points

        # 阶段1: 去除共线点 (三点共线则删中间)
        collinear_removed = [points[0]]
        for i in range(1, len(points) - 1):
            p0 = collinear_removed[-1]
            p1 = points[i]
            p2 = points[i + 1]
            # 向量叉积判断共线
            dx1, dy1 = p1[0] - p0[0], p1[1] - p0[1]
            dx2, dy2 = p2[0] - p1[0], p2[1] - p1[1]
            # |cross| = |dx1*dy2 - dy1*dx2|; 为 0 或极小则三点共线
            if abs(dx1 * dy2 - dy1 * dx2) < 1e-6:
                continue  # 共线, 跳过中间点
            collinear_removed.append(p1)
        collinear_removed.append(points[-1])

        # 阶段2: Douglas-Peucker (递归去噪)
        if dp_tolerance is None:
            dp_tolerance = self.spline_res * 2  # 默认与采样间距挂钩
        simplified = self._douglas_peucker(collinear_removed, dp_tolerance)

        # 保留起终点
        if simplified[0] != points[0]:
            simplified.insert(0, points[0])
        if simplified[-1] != points[-1]:
            simplified.append(points[-1])
        return simplified

    def _douglas_peucker(self, points, tolerance):
        """递归 Douglas-Peucker: 距离首尾连线 > tolerance 的点保留"""
        if len(points) < 3:
            return points[:]
        # 找距离首尾连线最远的点
        start, end = points[0], points[-1]
        max_dist = 0.0
        index = 0
        for i in range(1, len(points) - 1):
            d = self._perp_distance(points[i], start, end)
            if d > max_dist:
                max_dist = d
                index = i
        if max_dist > tolerance:
            # 保留最远点, 递归左右两段
            left = self._douglas_peucker(points[:index + 1], tolerance)
            right = self._douglas_peucker(points[index:], tolerance)
            return left[:-1] + right
        else:
            # 全部点都接近直线, 只保留首尾
            return [start, end]

    def _perp_distance(self, p, a, b):
        """点 p 到直线 ab 的垂直距离"""
        x0, y0 = p
        x1, y1 = a
        x2, y2 = b
        dx, dy = x2 - x1, y2 - y1
        if dx == 0 and dy == 0:
            return math.hypot(x0 - x1, y0 - y1)
        # |(b-a) x (a-p)| / |b-a|
        num = abs(dy * x0 - dx * y0 + x2 * y1 - y2 * x1)
        den = math.hypot(dx, dy)
        return num / den

    # ============================================================
    # Catmull-Rom 样条平滑 (经过所有控制点)
    # ============================================================
    def catmull_rom(self, points):
        """返回经过 points 的 Catmull-Rom 样条上的密集点"""
        if len(points) < 4:
            return points
        tension = self.tension
        result = []
        n = len(points)
        # 在两端虚拟控制点 (反射扩展)
        p_ext = [points[0]] + points + [points[-1]]
        for i in range(1, len(p_ext) - 2):
            p0 = p_ext[i - 1]
            p1 = p_ext[i]
            p2 = p_ext[i + 1]
            p3 = p_ext[i + 2]
            # 每段插值若干点
            steps = max(2, int(math.hypot(p2[0] - p1[0], p2[1] - p1[1]) / self.spline_res))
            for k in range(steps):
                t = k / float(steps)
                t2 = t * t
                t3 = t2 * t
                # Catmull-Rom 基函数
                x = 0.5 * (
                    (2 * p1[0]) +
                    (-p0[0] + p2[0]) * t +
                    (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2 +
                    (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3
                )
                y = 0.5 * (
                    (2 * p1[1]) +
                    (-p0[1] + p2[1]) * t +
                    (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2 +
                    (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3
                )
                result.append((x, y))
        result.append(points[-1])
        return result

    def resample_by_distance(self, points):
        """按固定间距重采样"""
        if len(points) < 2:
            return points
        out = [points[0]]
        acc = 0.0
        target = self.spline_res
        for i in range(1, len(points)):
            x0, y0 = out[-1]
            x1, y1 = points[i]
            d = math.hypot(x1 - x0, y1 - y0)
            while acc + d >= target:
                t = (target - acc) / d
                nx = x0 + (x1 - x0) * t
                ny = y0 + (y1 - y0) * t
                out.append((nx, ny))
                x0, y0 = nx, ny
                x1, y1 = points[i]
                d = math.hypot(x1 - x0, y1 - y0)
                acc = 0.0
            acc += d
        if out[-1] != points[-1]:
            out.append(points[-1])
        return out

    # ============================================================
    # 转 nav_msgs/Path (带 yaw)
    # ============================================================
    def to_path(self, points):
        path = Path()
        path.header.frame_id = self.global_frame
        for i, (x, y) in enumerate(points):
            # 计算 yaw: 当前点到下一点的朝向(最后一点用上一点方向)
            if i < len(points) - 1:
                nx, ny = points[i + 1]
            else:
                px, py = points[i - 1]
                nx, ny = x + (x - px), y + (y - py)
            yaw = math.atan2(ny - y, nx - x)
            pose = PoseStamped()
            pose.header.frame_id = self.global_frame
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation = yaw_to_quaternion(yaw)
            path.poses.append(pose)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
