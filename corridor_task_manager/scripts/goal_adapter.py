#!/usr/bin/env python3
"""
goal_adapter.py  —— 任务点预处理（Phase B / 方形边缘处理）

职责（单一、自包含，不依赖 nav2_bringup，可独立测试）：
  给定原始任务目标点（可能落在某货架方块/窄道禁区内），判断它是否落在某个方块内：
    - 不在任何方块内  -> 开放区目标，原样返回，直接交给 nav2。
    - 在某方块内      -> 计算「窄道方向线 × 方块边界」交点，外移 approach_margin，
                        得到 nav2 入口点（方形边缘外），并附带 corridor 段参数。

核心不变量：先"点在多边形内"判定，命中才做几何处理；未命中一律直通。
这样即便货架表为空/目标在开放区，也绝不会影响现有 nav2 行为。

注意：本文件是纯几何 + YAML 查表，无任何 ROS 依赖（ROS 包装在文件末尾可选节点里，
且仅在作为节点运行才 import rclpy）。因此可 `python3 goal_adapter.py` 直接验证。

与 nav2_bringup 的关系（不改动它）：
  - 本模块产出的 nav2 入口点，由上层调度器调用 bt_navigator 的 NavigateToPose 时传入。
  - 同一份货架表的方块多边形，另由禁区生成脚本发布到 /keepout_points 喂 global_costmap。
  - nav2_bringup 运行时完全不知道 corridor 存在，只收到一个普通入口 pose。

包位置：本模块随 corridor_task_manager 包发布（不再放在 agv_nav）。
"""
from dataclasses import dataclass
from typing import Optional

import yaml


# --------------------------------------------------------------------------- #
# 数据结构
# --------------------------------------------------------------------------- #
@dataclass
class CorridorParams:
    """某个方块内目标对应的窄道段参数。"""
    block_id: str
    corridor_dir: tuple          # (dx, dy) 单位向量，map 系
    target_in_aisle: tuple       # (x, y) 原始任务目标（在窄道内）
    entrance_pose: dict          # {x, y, yaw} -dir 侧端点(外移)，候选入口之一
    exit_pose: dict              # {x, y, yaw} +dir 侧端点(外移)，候选入口之一
                                 #   ↑ 两端点均为候选 nav 目标；调度器按机器人位姿选较近者
    approach_margin: float
    slots: dict                  # uuid -> [x, y, yaw]，货位坐标(map系)


@dataclass
class AdaptResult:
    in_block: bool               # 目标是否落在某方块内
    nav_goal: tuple              # (x, y, yaw) 交给 NavigateToPose 的目标
    corridor_params: Optional[CorridorParams]


# --------------------------------------------------------------------------- #
# 纯几何工具
# --------------------------------------------------------------------------- #
def point_in_polygon(pt, poly):
    """射线法判断点是否在多边形内（poly: 顶点列表 [(x,y), ...]）。"""
    x, y = pt
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        # 边 (j,i) 与从点向右的水平射线相交？
        if ((yi > y) != (yj > y)) and \
           (x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def point_to_segment_dist(p, a, b):
    """点到线段最近距离。"""
    px, py = p
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    len2 = dx * dx + dy * dy
    if len2 < 1e-12:
        return ((px - ax) ** 2 + (py - ay) ** 2) ** 0.5
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len2))
    cx, cy = ax + t * dx, ay + t * dy
    return ((px - cx) ** 2 + (py - cy) ** 2) ** 0.5


def point_to_polygon_boundary_dist(pt, poly):
    """点到多边形边界(各边)的最小距离。"""
    n = len(poly)
    dmin = float('inf')
    for i in range(n):
        d = point_to_segment_dist(pt, poly[i], poly[(i + 1) % n])
        if d < dmin:
            dmin = d
    return dmin


def _ray_seg_intersection(P, d, A, B, eps=1e-9):
    """射线 R(t)=P + t*d 与线段 S(u)=A+u*(B-A) (u∈[0,1]) 求交。
    返回 t（沿射线参数）；无交或反向返回 None。"""
    dx, dy = d
    ex, ey = B[0] - A[0], B[1] - A[1]
    wx, wy = A[0] - P[0], A[1] - P[1]
    denom = ex * dy - dx * ey
    if abs(denom) < eps:
        return None  # 平行
    t = (-wx * ey + ex * wy) / denom
    u = (dx * wy - wx * dy) / denom
    if not (0.0 <= u <= 1.0):
        return None
    return t


def line_polygon_intersections(P, d, poly):
    """求过 P、方向 d 的直线与多边形边界的所有交点（沿射线两侧）。
    返回 (t_forward_min, t_backward_max)：
      t_forward_min  = 正向(d 方向)最近交点参数 (>0)
      t_backward_max = 反向(-d 方向)最近交点参数 (<0 的绝对值最大者)
    若某侧无交点返回 None。"""
    n = len(poly)
    t_fwd = None
    t_back = None
    for i in range(n):
        A = poly[i]
        B = poly[(i + 1) % n]
        t = _ray_seg_intersection(P, d, A, B)
        if t is None:
            continue
        if t > 1e-6:
            if t_fwd is None or t < t_fwd:
                t_fwd = t
        elif t < -1e-6:
            if t_back is None or t > t_back:   # 取绝对值最小（最靠近 P）的反向交点
                t_back = t
    return t_fwd, t_back


def polygon_centroid(poly):
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return (sum(xs) / len(xs), sum(ys) / len(ys))


def offset_outward(pt, poly, margin):
    """把点 pt 沿"远离多边形质心"方向外移 margin。"""
    cx, cy = polygon_centroid(poly)
    vx, vy = pt[0] - cx, pt[1] - cy
    norm = (vx * vx + vy * vy) ** 0.5
    if norm < 1e-9:
        return pt
    return (pt[0] + margin * vx / norm, pt[1] + margin * vy / norm)


# --------------------------------------------------------------------------- #
# 货架表加载
# --------------------------------------------------------------------------- #
def load_shelf_table(yaml_path):
    """加载货架表 yaml -> dict。
    结构见同包 config/shelf_table.yaml。"""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


# --------------------------------------------------------------------------- #
# 核心：adapt
# --------------------------------------------------------------------------- #
def adapt(target_xy, shelf_table):
    """目标任务点 (x, y) -> AdaptResult。
    - 落在某方块内(或距边界 < boundary_eps)：产出 corridor 参数，含两端点
      (entrance_pose=-dir 端, exit_pose=+dir 端，均外移)。nav_goal 仅为默认(-dir 端)，
      调度器应调用 choose_entrance(robot_xy, cp) 按机器人位姿选较近端作为真正入口。
    - 不在任何方块内：in_block=False，nav_goal=原始目标，corridor_params=None。
    """
    tx, ty = target_xy

    for block in shelf_table.get('blocks', []):
        poly = block['polygon']
        # 在方块内 或 距边界 < boundary_eps 都视为"需进窄道"（边界/顶点浮点兜底）
        boundary_eps = float(block.get('boundary_eps', 0.05))
        inside = point_in_polygon((tx, ty), poly) or \
                 (point_to_polygon_boundary_dist((tx, ty), poly) < boundary_eps)
        if not inside:
            continue  # 不在本方块 -> 继续查下一个（关键：未命中不做几何处理）

        # ---- 以下仅在"命中方块"时执行 ----
        d = block['corridor_dir']
        dn = (d[0] * d[0] + d[1] * d[1]) ** 0.5
        if dn < 1e-9:
            raise ValueError('block %s corridor_dir 为零向量' % block.get('id'))
        d = (d[0] / dn, d[1] / dn)            # 归一化为单位向量
        margin = float(block.get('approach_margin', 0.4))

        P = (tx, ty)
        t_fwd, t_back = line_polygon_intersections(P, d, poly)
        if t_fwd is None or t_back is None:
            # 目标虽在多边形内，但方向线异常（理论上不应发生）-> 退回开放区处理
            return AdaptResult(in_block=False, nav_goal=(tx, ty, 0.0),
                               corridor_params=None)

        # 过目标、沿走廊方向的两侧边界交点
        end_fwd = (P[0] + t_fwd * d[0],  P[1] + t_fwd * d[1])   # 前进端（出窄道侧）
        end_back = (P[0] + t_back * d[0], P[1] + t_back * d[1])  # 后退端（入口侧）

        # 入口 = 后退端外移（机器人从 -dir 侧接近，面向 +dir 进窄道）
        ent = offset_outward(end_back, poly, margin)
        # 出口端也外移，供出窄道 / 原路返回用
        ext = offset_outward(end_fwd, poly, margin)

        yaw_entry = __import__('math').atan2(d[1], d[0])   # 面向 +dir
        yaw_exit = yaw_entry

        cp = CorridorParams(
            block_id=block.get('id', '?'),
            corridor_dir=d,
            target_in_aisle=(tx, ty),
            entrance_pose={'x': ent[0], 'y': ent[1], 'yaw': yaw_entry},
            exit_pose={'x': ext[0], 'y': ext[1], 'yaw': yaw_exit},
            approach_margin=margin,
            slots=block.get('slots', {}),
        )
        return AdaptResult(in_block=True, nav_goal=(ent[0], ent[1], yaw_entry),
                           corridor_params=cp)

    # 遍历完所有方块都未命中 -> 开放区目标
    return AdaptResult(in_block=False, nav_goal=(tx, ty, 0.0), corridor_params=None)


def choose_entrance(robot_xy, corridor_params):
    """调度器用：按机器人当前位姿，从两端点中选较近者作为 nav 入口。
    corridor_params.entrance_pose / exit_pose 均为 {x,y,yaw} 外移端点。
    返回选中的端点 dict {x, y, yaw}。"""
    a = corridor_params.entrance_pose  # -dir 端
    b = corridor_params.exit_pose      # +dir 端
    da = ((robot_xy[0] - a['x']) ** 2 + (robot_xy[1] - a['y']) ** 2) ** 0.5
    db = ((robot_xy[0] - b['x']) ** 2 + (robot_xy[1] - b['y']) ** 2) ** 0.5
    return a if da <= db else b


# --------------------------------------------------------------------------- #
# 独立自测：先检查在不在方形区域，再处理
# --------------------------------------------------------------------------- #
def _demo():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    sample = os.path.join(here, '..', 'config', 'shelf_table.yaml')
    table = load_shelf_table(sample)

    print('=== 货架表方块数: %d ===' % len(table.get('blocks', [])))
    tests = [
        (3.0, 2.0, '窄道内目标(应命中A1)'),
        (3.0, 1.0, '货位 uuid_001(应命中A1)'),
        (1.0, 2.0, '开放区左侧(应直通)'),
        (5.0, 5.0, '开放区右上(应直通)'),
        (2.0, 0.0, '恰好在A1边界上(射线法边界, 视实现)'),
    ]
    for (x, y, desc) in tests:
        r = adapt((x, y), table)
        if r.in_block:
            cp = r.corridor_params
            print('[%s] 在方块 %s 内 -> nav入口=(%.2f,%.2f,yaw=%.2f) 出口=(%.2f,%.2f)'
                  % (desc, cp.block_id,
                     cp.entrance_pose['x'], cp.entrance_pose['y'], cp.entrance_pose['yaw'],
                     cp.exit_pose['x'], cp.exit_pose['y']))
        else:
            print('[%s] 不在任何方块内 -> nav目标直通=(%.2f,%.2f)' % (desc, x, y))


if __name__ == '__main__':
    _demo()


# --------------------------------------------------------------------------- #
# ROS 服务封装：见同目录 goal_adapter_node.py
#   用法：ros2 run corridor_task_manager goal_adapter_node.py
#   服务：/adapt_goal (AdaptGoal.srv) —— 输入原始目标，输出 nav 入口点 + 窄道参数
#   注意：本节点是"加法"，不修改 nav2_bringup 任何文件；nav2 只收到普通入口 pose。
# --------------------------------------------------------------------------- #
def main_node():
    # 延迟 import，保证纯几何逻辑（上面 adapt/_demo）可在无 ROS 环境下直接测。
    from goal_adapter_node import main
    main()
