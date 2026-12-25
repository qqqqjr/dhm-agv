#!/usr/bin/env python3
"""路径平滑算法模块 (纯计算, 不依赖 ROS, 可单独测试).

从 nav2_planner_client.py 中拆出, 算法逻辑保持原样未改动.
输入输出均为 [(x, y), ...] 平面点列, 不涉及任何 ROS 消息类型,
因此可以直接拿一条固定路径做单元测试 / 离线对比.

用法:
    from path_smoother import PathSmoother
    sm = PathSmoother(mode='spline', spline_res=0.04)
    pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    smooth_pts = sm.smooth(pts)
    yaws = compute_yaws(smooth_pts)
     模式: spline(Catmull-Rom, 默认) / linear(纯线性加密) / hybrid(样条->加密->稀疏->样条) / bezier(简化->贝塞尔) / rawbezier(原始路径->贝塞尔) /
      theta(Theta*式直线拟合) / thetab(样条圆滑+Theta*直线拟合) / thetac(Theta直线拟合+硬转角圆弧优化)
"""

import math

# 支持的平滑模式
MODES = ('spline', 'linear', 'hybrid', 'bezier', 'rawbezier',
         'theta', 'thetab', 'thetac')


def compute_yaws(points):
    """由点列计算每点的朝向 yaw: 指向下一个点; 最后一点沿用上一段方向."""
    n = len(points)
    yaws = [0.0] * n
    if n < 2:
        return yaws
    for i in range(n - 1):
        x, y = points[i]
        nx, ny = points[i + 1]
        yaws[i] = math.atan2(ny - y, nx - x)
    yaws[n - 1] = yaws[n - 2]
    return yaws


class PathSmoother:
    """路径平滑器: 简化 -> (样条 / 贝塞尔 / Theta* 直线拟合 / 倒角) -> 等距重采样."""

    def __init__(self, mode='spline', spline_res=0.04, tension=0.3, log=None):
        self.mode = mode
        self.spline_res = spline_res   # 平滑采样间距(m)
        self.tension = tension         # Catmull-Rom 张力
        self._log = log or (lambda *a, **k: None)

    # ---------- 主入口 ----------
    def smooth(self, points):
        """对点列做平滑, 返回 [(x, y), ...]"""
        if not points:
            return points
        pts = [(float(p[0]), float(p[1])) for p in points]
        mode = self.mode
        self._log(f'平滑模式开始处理: {mode}')

        # 第一层: 各模式自行决定是否先简化
        if mode == 'thetab':
            # 先 spline 圆滑, 再 theta 直线拟合:
            # 1) catmull_rom 先把原始密集路径圆滑成平滑曲线
            # 2) theta_straight 再把平滑曲线拟合直线段(锯齿变直), 保留圆滑过渡
            pts = self.catmull_rom(pts)
            pts = self.theta_straight(pts, max_offset=0.15, min_seg=1.0,
                                      curve_thresh=30.0, protect=2, curve_arc=0.5)
            pts = self.resample_by_distance(pts)
        elif mode == 'theta':
            pts = self.theta_straight(pts, max_offset=0.15, min_seg=1.0,
                                      curve_thresh=30.0, protect=2, curve_arc=0.5)
            pts = self.resample_by_distance(pts)
        elif mode == 'thetac':
            pts = self.theta_straight(pts, max_offset=0.15, min_seg=1.0,
                                      curve_thresh=30.0, protect=2, curve_arc=0.5)
            pts = self._fillet_sharp_corners_only(pts, sharp_angle=30.0, radius=0.3)
            pts = self.resample_by_distance(pts)
        elif mode == 'rawbezier':
            # 原始路径单独贝塞尔: 不简化, 直接用原始路径点做贝塞尔平滑 (保留全部点)
            pts = self.bezier_smooth_raw(pts)
            pts = self.resample_by_distance(pts)
        else:
            # 其余模式都先简化: 去锯齿/共线点, 保留拐点
            pts = self.simplify_path(pts)

        # 第二层: 各模式的成型处理
        if mode == 'spline':
            pts = self.catmull_rom(pts)
            pts = self.resample_by_distance(pts)
        elif mode == 'hybrid':
            pts = self.catmull_rom(pts)      # 1. 第一次样条, 初步平滑
            pts = self.densify(pts)          # 2. 线性加密, 点变密
            pts = self.simplify_path(pts)    # 3. 再稀疏, 抽关键拐点
            pts = self.catmull_rom(pts)      # 4. 第二次样条, 在稀疏关键点上真正画弧
            pts = self.resample_by_distance(pts)
        elif mode == 'bezier':
            pts = self.bezier_smooth(pts)
            pts = self.resample_by_distance(pts)
        elif mode not in ('rawbezier', 'theta', 'thetab', 'thetac'):
            # linear, 以及未识别的模式: 纯线性加密, 绝对直, 不外凸
            pts = self.densify(pts)
            pts = self.resample_by_distance(pts)

        return pts

    # ---------- Theta* 式任意角度直线拟合 ----------
    def theta_straight(self, points, max_offset=0.15, min_seg=0.1,
                       curve_thresh=20.0, protect=3, curve_arc=1.0):
        """Theta*式任意角度直线拟合: 把 Nav2 网格锯齿拟合成任意方向的直线段, 带弯道保护.
        算法:
          1) 用"累计角度变化"识别弯道核心点: 取当前点前后各 curve_arc 米范围,
             若该范围内路径方向的总变化 > curve_thresh, 判定为弯道
             (这样入弯/出弯过渡段即使单点折角小, 累计变化大也能被识别)
          2) 把弯道核心点及其前后各 protect 个点标记为"受保护" (弯道整段入弯/出弯不拉直)
          3) 从起点尝试直线跳到尽可能远的点; 若中间所有点都在直线附近(max_offset) 且
             不跨越任何受保护点, 则直连并跳过中间点
        - max_offset: 中间点允许偏离直线的最大垂直距离(m). 越大拟合越狠, 但也越可能穿越障碍
        - min_seg: 直线段最小长度(m), 过短不拟合
        - curve_thresh: 弯道判定累计角度变化(度), 窗口内方向总变化超过此值视为弯道
        - protect: 弯道核心点前后各保护的点的个数(入弯/出弯一段不被拉直)
        - curve_arc: 累计角度检测窗口的弧长(m), 越大越能识别平缓大弯
        """
        if len(points) < 3:
            return points
        n = len(points)

        # 预计算每点的累计弧长
        s = [0.0] * n
        for i in range(1, n):
            dx = points[i][0] - points[i - 1][0]
            dy = points[i][1] - points[i - 1][1]
            s[i] = s[i - 1] + math.hypot(dx, dy)

        # 1. 用窗口内累计角度变化识别弯道核心点
        protected = [False] * n
        curve_thresh_rad = curve_thresh * math.pi / 180.0
        for k in range(1, n - 1):
            # 找窗口 [k-left, k+right] 使得弧长覆盖前后各 curve_arc
            left = k
            while left > 0 and (s[k] - s[left]) < curve_arc:
                left -= 1
            right = k
            while right < n - 1 and (s[right] - s[k]) < curve_arc:
                right += 1
            if right <= left:
                continue
            va = (points[left][0] - points[left - 1 if left > 0 else left][0],
                  points[left][1] - points[left - 1 if left > 0 else left][1])
            vb = (points[right + 1 if right < n - 1 else right][0] - points[right][0],
                  points[right + 1 if right < n - 1 else right][1] - points[right][1])
            da = math.hypot(*va)
            db = math.hypot(*vb)
            if da < 1e-6 or db < 1e-6 or (left == 0) or (right == n - 1):
                continue
            cos_a = (va[0] * vb[0] + va[1] * vb[1]) / (da * db)
            cos_a = max(-1.0, min(1.0, cos_a))
            # 累计方向变化 (夹角的绝对值)
            if math.acos(cos_a) >= curve_thresh_rad:
                for m in range(max(0, k - protect), min(n - 1, k + protect + 1)):
                    protected[m] = True

        # 2. 直线拟合 (不跨越受保护点)
        result = [points[0]]
        i = 0
        while i < n - 1:
            anchor = points[i]
            best_j = i + 1
            j = n - 1
            while j > i + 1:
                end = points[j]
                seg_len = math.hypot(end[0] - anchor[0], end[1] - anchor[1])
                if seg_len < min_seg:
                    j -= 1
                    continue
                ok = True
                for k in range(i + 1, j):
                    if protected[k]:
                        ok = False
                        break
                if ok:
                    for k in range(i + 1, j):
                        if self._perp_distance(points[k], anchor, end) > max_offset:
                            ok = False
                            break
                if ok:
                    best_j = j
                    break
                j -= 1
            result.append(points[best_j])
            i = best_j
        return result

    # ---------- 路径简化 ----------
    def simplify_path(self, points, dp_tolerance=None):
        if len(points) < 3:
            return points
        # 去共线
        removed = [points[0]]
        for i in range(1, len(points) - 1):
            p0 = removed[-1]
            p1 = points[i]
            p2 = points[i + 1]
            dx1, dy1 = p1[0] - p0[0], p1[1] - p0[1]
            dx2, dy2 = p2[0] - p1[0], p2[1] - p1[1]
            if abs(dx1 * dy2 - dy1 * dx2) < 1e-6:
                continue
            removed.append(p1)
        removed.append(points[-1])

        if dp_tolerance is None:
            dp_tolerance = 0.14
        simplified = self._douglas_peucker(removed, dp_tolerance)
        if simplified[0] != points[0]:
            simplified.insert(0, points[0])
        if simplified[-1] != points[-1]:
            simplified.append(points[-1])
        return simplified

    def _douglas_peucker(self, points, tolerance):
        if len(points) < 3:
            return points[:]
        start, end = points[0], points[-1]
        max_dist, index = 0.0, 0
        for i in range(1, len(points) - 1):
            d = self._perp_distance(points[i], start, end)
            if d > max_dist:
                max_dist, index = d, i
        if max_dist > tolerance:
            left = self._douglas_peucker(points[:index + 1], tolerance)
            right = self._douglas_peucker(points[index:], tolerance)
            return left[:-1] + right
        return [start, end]

    def _perp_distance(self, p, a, b):
        x0, y0 = p
        x1, y1 = a
        x2, y2 = b
        dx, dy = x2 - x1, y2 - y1
        if dx == 0 and dy == 0:
            return math.hypot(x0 - x1, y0 - y1)
        num = abs(dy * x0 - dx * y0 + x2 * y1 - y2 * x1)
        den = math.hypot(dx, dy)
        return num / den

    # ---------- Catmull-Rom 样条 ----------
    def _insert_midpoints_for_corners(self, points, angle_thresh_deg=30.0):
        """对相邻拐点之间折角 > angle_thresh_deg 的位置, 插入中点 (圆滑拐角用)."""
        if len(points) < 3:
            return points
        thresh = angle_thresh_deg * math.pi / 180.0
        out = [points[0]]
        for i in range(1, len(points)):
            prev = out[-1]
            curr = points[i]
            v1 = (curr[0] - prev[0], curr[1] - prev[1])
            d = math.hypot(*v1)
            if d < 1e-6:
                out.append(curr)
                continue
            if i > 0 and i < len(points) - 1:
                nxt = points[i + 1] if i + 1 < len(points) else curr
                v2 = (nxt[0] - curr[0], nxt[1] - curr[1])
                d2 = math.hypot(*v2)
                if d2 < 1e-6:
                    out.append(curr)
                    continue
                cos_a = (v1[0] * v2[0] + v1[1] * v2[1]) / (d * d2)
                cos_a = max(-1.0, min(1.0, cos_a))
                if math.acos(cos_a) >= thresh:
                    out.append(((prev[0] + curr[0]) / 2.0, (prev[1] + curr[1]) / 2.0))
            out.append(curr)
        return out

    def catmull_rom(self, points):
        """Centripetal Catmull-Rom 样条 (α=0.5), 消除尖角处过冲外凸:
        - 参数 t 按相邻距离的根号加权, 距离差异不会让 t 跳过
        - 尖角/折点处不再外凸越过原路径
        - 端点处不添加反射虚拟点, 起终点直接保留
        - 起终点附近用线性插值, 不做样条 (避免端点过冲)
        """
        if len(points) < 3:
            return points
        result = []
        n = len(points)
        result.append(points[0])

        if n == 3:
            self._linear_interp(points[0], points[1], result)
            result.append(points[-1])
            return result

        self._linear_interp(points[0], points[1], result)

        tk = [0.0] * n
        for i in range(1, n):
            d = math.hypot(points[i][0] - points[i - 1][0],
                           points[i][1] - points[i - 1][1])
            tk[i] = tk[i - 1] + math.sqrt(d) if d > 1e-9 else tk[i - 1] + 1e-3

        def lerp(a, b, ta, tb, t):
            if abs(tb - ta) < 1e-9:
                return a
            w = (t - ta) / (tb - ta)
            return (a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w)

        for i in range(1, n - 2):
            p0, p1, p2, p3 = points[i - 1], points[i], points[i + 1], points[i + 2]
            t0, t1, t2, t3 = tk[i - 1], tk[i], tk[i + 1], tk[i + 2]
            seg_len = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            steps = max(2, int(seg_len / self.spline_res))
            for k in range(steps):
                t = t1 + (t2 - t1) * (k / float(steps))
                A1 = lerp(p0, p1, t0, t1, t)
                A2 = lerp(p1, p2, t1, t2, t)
                A3 = lerp(p2, p3, t2, t3, t)
                B1 = lerp(A1, A2, t0, t2, t)
                B2 = lerp(A2, A3, t1, t3, t)
                result.append(lerp(B1, B2, t1, t2, t))

        self._linear_interp(points[-2], points[-1], result)
        result.append(points[-1])
        return result

    def _linear_interp(self, p0, p1, result):
        """按 spline_res 间距线性插值 (避免端点 Catmull-Rom 过冲)"""
        d = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if d < 1e-6:
            return
        steps = max(1, int(d / self.spline_res))
        for k in range(1, steps):
            t = k / float(steps)
            result.append((p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t))

    def _fillet_sharp_corners_only(self, points, sharp_angle=30.0, radius=0.3):
        """只对硬转角(折角 > sharp_angle 度)做圆弧优化, 其他拐点保留原样."""
        if len(points) < 3:
            return points
        sharp_rad = sharp_angle * math.pi / 180.0
        n = len(points)
        result = []
        for i in range(n):
            p = points[i]
            if i == 0 or i == n - 1:
                result.append(p)
                continue
            p0, p1, p2 = points[i - 1], points[i], points[i + 1]
            u1 = (p1[0] - p0[0], p1[1] - p0[1])
            u2 = (p2[0] - p1[0], p2[1] - p1[1])
            d1 = math.hypot(*u1)
            d2 = math.hypot(*u2)
            if d1 < 1e-6 or d2 < 1e-6:
                result.append(p)
                continue
            cos_a = (u1[0] * u2[0] + u1[1] * u2[1]) / (d1 * d2)
            cos_a = max(-1.0, min(1.0, cos_a))
            if math.acos(cos_a) <= sharp_rad:
                result.append(p)
                continue
            r = min(radius, d1 / 2.0, d2 / 2.0)
            t1 = (p1[0] - u1[0] / d1 * r, p1[1] - u1[1] / d1 * r)
            t2 = (p1[0] + u2[0] / d2 * r, p1[1] + u2[1] / d2 * r)
            mx = (t1[0] + t2[0]) / 2.0
            my = (t1[1] + t2[1]) / 2.0
            chord = math.hypot(t2[0] - t1[0], t2[1] - t1[1])
            if chord < 1e-6:
                result.append(p)
                continue
            h = math.sqrt(max(0.0, r * r - (chord / 2.0) ** 2))
            ux = (t2[0] - t1[0]) / chord
            uy = (t2[1] - t1[1]) / chord
            nx, ny = -uy, ux
            c1 = (mx + nx * h, my + ny * h)
            c2 = (mx - nx * h, my - ny * h)
            d_c1 = (c1[0] - p1[0]) ** 2 + (c1[1] - p1[1]) ** 2
            d_c2 = (c2[0] - p1[0]) ** 2 + (c2[1] - p1[1]) ** 2
            cx, cy = (c1 if d_c1 > d_c2 else c2)
            if result:
                result[-1] = t1
            else:
                result.append(t1)
            a1 = math.atan2(t1[1] - cy, t1[0] - cx)
            a2 = math.atan2(t2[1] - cy, t2[0] - cx)
            diff = a2 - a1
            while diff > math.pi:
                diff -= 2 * math.pi
            while diff < -math.pi:
                diff += 2 * math.pi
            steps = max(4, int(abs(diff) * r / self.spline_res))
            for k in range(1, steps):
                a = a1 + diff * k / steps
                result.append((cx + r * math.cos(a), cy + r * math.sin(a)))
            result.append(t2)
        return result

    def fillet_corners(self, points, radius=None):
        """拐角圆弧过渡: 在每个拐点处切一个内切圆弧."""
        if len(points) < 3:
            return points
        if radius is None:
            radius = 0.3

        result = [points[0]]
        for i in range(1, len(points) - 1):
            p0 = result[-1]
            p1 = points[i]
            p2 = points[i + 1]
            v1 = (p1[0] - p0[0], p1[1] - p0[1])
            v2 = (p2[0] - p1[0], p2[1] - p1[1])
            d1 = math.hypot(*v1)
            d2 = math.hypot(*v2)
            if d1 < 1e-6 or d2 < 1e-6:
                result.append(p1)
                continue
            u1 = (v1[0] / d1, v1[1] / d1)
            u2 = (v2[0] / d2, v2[1] / d2)

            r = min(radius, d1 / 2.0, d2 / 2.0)
            t1 = (p1[0] - u1[0] * r, p1[1] - u1[1] * r)
            t2 = (p1[0] + u2[0] * r, p1[1] + u2[1] * r)

            dot = u1[0] * u2[0] + u1[1] * u2[1]
            dot = max(-1.0, min(1.0, dot))
            half_angle = math.acos(dot) / 2.0
            if half_angle < 1e-4:
                result.append(p1)
                continue
            mx = (t1[0] + t2[0]) / 2.0
            my = (t1[1] + t2[1]) / 2.0
            chord = math.hypot(t2[0] - t1[0], t2[1] - t1[1])
            if chord < 1e-6:
                result.append(p1)
                continue
            h = math.sqrt(max(0.0, r * r - (chord / 2.0) ** 2))
            ux = (t2[0] - t1[0]) / chord
            uy = (t2[1] - t1[1]) / chord
            nx, ny = -uy, ux
            c1 = (mx + nx * h, my + ny * h)
            c2 = (mx - nx * h, my - ny * h)
            d_c1 = (c1[0] - p1[0]) ** 2 + (c1[1] - p1[1]) ** 2
            d_c2 = (c2[0] - p1[0]) ** 2 + (c2[1] - p1[1]) ** 2
            center = c1 if d_c1 > d_c2 else c2

            a1 = math.atan2(t1[1] - center[1], t1[0] - center[0])
            a2 = math.atan2(t2[1] - center[1], t2[0] - center[0])
            delta = a2 - a1
            while delta > math.pi:
                delta -= 2 * math.pi
            while delta < -math.pi:
                delta += 2 * math.pi

            arc_steps = max(4, int(abs(delta) / 0.15))
            for k in range(1, arc_steps):
                ang = a1 + delta * (k / float(arc_steps))
                result.append((center[0] + r * math.cos(ang), center[1] + r * math.sin(ang)))
            result.append(t2)

        result.append(points[-1])
        return result

    def bezier_smooth(self, points):
        """分段三次贝塞尔平滑 (在稀疏拐点之间画弧, 段间连续)."""
        n = len(points)
        if n < 2:
            return points
        if n == 2:
            return self.densify(points)

        tangents = []
        for i in range(n):
            if i == 0:
                t = (points[1][0] - points[0][0], points[1][1] - points[0][1])
            elif i == n - 1:
                t = (points[n - 1][0] - points[n - 2][0],
                     points[n - 1][1] - points[n - 2][1])
            else:
                t = ((points[i + 1][0] - points[i - 1][0]) / 2.0,
                     (points[i + 1][1] - points[i - 1][1]) / 2.0)
            tangents.append(t)

        result = [points[0]]
        for i in range(n - 1):
            p0 = points[i]
            p1 = points[i + 1]
            t0 = tangents[i]
            t1 = tangents[i + 1]
            c1 = (p0[0] + t0[0] / 3.0, p0[1] + t0[1] / 3.0)
            c2 = (p1[0] - t1[0] / 3.0, p1[1] - t1[1] / 3.0)
            seg_len = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            seg_steps = max(4, int(seg_len / self.spline_res))
            for j in range(1, seg_steps):
                t = j / float(seg_steps)
                mt = 1.0 - t
                x = (mt ** 3) * p0[0] + 3 * (mt ** 2) * t * c1[0] + \
                    3 * mt * (t ** 2) * c2[0] + (t ** 3) * p1[0]
                y = (mt ** 3) * p0[1] + 3 * (mt ** 2) * t * c1[1] + \
                    3 * mt * (t ** 2) * c2[1] + (t ** 3) * p1[1]
                result.append((x, y))
            result.append(p1)
        return result

    def prune_by_angle(self, points, angle_thresh_deg=8.0):
        """按角度阈值抽稀: 三个连续点的折角 < angle_thresh_deg 就删除中间点."""
        if len(points) < 3:
            return points
        thresh = angle_thresh_deg * math.pi / 180.0
        result = [points[0]]
        for i in range(1, len(points) - 1):
            p0 = result[-1]
            p1 = points[i]
            p2 = points[i + 1]
            v1 = (p1[0] - p0[0], p1[1] - p0[1])
            v2 = (p2[0] - p1[0], p2[1] - p1[1])
            d1 = math.hypot(*v1)
            d2 = math.hypot(*v2)
            if d1 < 1e-6 or d2 < 1e-6:
                result.append(p1)
                continue
            cos_a = (v1[0] * v2[0] + v1[1] * v2[1]) / (d1 * d2)
            cos_a = max(-1.0, min(1.0, cos_a))
            if math.acos(cos_a) >= thresh:
                result.append(p1)
        result.append(points[-1])
        return result

    def bezier_smooth_raw(self, points, window=2):
        """针对密集原始路径点的贝塞尔平滑 (保留全部点, 不抽稀)."""
        n = len(points)
        if n < 3:
            return points

        s = [0.0] * n
        for i in range(1, n):
            dx = points[i][0] - points[i - 1][0]
            dy = points[i][1] - points[i - 1][1]
            s[i] = s[i - 1] + math.hypot(dx, dy)

        def get_tangent(i):
            i0 = max(0, i - window)
            i1 = min(n - 1, i + window)
            dx = points[i1][0] - points[i0][0]
            dy = points[i1][1] - points[i0][1]
            d = math.hypot(dx, dy)
            if d < 1e-9:
                return (0.0, 0.0)
            return (dx / d, dy / d)

        result = [points[0]]
        for i in range(n - 1):
            p0 = points[i]
            p1 = points[i + 1]
            t0 = get_tangent(i)
            t1 = get_tangent(i + 1)
            seg_len = s[i + 1] - s[i]
            if seg_len < 1e-9:
                result.append(p1)
                continue
            arm = seg_len / 3.0
            c1 = (p0[0] + t0[0] * arm, p0[1] + t0[1] * arm)
            c2 = (p1[0] - t1[0] * arm, p1[1] - t1[1] * arm)
            seg_steps = max(4, int(seg_len / self.spline_res))
            for j in range(1, seg_steps):
                t = j / float(seg_steps)
                mt = 1.0 - t
                x = (mt ** 3) * p0[0] + 3 * (mt ** 2) * t * c1[0] + \
                    3 * mt * (t ** 2) * c2[0] + (t ** 3) * p1[0]
                y = (mt ** 3) * p0[1] + 3 * (mt ** 2) * t * c1[1] + \
                    3 * mt * (t ** 2) * c2[1] + (t ** 3) * p1[1]
                result.append((x, y))
            result.append(p1)
        return result

    def densify(self, points, target_spacing=None):
        """在简化后的控制点之间做线性插值(无样条, 不会外凸)."""
        if len(points) < 2:
            return points
        if target_spacing is None:
            target_spacing = self.spline_res
        out = [points[0]]
        for i in range(1, len(points)):
            x0, y0 = out[-1]
            x1, y1 = points[i]
            d = math.hypot(x1 - x0, y1 - y0)
            if d < 1e-6:
                continue
            steps = max(1, int(d / target_spacing))
            for k in range(1, steps):
                t = k / float(steps)
                out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            out.append(points[i])
        return out

    # ---------- 等距重采样 ----------
    def resample_by_distance(self, points):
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
