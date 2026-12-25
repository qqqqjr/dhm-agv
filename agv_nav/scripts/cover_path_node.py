#!/usr/bin/env python3
"""覆盖路径规划 ROS2 节点。

Service: /compute_cover_path (cover_path_interfaces/srv/ComputeCoverPath)
    请求: polygon[] + holes[] — 多边形顶点和孔
    响应: path (CoverPath)            — 覆盖路径

同时发布 topic 供 rviz 可视化:
    /cover_path           — 覆盖路径 (CoverPath)
    /cover_polygon_marker — 多边形边界 (Marker)

用法:
    ros2 run cover_path cover_path_node

调用示例:
    ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
      "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: []}"
"""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker

from cover_path_interfaces.srv import ComputeCoverPath
from cover_path_interfaces.msg import CoverPath, CoverWaypoint
from cover_path.coverage_planner import CoveragePlanner


class CoverPathNode(Node):
    def __init__(self):
        super().__init__('cover_path_node')

        # 参数 — 默认值必须和 cover_params.yaml 同步
        # sweep_width: 刷盘覆盖宽度(米) = 弓形扫描线间距; 越大覆盖行越少但会漏扫, 越小越密
        self.declare_parameter('sweep_width', 0.5)
        # wall_margin: 靠墙收缩余量(米), 垂直扫描线方向的边向地块内收缩; 越大弓形离墙越远
        self.declare_parameter('wall_margin', 0.35)
        # scan_end_margin: 扫描线两端额外收缩(米), 给 U 形回转+前置设备留空间; 越大越不容易卡在端点
        self.declare_parameter('scan_end_margin', 0.5)
        # turn_radius: 最小转弯半径(米), 行间弧线连接时半径不小于此值
        self.declare_parameter('turn_radius', 0.3)
        # sweep_angle: 扫描方向(度), -1=自动选择最优方向(生成线数最少)
        self.declare_parameter('sweep_angle', -1.0)
        # arc_resolution_deg: 弧线采样间隔(度), 越小弧线越平滑(点数越多)
        self.declare_parameter('arc_resolution_deg', 5.0)
        # big_hole_threshold: 大孔阈值(米), 障碍物沿扫描垂直方向宽度超过此值→分块处理
        #   小孔直接同线绕行, 大孔导致自然分块, 避免跨大孔扫描
        self.declare_parameter('big_hole_threshold', 2.0)
        # block_shrink_ratio: 分块后子块内收比例(相对 sweep_width), 消除相邻块边界重叠扫描线
        self.declare_parameter('block_shrink_ratio', 0.1)
        # smooth_path: 是否启用移动平均平滑(锐角→圆滑弧线); true 能让跟踪更顺
        self.declare_parameter('smooth_path', True)
        # smooth_iterations: 平滑迭代次数, 越大越圆(5-8 合适), 太大半圆弧也会被拉平
        self.declare_parameter('smooth_iterations', 5)
        # output_frame: 轨迹坐标系; odom=里程计系(无AMCL), map=地图系(有AMCL定位)
        self.declare_parameter('output_frame', 'map')

        # ---- 延边模式 (先沿墙走一圈, 再接弓形覆盖中间) ----
        # edge_mode: true=开启延边, false=直接弓形覆盖(与旧版一致)
        self.declare_parameter('edge_mode', True)
        # edge_offset: 延边路径离墙距离(米), 即多边形内缩量
        #   建议值 = 机器人半径 + 安全余量(0.03~0.05m)
        #   例: 机器人半径 0.15m → 设 0.18~0.20; 半径 0.2m → 设 0.23~0.25
        #   太大→扫不到墙边; 太小(<机器人半径)→机器人在转弯处可能撞墙/触发雷达急停
        self.declare_parameter('edge_offset', 0.48)
        # edge_corner_radius: 延边拐角圆角大小(米), 用三次贝塞尔把尖角/直角圆滑过渡
        #   0=不圆化(保留直角); >0=每个拐角用贝塞尔圆角, 行走更顺
        #   值=角点处"切角长度"(≈圆角半径), 建议 0.3~0.5; 太大在短边处会受限
        self.declare_parameter('edge_corner_radius', 0.6)

        self.output_frame = self.get_parameter('output_frame').value

        self.planner = CoveragePlanner(
            sweep_width=self.get_parameter('sweep_width').value,
            wall_margin=self.get_parameter('wall_margin').value,
            turn_radius=self.get_parameter('turn_radius').value,
            sweep_angle=self.get_parameter('sweep_angle').value,
            arc_resolution_deg=self.get_parameter('arc_resolution_deg').value,
            big_hole_threshold=self.get_parameter('big_hole_threshold').value,
            block_shrink_ratio=self.get_parameter('block_shrink_ratio').value,
            smooth_path=self.get_parameter('smooth_path').value,
            smooth_iterations=self.get_parameter('smooth_iterations').value,
            edge_mode=self.get_parameter('edge_mode').value,
            edge_offset=self.get_parameter('edge_offset').value,
            edge_corner_radius=self.get_parameter('edge_corner_radius').value,
        )
        self.planner.scan_end_margin = self.get_parameter('scan_end_margin').value

        # Service
        self.srv = self.create_service(
            ComputeCoverPath,
            '/compute_cover_path',
            self.service_callback,
        )

        # 输出给 nav2 的标准 Path topic
        self.path_pub = self.create_publisher(Path, '/cover_path', 10)
        # 多边形边界 + 分块可视化
        self.marker_pub = self.create_publisher(
            Marker, '/cover_polygon_marker', 10
        )
        self.block_marker_pub = self.create_publisher(
            Marker, '/cover_block_marker', 10
        )

        self.get_logger().info(
            'CoverPathNode ready. Service: /compute_cover_path\n'
            '  type: cover_path_interfaces/srv/ComputeCoverPath'
        )

    def service_callback(
        self, request: ComputeCoverPath.Request,
        response: ComputeCoverPath.Response,
    ) -> ComputeCoverPath.Response:
        """服务回调：接收多边形顶点和孔，返回覆盖路径。"""
        points = [(p.x, p.y) for p in request.polygon]
        holes = [[(hp.x, hp.y) for hp in hole.points] for hole in request.holes]

        if len(points) < 3:
            self.get_logger().warn(f'Need >= 3 points, got {len(points)}')
            response.path = CoverPath()
            response.path.header.frame_id = self.output_frame
            return response

        self.get_logger().info(
            f'Planning coverage: {len(points)} outer vertices, '
            f'{len(holes)} holes...'
        )

        try:
            trajectory = self.planner.plan(points, holes if holes else None)
        except Exception as e:
            self.get_logger().error(f'Planning failed: {e}')
            response.path = CoverPath()
            response.path.header.frame_id = self.output_frame
            return response

        # Service 响应: CoverPath (自有类型)
        response.path = self._build_cover_path(trajectory)

        # Topic 发布: nav_msgs/Path (给 nav2 用)
        self.path_pub.publish(self._build_nav_path(trajectory))

        # 可视化: 多边形边界 + 分块
        self._publish_polygon_marker(points)
        self._publish_block_markers(points, holes)

        self.get_logger().info(
            f'Coverage path generated: {len(trajectory)} waypoints'
        )

        return response

    def _build_cover_path(self, trajectory) -> CoverPath:
        """转为自有 CoverPath 类型（Service 响应用）。"""
        path = CoverPath()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.output_frame
        for x, y, yaw in trajectory:
            wp = CoverWaypoint()
            wp.x = float(x)
            wp.y = float(y)
            wp.yaw = float(yaw)
            path.waypoints.append(wp)
        return path

    def _build_nav_path(self, trajectory) -> Path:
        """转为 nav_msgs/Path（Topic 发布，给 nav2 用）。"""
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.output_frame
        for x, y, yaw in trajectory:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)
        return path

    def _publish_block_markers(self, polygon_points, holes):
        """为每个块发布不同颜色的凸包多边形 marker。"""
        block_polys = self.planner.debug_blocks(polygon_points, holes)

        # 先清掉之前的 marker
        clear = Marker()
        clear.action = Marker.DELETEALL
        clear.ns = 'cover_blocks'
        self.block_marker_pub.publish(clear)

        colors = [
            (1.0, 0.0, 0.0),   # 红
            (0.0, 0.0, 1.0),   # 蓝
            (0.0, 1.0, 0.0),   # 绿
            (1.0, 1.0, 0.0),   # 黄
            (1.0, 0.0, 1.0),   # 紫
            (0.0, 1.0, 1.0),   # 青
        ]

        for bi, poly in enumerate(block_polys):
            r, g, b = colors[bi % len(colors)]
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = self.output_frame
            marker.ns = 'cover_blocks'
            marker.id = bi
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.05
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = 0.8

            if poly.geom_type == 'Polygon':
                pts = list(poly.exterior.coords)
            else:
                # 直接是点集，取 coords
                pts = list(poly.coords)

            for x, y in pts:
                pt = Point()
                pt.x = float(x)
                pt.y = float(y)
                marker.points.append(pt)

            self.block_marker_pub.publish(marker)

        self.get_logger().info(f'Blocks: {len(block_polys)}')

    def _publish_polygon_marker(self, points):
        """发布多边形线框。"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = self.output_frame
        marker.ns = 'cover_polygon'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05
        marker.color.g = 1.0
        marker.color.a = 1.0

        for x, y in points:
            pt = Point()
            pt.x = float(x)
            pt.y = float(y)
            marker.points.append(pt)

        # 闭合
        pt = Point()
        pt.x = float(points[0][0])
        pt.y = float(points[0][1])
        marker.points.append(pt)

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = CoverPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
