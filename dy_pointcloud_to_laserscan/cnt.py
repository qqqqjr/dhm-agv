#!/usr/bin/env python3
"""诊断 ascamera 深度点云的坐标系朝向。
用法: 把相机对着一个明确的场景(前方有物体), 运行本脚本,
看哪些坐标轴方向有点, 从而确定前/左/右/上 各对应哪个轴。"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


class Cnt(Node):
    def __init__(self):
        super().__init__('cnt')
        self.sub = self.create_subscription(
            PointCloud2, '/ascamera/camera_publisher/depth0/points',
            self.cb, 10)
        self.count = 0

    def cb(self, msg):
        self.count += 1
        if self.count % 10 != 0:
            return
        # 各轴正/负方向的点数
        stats = {'x+': 0, 'x-': 0, 'y+': 0, 'y-': 0, 'z+': 0, 'z-': 0}
        total = 0
        for x, y, z in pc2.read_points(
                msg, field_names=('x', 'y', 'z'), skip_nans=True):
            total += 1
            stats['x+' if x > 0 else 'x-'] += 1
            stats['y+' if y > 0 else 'y-'] += 1
            stats['z+' if z > 0 else 'z-'] += 1
        print('总点数=%d' % total)
        print('  轴  正方向  负方向')
        for ax in ('x', 'y', 'z'):
            print('  %s   %-7d  %-7d' % (ax, stats[ax + '+'], stats[ax + '-']))
        # 判断: 相机前方(光轴)那轴的"+"应点最多
        print('解释: 相机正对物体时, 光轴方向(前方)那根轴的"+ "或"- "点数会明显多')


def main():
    rclpy.init()
    node = Cnt()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
