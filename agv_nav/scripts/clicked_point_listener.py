#!/usr/bin/env python3
import os
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

class ClickedPointListener(Node):
    def __init__(self, file_name='2.yaml'):
        super().__init__('clicked_point_listener')

        self.subscription = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.clicked_point_callback,
            10)
        self.subscription  # prevent unused variable warning

        # 支持传入文件名, 默认 2.yaml
        if not file_name.endswith('.yaml'):
            file_name += '.yaml'
        self.yaml_path = os.path.join(
            '/home/ztl/agv_robot/src/agv_nav/path', file_name)
        self.get_logger().info(f'Listening to /clicked_point, will load/save yaml at: {self.yaml_path}')

    def clicked_point_callback(self, msg: PointStamped):
        self.get_logger().info(f'Received clicked point at ({msg.point.x:.6f}, {msg.point.y:.6f}, {msg.point.z:.6f})')

        points = []
        # ¶ÁÈ¡ÒÑÓÐyamlµãÁÐ±í
        if os.path.exists(self.yaml_path):
            try:
                with open(self.yaml_path, 'r') as f:
                    data = yaml.safe_load(f)
                if isinstance(data, list):
                    points = data
                else:
                    self.get_logger().warn('Yaml content is not a list, will overwrite with new list')
                    points = []
            except Exception as e:
                self.get_logger().error(f'Failed to load yaml file: {e}')
                points = []
        else:
            self.get_logger().info('Yaml file does not exist, will create new one.')

        # ¼ÆËãÐÂµãid
        new_id = 0
        if points:
            existing_ids = [p.get('id', -1) for p in points]
            new_id = max(existing_ids) + 1

        # Ä¬ÈÏorientation£¬Ê¹ÓÃÄã¸øµÄÊ¾ÀýÖµ£¨Äã¿ÉÒÔÐÞ¸Ä£©
        default_orientation = {
            'w': 0.9616608527833255,
            'x': 0.0,
            'y': 0.0,
            'z': 0.27424150711379786
        }

        new_point = {
            'id': new_id,
            'position': {
                'x': msg.point.x,
                'y': msg.point.y,
                'z': msg.point.z
            },
            'orientation': default_orientation
        }

        points.append(new_point)

        # Ð´»ØyamlÎÄ¼þ
        try:
            with open(self.yaml_path, 'w') as f:
                yaml.dump(points, f, sort_keys=False)
            self.get_logger().info(f'Appended point id {new_id} to yaml')
        except Exception as e:
            self.get_logger().error(f'Failed to write yaml file: {e}')

def main(args=None):
    rclpy.init(args=args)
    # 用法: clicked_point_listener [文件名], 默认 2.yaml
    import sys
    argv = sys.argv[1:]
    file_name = argv[0] if argv else '2.yaml'
    node = ClickedPointListener(file_name=file_name)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
