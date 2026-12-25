#!/usr/bin/env python3
"""单点导航：Nav2 到点后原地转 180°，后退 0.1m，发布 achieve_onepoint。"""

import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose


def yaw_from_quaternion(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OnePointNode(Node):
    STATE_NAV = 'navigate'
    STATE_ROTATE = 'rotate'
    STATE_BACKUP = 'backup'
    STATE_DONE = 'done'

    def __init__(self, target_x: float, target_y: float, target_yaw_deg: float):
        super().__init__('onepoint')

        self.target_x = target_x
        self.target_y = target_y
        self.target_yaw_deg = target_yaw_deg

        self.state = self.STATE_NAV
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_ready = False

        self.rotate_target_yaw = 0.0
        self.backup_start_x = 0.0
        self.backup_start_y = 0.0
        self.backup_start_yaw = 0.0

        self.declare_parameter('angular_speed', 0.4)
        self.declare_parameter('linear_speed', 0.1)
        self.declare_parameter('yaw_tolerance', 0.05)
        self.declare_parameter('backup_distance', 0.1)
        self.declare_parameter('rotate_angle_deg', 180.0)

        self.angular_speed = self.get_parameter('angular_speed').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.yaw_tolerance = self.get_parameter('yaw_tolerance').value
        self.backup_distance = self.get_parameter('backup_distance').value
        self.rotate_angle_rad = math.radians(
            self.get_parameter('rotate_angle_deg').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'robot_status', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.control_timer = self.create_timer(0.05, self.control_loop)

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_ready = True

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def send_nav_goal(self) -> bool:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.target_x
        goal.pose.pose.position.y = self.target_y
        goal.pose.pose.orientation = quaternion_from_yaw(
            math.radians(self.target_yaw_deg))

        self.get_logger().info(
            f'导航目标: x={self.target_x:.3f}, y={self.target_y:.3f}, '
            f'yaw={self.target_yaw_deg:.1f}°')

        if not self.nav_client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('navigate_to_pose action 服务不可用')
            return False

        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('导航目标被拒绝')
            return False

        self.get_logger().info('导航目标已接受，等待到达...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(f'导航失败, status={result.status}')
            return False

        self.get_logger().info('导航到达目标点')
        return True

    def start_rotate(self):
        self.rotate_target_yaw = normalize_angle(
            self.odom_yaw + self.rotate_angle_rad)
        self.state = self.STATE_ROTATE
        self.get_logger().info('开始原地旋转 180°')

    def start_backup(self):
        self.backup_start_x = self.odom_x
        self.backup_start_y = self.odom_y
        self.backup_start_yaw = self.odom_yaw
        self.state = self.STATE_BACKUP
        self.get_logger().info(f'开始后退 {self.backup_distance:.2f} m')

    def finish(self):
        self.stop_robot()
        msg = String()
        msg.data = 'achieve_onepoint'
        self.status_pub.publish(msg)
        self.state = self.STATE_DONE
        self.get_logger().info('任务完成，已发布 achieve_onepoint')

    def control_loop(self):
        if self.state == self.STATE_NAV or self.state == self.STATE_DONE:
            return
        if not self.odom_ready:
            return

        cmd = Twist()

        if self.state == self.STATE_ROTATE:
            yaw_err = normalize_angle(self.rotate_target_yaw - self.odom_yaw)
            if abs(yaw_err) <= self.yaw_tolerance:
                self.stop_robot()
                self.start_backup()
                return
            cmd.angular.z = self.angular_speed if yaw_err > 0.0 else -self.angular_speed

        elif self.state == self.STATE_BACKUP:
            dx = self.odom_x - self.backup_start_x
            dy = self.odom_y - self.backup_start_y
            backed = -(dx * math.cos(self.backup_start_yaw)
                       + dy * math.sin(self.backup_start_yaw))
            if backed >= self.backup_distance:
                self.finish()
                return
            cmd.linear.x = -abs(self.linear_speed)

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]
    if len(argv) < 3:
        print('用法: ros2 run serial_control onepoint -- <x> <y> <角度(度)>')
        rclpy.shutdown()
        return 1

    try:
        target_x = float(argv[0])
        target_y = float(argv[1])
        target_yaw_deg = float(argv[2])
    except ValueError:
        print('错误: x, y, 角度必须是数字')
        rclpy.shutdown()
        return 1

    node = OnePointNode(target_x, target_y, target_yaw_deg)

    if not node.send_nav_goal():
        node.destroy_node()
        rclpy.shutdown()
        return 1

    node.start_rotate()

    try:
        while rclpy.ok() and node.state != node.STATE_DONE:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断')
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

    return 0 if node.state == node.STATE_DONE else 1


if __name__ == '__main__':
    sys.exit(main())
