#!/usr/bin/env python3
# coding: utf-8

import os
import re
import subprocess

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

# 地图保存目录（与 mapsave_launch.py 保持一致）
MAP_SAVE_DIR = '/home/ztl/agv_robot/src/robot_mapping/map/'


class CarController(Node):
    def __init__(self):
        super().__init__('car_controller')

        # 速度范围参数（A/B 键调节的允许最大线速度，摇杆在 0~speed_limit 之间控制）
        self.min_speed_limit = 0.1
        self.max_speed_limit = 0.6
        self.speed_step = 0.1

        # 当前允许的最大线速度，初始为下限
        self.speed_limit = self.min_speed_limit

        # 角速度上限，随线速度档位按比例缩放（基于速度上限 0.6 时的角速度 1.0）
        self.max_angular_speed_limit = 1.0

        # 死区参数（0.1 防止摇杆松手回中偏移导致车慢溜）
        self.declare_parameter('deadzone', 0.1)
        self.deadzone = self.get_parameter('deadzone').value

        # 当前速度
        self.linear_speed = 0.0
        self.angular_speed = 0.0

        # 按键状态标志
        self.speed_up_pressed = False
        self.speed_down_pressed = False
        self.mapping_pressed = False
        self.mapsave_pressed = False

        # 建图进程句柄（X 键 toggle 用）
        self.mapping_process = None

        # 地图文件名计数（Y 键保存，启动时扫描目录取最大编号 + 1）
        self.map_counter = self._get_next_map_number()

        # 发布和订阅
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)

        self.get_logger().info("CarController node started, waiting for joystick input...")

    def process_input(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def _get_next_map_number(self):
        """扫描地图保存目录，返回最大纯数字文件名 + 1；无则返回 3000。"""
        max_num = 3000
        try:
            if os.path.isdir(MAP_SAVE_DIR):
                for fname in os.listdir(MAP_SAVE_DIR):
                    stem = os.path.splitext(fname)[0]
                    if re.fullmatch(r'\d+', stem):
                        max_num = max(max_num, int(stem))
        except OSError as e:
            self.get_logger().warn(f"Cannot scan map dir {MAP_SAVE_DIR}: {e}")
        next_num = max_num + 1
        self.get_logger().info(f"Next map number will be: {next_num}")
        return next_num

    def toggle_mapping(self):
        """X 键：按一下开建图，再按一下关建图（toggle）。"""
        if self.mapping_process is None or self.mapping_process.poll() is not None:
            self.get_logger().info(">> 建图已开启 (carto_b2) <<")
            self.mapping_process = subprocess.Popen(
                ['ros2', 'launch', 'robot_mapping', 'carto_b2_launch.py'])
        else:
            self.get_logger().info(">> 建图已停止 (carto_b2) <<")
            self.mapping_process.terminate()
            try:
                self.mapping_process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.mapping_process.kill()
            self.mapping_process = None

    def run_mapsave(self):
        """Y 键：保存地图，文件名用纯数字自增。"""
        map_name = str(self.map_counter)
        self.get_logger().info(f"Saving map as: {map_name}")
        subprocess.Popen(
            ['ros2', 'launch', 'robot_mapping', 'mapsave_launch.py',
             f'map_file_name:={map_name}'])
        self.map_counter += 1

    def joy_callback(self, joy_msg):
        buttons = joy_msg.buttons

        # A 键 (buttons[2])：加速，提高允许的最大线速度，上限 0.6
        if buttons[2] == 1 and not self.speed_up_pressed:
            self.speed_limit = min(self.speed_limit + self.speed_step, self.max_speed_limit)
            self.speed_up_pressed = True
            self.get_logger().info(
                f"SPEED UP -> speed_limit={self.speed_limit:.2f} m/s")
        elif buttons[2] == 0:
            self.speed_up_pressed = False

        # B 键 (buttons[1])：减速，降低允许的最大线速度，下限 0.2（不低于 0）
        if buttons[1] == 1 and not self.speed_down_pressed:
            self.speed_limit = max(self.speed_limit - self.speed_step, self.min_speed_limit)
            self.speed_down_pressed = True
            self.get_logger().info(
                f"SPEED DOWN -> speed_limit={self.speed_limit:.2f} m/s")
        elif buttons[1] == 0:
            self.speed_down_pressed = False

        # X 键 (buttons[3])：toggle 建图
        if buttons[3] == 1 and not self.mapping_pressed:
            self.toggle_mapping()
            self.mapping_pressed = True
        elif buttons[3] == 0:
            self.mapping_pressed = False

        # Y 键 (buttons[0])：保存地图
        if buttons[0] == 1 and not self.mapsave_pressed:
            self.run_mapsave()
            self.mapsave_pressed = True
        elif buttons[0] == 0:
            self.mapsave_pressed = False

        # 打印每个轴的值，方便定位哪个摇杆对应哪个轴
        axes_str = ", ".join(f"[{i}]={v:.2f}" for i, v in enumerate(joy_msg.axes))
        self.get_logger().info(f"AXES {axes_str}")

        # 处理摇杆输入
        linear_input = joy_msg.axes[1]
        angular_input = joy_msg.axes[2]

        linear_processed = self.process_input(linear_input)
        angular_processed = self.process_input(angular_input)

        # 线速度：实际速度 = 摇杆输入 * 当前允许的最大线速度
        self.linear_speed = linear_processed * self.speed_limit
        # 角速度：按速度档位比例缩放（speed_limit/0.6 的比例）
        ratio = self.speed_limit / self.max_speed_limit
        self.angular_speed = angular_processed * self.max_angular_speed_limit * ratio

        if self.linear_speed != 0.0 or self.angular_speed != 0.0:
            self.get_logger().info(
                f"PARSED linear_speed={self.linear_speed:.2f} angular_speed={self.angular_speed:.2f}")

    def publish_cmd_vel(self):
        # 只有当线速度或角速度不为 0 时才发布 cmd_vel，避免和导航抢速度
        if self.linear_speed != 0.0 or self.angular_speed != 0.0:
            twist = Twist()
            twist.linear.x = self.linear_speed
            twist.angular.z = self.angular_speed
            self.cmd_vel_pub.publish(twist)

    def run(self):
        # 多线程执行器：订阅回调由独立线程驱动，定时发布由 timer 回调驱动
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(self)
        try:
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.01)
        finally:
            executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    controller = CarController()
    # 定时发布逻辑：由 spin 驱动回调，回调里更新速度，这里用定时器在单独回调里发布
    controller.create_timer(0.033, controller.publish_cmd_vel)
    try:
        controller.run()
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
