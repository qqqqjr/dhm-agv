#!/usr/bin/env python3
# encoding: utf-8
import time
import getpass
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


class JoyCtrl(Node):
    def __init__(self):
        super().__init__('joy_turtlesim')
        self.user_name = getpass.getuser()
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.Joy_state = False
        self.Joy_time = time.time()

        self.declare_parameter('linear_speed_limit', 1.0)
        self.declare_parameter('angular_speed_limit', 2.0)
        self.linear_speed_limit = self.get_parameter('linear_speed_limit').value
        self.angular_speed_limit = self.get_parameter('angular_speed_limit').value

        self.pub_cmdVel = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.sub_Joy = self.create_subscription(Joy, '/joy', self.buttonCallback, 10)

        # 看门狗线程：手柄空闲超过 1s 时发布零速度，防止小车继续运动
        vel_thread = threading.Thread(target=self.pub_vel, daemon=True)
        vel_thread.start()

    def pub_vel(self):
        while rclpy.ok():
            now_time = time.time()
            if now_time - self.Joy_time > 1:
                if self.Joy_state:
                    self.pub_cmdVel.publish(Twist())
                    self.Joy_state = False
                self.Joy_time = now_time
            if self.linear_speed == 0 and self.angular_speed == 0:
                if self.Joy_state:
                    self.pub_cmdVel.publish(Twist())
                    self.Joy_state = False
            else:
                twist = Twist()
                twist.linear.x = self.linear_speed
                twist.angular.z = self.angular_speed
                self.pub_cmdVel.publish(twist)
                self.Joy_state = True

    def buttonCallback(self, joy_data):
        self.Joy_time = time.time()
        if self.user_name == "jetson":
            self.linear_speed = joy_data.axes[1] * self.linear_speed_limit
            self.angular_speed = joy_data.axes[2] * self.angular_speed_limit
        else:
            self.linear_speed = joy_data.axes[1] * self.linear_speed_limit
            self.angular_speed = joy_data.axes[3] * self.angular_speed_limit


def main(args=None):
    rclpy.init(args=args)
    joy = JoyCtrl()
    try:
        rclpy.spin(joy)
    except KeyboardInterrupt:
        joy.get_logger().info('interrupted by user')
    finally:
        joy.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
