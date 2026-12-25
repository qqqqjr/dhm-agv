#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import serial

class MotorControllerNode(Node):
    def __init__(self):
        super().__init__('motor_controller_node')

        self.wheel_track = 0.4588
        self.gear_reduction = 0.165
        self.acceleration_limit = 0.2

        self.oldTime = time.time()
        self.oldX = 0.0
        self.is_brake = False

        try:
            self.ser = serial.Serial(port='/dev/ttyserial', baudrate=115200, bytesize=8, timeout=0.5)
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            raise

        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.send_batholith,
            10)

        self.brake_sub = self.create_subscription(
            String,
            '/isbrake',
            self.brake_control,
            10)

    def crc(self, data: bytes) -> bytes:
        s = sum(data) & 0xff
        return s.to_bytes(1, 'big')

    def send_batholith(self, msg: Twist):
        isbrake_byte = b"\x11" if self.is_brake else b"\x02"

        if self.is_brake:
            x = 0.0
            th = 0.0
        else:
            x = msg.linear.x * 1000  # m/s -> mm/s
            th = msg.angular.z  # rad/s

        time0 = time.time()
        dx = (time0 - self.oldTime) * self.acceleration_limit * 1000

        if (x - self.oldX) > dx:
            x = dx + self.oldX
        if (x - self.oldX) < -dx:
            if self.oldX <= 0:
                x = self.oldX - dx
            elif self.oldX > 0 and x <= 0:
                x = 0

        self.oldTime = time0
        self.oldX = x

        # \u65b9\u68481\uff1a\u6b63\u5e38\u8ba1\u7b97\uff08\u5982\u679c\u8f6c\u5411\u53cd\u4e86\uff0c\u5c1d\u8bd5\u65b9\u68482\u6216\u65b9\u68483\uff09
        left = int(x - th * self.wheel_track * 1000 / 2.0)
        right = int(x + th * self.wheel_track * 1000 / 2.0)

        # \u65b9\u68482\uff1a\u53cd\u8f6c\u89d2\u901f\u5ea6\u7b26\u53f7
        # left = int(x + th * self.wheel_track * 1000 / 2.0)
        # right = int(x - th * self.wheel_track * 1000 / 2.0)

        # \u65b9\u68483\uff1a\u4ea4\u6362\u5de6\u53f3\u8f6e\u901f\u5ea6\u987a\u5e8f\u53d1\u9001\uff08\u914d\u5408\u65b9\u68481\u6216\u65b9\u68482\uff09
        # left, right = right, left

        left_h = ((left & 0xff00) >> 8).to_bytes(1, 'big')
        left_l = (left & 0x00ff).to_bytes(1, 'big')
        right_h = ((right & 0xff00) >> 8).to_bytes(1, 'big')
        right_l = (right & 0x00ff).to_bytes(1, 'big')

        buffer = b"\xAA\x55\x01\x03\x0B" + left_h + left_l + right_h + right_l + isbrake_byte + b"\x00"
        buffer += self.crc(buffer) + b"\xCC"

        self.ser.write(buffer)
        self.get_logger().info(f"Sent command: left={left}, right={right}, linear_x={x}, angular_z={th}")

    def brake_control(self, msg: String):
        if msg.data == "ok":
            self.is_brake = True
        else:
            self.is_brake = False

def main(args=None):
    rclpy.init(args=args)
    node = MotorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.ser.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
