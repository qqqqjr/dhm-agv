#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation

import serial
from serial.serialutil import SerialException


def crc(data: bytes) -> int:
    return sum(data) & 0xFF


def dEncoder(e: int, e0: int) -> int:
    """计算两次编码器读数的差值，处理 16 位(带符号)回绕"""
    diff = e - e0
    if diff > 32767:
        diff -= 65536
    elif diff < -32767:
        diff += 65536
    return diff


def quaternion_from_euler(roll, pitch, yaw):
    r = Rotation.from_euler('xyz', [roll, pitch, yaw])
    x, y, z, w = r.as_quat()
    return [x, y, z, w]


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')

        self.declare_parameter('serial_port', '/dev/ttyserial')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_track', 0.4588)   # 轮距 m
        self.declare_parameter('mm_per_count', 0.1294)  # 每个编码器计数对应位移 mm (实测标定: 2.03m/2.003m)
        self.declare_parameter('angular_scale', 1.0)    # 角速度比例系数(实测校准)
        self.declare_parameter('linear_scale', 1.0)     # 线速度比例系数(实测校准)
        self.declare_parameter('publish_rate', 10.0)    # Hz
        # corridor_track 订阅 /wheel_odom 即视为进入走廊任务, 自动升频; 退出即回落
        self.declare_parameter('publish_rate_corridor', 20.0)  # Hz

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.wheel_track = self.get_parameter('wheel_track').value
        self.mm_per_count = self.get_parameter('mm_per_count').value
        self.angular_scale = self.get_parameter('angular_scale').value
        self.linear_scale = self.get_parameter('linear_scale').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.publish_rate_corridor = self.get_parameter('publish_rate_corridor').value

        self.pub = self.create_publisher(Odometry, '/wheel_odom', 20)
        # self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.time0 = None
        self.prev_enc1 = None
        self.prev_enc2 = None

        self._cur_rate = self.publish_rate
        self.timer = self.create_timer(1.0 / self._cur_rate, self.timer_callback)
        # 频率自动跟随订阅者: 按节点名识别, 只有 corridor_track 订阅 /wheel_odom
        # 才算进入走廊任务并升频; 不能按订阅个数判断 (ros2 topic hz / rqt
        # 等临时观测也会占订阅名额, 会把频率误拉上去)
        self._rate_timer = self.create_timer(0.5, self._auto_rate_tick)

    def _auto_rate_tick(self):
        subs = self.get_subscriptions_info_by_topic('/wheel_odom')
        in_corridor = any(s.node_name == 'corridor_track' for s in subs)
        target = self.publish_rate_corridor if in_corridor else self.publish_rate
        if abs(target - self._cur_rate) < 1e-9:
            return
        self._cur_rate = target
        self.timer.cancel()
        self.timer = self.create_timer(1.0 / self._cur_rate, self.timer_callback)
        self.get_logger().info(
            f'/wheel_odom corridor_track 订阅状态变化, publish_rate 切换为 {self._cur_rate} Hz')

    def read_frame(self, ser, timeout=0.2):
        # 加超时上限: 串口没有有效帧时也必须返回 None, 不能死循环卡住定时器回调,
        # 否则 /wheel_odom 会断流, EKF 只剩 IMU 积分, 静止的车会在 RViz 里一直往前漂
        deadline = time.time() + timeout
        while rclpy.ok():
            byte = ser.read(1)
            if not byte:
                if time.time() > deadline:
                    return None
                continue
            if byte[0] == 0xAA:
                rest = ser.read(35)
                if len(rest) != 35:
                    if time.time() > deadline:
                        return None
                    continue
                frame = byte + rest
                if frame[35] == 0xCC and crc(frame[0:34]) == frame[34]:
                    return frame
                else:
                    self.get_logger().debug("Invalid data frame received")
            if time.time() > deadline:
                return None
        return None

    def timer_callback(self):
        try:
            ser = serial.Serial(
                port=self.serial_port,
                baudrate=self.baudrate,
                bytesize=8,
                timeout=0.05
            )
        except SerialException as e:
            self.get_logger().warn(f"Failed to open serial port {self.serial_port}: {e}")
            return

        data = self.read_frame(ser)
        if data is None:
            self.get_logger().warn("Failed to read valid data frame")
            ser.close()
            return

        now_time = self.get_clock().now()

        # 编码器累计值 byte[5-8], int16
        # (速度字段 byte[9-12] 在本驱动器固件中恒为 0, 故里程计改用编码器计数值做差分)
        enc1 = int.from_bytes(data[5:7], 'big', signed=True)
        enc2 = int.from_bytes(data[7:9], 'big', signed=True)

        # 首个有效帧, 只初始化基准
        if self.prev_enc1 is None or self.prev_enc2 is None:
            self.prev_enc1 = enc1
            self.prev_enc2 = enc2
            self.time0 = now_time
            self.get_logger().info("Odom initialized with MDR200 encoder counts")
            ser.close()
            return

        duration = now_time - self.time0
        dt = duration.nanoseconds / 1e9

        if dt <= 0:
            self.get_logger().warn("Non-positive dt, skipping update")
            ser.close()
            return

        # 每周期编码器增量 (处理 16 位回绕)
        d1 = dEncoder(enc1, self.prev_enc1)
        d2 = dEncoder(enc2, self.prev_enc2)

        # 野值保护: 单周期增量超过物理极限(按 3 m/s 估算)说明读到错帧/串口串扰,
        # 丢弃该帧, 避免错数据把里程计一把推出去
        max_counts = max(50, int(3.0 * dt / (self.mm_per_count / 1000.0)))
        if abs(d1) > max_counts or abs(d2) > max_counts:
            self.get_logger().warn(
                f"编码器增量异常 d1={d1} d2={d2} (上限 {max_counts}), 丢弃该帧")
            self.prev_enc1 = enc1
            self.prev_enc2 = enc2
            self.time0 = now_time
            ser.close()
            return

        self.prev_enc1 = enc1
        self.prev_enc2 = enc2

        # 每轮线位移 (mm -> m)
        dl = d1 * self.mm_per_count / 1000.0
        dr = d2 * self.mm_per_count / 1000.0

        # 由位移计算速度 (m/s)
        vl = dl / dt
        vr = dr / dt

        # 差速模型
        v = (vr + vl) / 2.0
        vth = (vl - vr) / self.wheel_track * self.angular_scale

        # 每周期位移增量 (linear_scale 修正里程计误差)
        dxy_ave = ((dl + dr) / 2.0) * self.linear_scale
        dth = vth * dt

        dx = dxy_ave * math.cos(self.th + dth / 2.0)
        dy = dxy_ave * math.sin(self.th + dth / 2.0)

        self.get_logger().info(
            f"enc1={enc1} enc2={enc2} d1={d1} d2={d2} "
            f"vl={vl:.3f} vr={vr:.3f} v={v:.3f} vth={vth:.3f}")

        # 旋转中心偏移，单位米，正值表示前方
        x_offset = 0.0
        y_offset = 0.0

        rot_c_x = self.x + x_offset * math.cos(self.th) - y_offset * math.sin(self.th)
        rot_c_y = self.y + x_offset * math.sin(self.th) + y_offset * math.cos(self.th)

        rot_c_x_new = rot_c_x + dx
        rot_c_y_new = rot_c_y + dy
        th_new = self.th + dth

        self.x = rot_c_x_new - x_offset * math.cos(th_new) + y_offset * math.sin(th_new)
        self.y = rot_c_y_new - x_offset * math.sin(th_new) - y_offset * math.cos(th_new)
        self.th = th_new

        quaternion = quaternion_from_euler(0.0, 0.0, self.th)

        self.time0 = now_time

        odom = Odometry()
        odom.header.stamp = now_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.x = quaternion[0]
        odom.pose.pose.orientation.y = quaternion[1]
        odom.pose.pose.orientation.z = quaternion[2]
        odom.pose.pose.orientation.w = quaternion[3]

        odom.twist.twist.linear.x = v * self.linear_scale
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = vth

        self.pub.publish(odom)

        # t = TransformStamped()
        # t.header.stamp = now_time.to_msg()
        # t.header.frame_id = "odom"
        # t.child_frame_id = "base_footprint"
        # t.transform.translation.x = self.x
        # t.transform.translation.y = self.y
        # t.transform.translation.z = 0.0
        # t.transform.rotation.x = quaternion[0]
        # t.transform.rotation.y = quaternion[1]
        # t.transform.rotation.z = quaternion[2]
        # t.transform.rotation.w = quaternion[3]

        # self.tf_broadcaster.sendTransform(t)

        ser.close()


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
