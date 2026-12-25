#!/usr/bin/env python3
"""
WT61 IMU ROS2 标准节点。

根据维特智能《通讯协议.pdf》，WT61 通过 RS232 串口主动上报 11 字节数据帧:
  帧结构: [0x55] [TYPE] [DATA0..DATA7] [CHECKSUM]
  校验和: sum(前10字节) & 0xFF

数据帧类型:
  0x51 - 加速度  (±16g):   acc = raw / 32768 * 16 * 9.8  (m/s²)
  0x52 - 角速度  (±2000°/s): gyro = raw / 32768 * 2000   (°/s)
  0x53 - 角度    (±180°):    angle = raw / 32768 * 180   (°)
  0x54 - 磁场
  0x59 - 四元数:             q = raw / 32768

所有 raw 值均是有符号 short (小端序)，需做符号位处理。
传感器推送多帧组成一个完整数据周期，每收到一组完整数据就发布一次。

发布:
  /imu          (sensor_msgs/Imu): 加速度 + 角速度(rad/s) + 四元数 + 协方差矩阵
  /imu_data_raw (sensor_msgs/Imu): 仅加速度 + 角速度，供融合节点(如odom_node)使用
"""

import math
import threading
import time
import traceback

import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Imu


# ============================================================
# 协议常量 (参考通讯协议.pdf)
# ============================================================
FRAME_HEAD = 0x55
FRAME_LEN = 11

TYPE_ACC  = 0x51   # 加速度
TYPE_GYRO = 0x52   # 角速度
TYPE_ANGLE = 0x53  # 角度
TYPE_MAG  = 0x54   # 磁场
TYPE_QUAT = 0x59   # 四元数

ACC_SCALE  = 16.0 * 9.8 / 32768.0   # LSB -> m/s²
GYRO_SCALE = 2000.0 / 32768.0       # LSB -> °/s
ANGLE_SCALE = 180.0 / 32768.0       # LSB -> °
QUAT_SCALE = 1.0 / 32768.0          # LSB -> 四元数归一化值


# ============================================================
# 工具函数
# ============================================================

def _s16(lo: int, hi: int) -> int:
    """两个字节合成有符号 short (小端序, 符号位处理)."""
    val = ((hi << 8) | lo) & 0xFFFF
    if val & 0x8000:
        val -= 0x10000
    return val


def _checksum(data: bytes) -> int:
    """计算校验和: 所有字节累加取低8位."""
    return sum(data) & 0xFF


# ============================================================
# 帧解析器
# ============================================================

class FrameParser:
    """从字节流中同步并解析 11 字节 IMU 数据帧."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> list:
        """
        喂入原始字节，返回完整帧列表。
        每项: (type_id, payload: bytes[8])
        """
        self._buf.extend(data)
        frames = []

        while len(self._buf) >= FRAME_LEN:
            idx = self._buf.find(FRAME_HEAD)
            if idx < 0:
                self._buf.clear()
                break
            if idx > 0:
                self._buf = self._buf[idx:]

            if len(self._buf) < FRAME_LEN:
                break

            frame = self._buf[:FRAME_LEN]
            if _checksum(frame[:10]) == frame[10]:
                frames.append((frame[1], bytes(frame[2:10])))
                self._buf = self._buf[FRAME_LEN:]
            else:
                self._buf = self._buf[1:]

        return frames


# ============================================================
# ROS2 节点
# ============================================================

class ImuNode(Node):
    """
    WT61 IMU ROS2 标准节点。

    参数:
      port:     串口设备路径 (默认 /dev/ttyS0)
      baud:     波特率 (默认 9600)
      frame_id: IMU 坐标系 (默认 imu_link)
    """

    def __init__(self):
        super().__init__('wt61_imu_node')

        self.declare_parameter('port', '/dev/ttyS0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('frame_id', 'imu_link')

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self._frame_id = self.get_parameter('frame_id').value

        # ---- QoS ----
        qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # ---- 发布者 ----
        self._pub_imu = self.create_publisher(Imu, '/imu', qos)
        self._pub_raw = self.create_publisher(Imu, '/imu_data_raw', qos)

        # ---- 协方差矩阵 ----
        acc_var = (16.0 * 9.81 * 0.0005) ** 2
        self._acc_cov = [acc_var, 0.0, 0.0,
                          0.0, acc_var, 0.0,
                          0.0, 0.0, acc_var]

        gyro_var = (math.radians(2000.0 * 0.0005)) ** 2
        self._gyro_cov = [gyro_var, 0.0, 0.0,
                           0.0, gyro_var, 0.0,
                           0.0, 0.0, gyro_var]

        self._ori_cov = [0.01, 0.0, 0.0,
                          0.0, 0.01, 0.0,
                          0.0, 0.0, 0.01]

        # ---- 步骤1: 以9600配置IMU参数 ----
        self._configure_imu(port)

        # ---- 步骤2: 打开目标串口 ----
        self.get_logger().info(f'打开串口 {port} @ {baud} bps')
        self._ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
        )

        # ---- 后台读线程 ----
        self._parser = FrameParser()
        self._running = True

        self._thread = threading.Thread(
            target=self._read_loop, daemon=True, name='wt61-reader'
        )
        self._thread.start()

        self.get_logger().info(
            f'WT61 IMU 节点启动完成 | frame={self._frame_id}'
        )

    # ----------------------------------------------------------
    # IMU 初始化配置
    # ----------------------------------------------------------

    def _configure_imu(self, port):
        """以9600波特率打开串口, 配置IMU波特率115200+200Hz并保存."""
        try:
            ser = serial.Serial(
                port=port, baudrate=9600,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.2,
            )
            self.get_logger().info('以9600配置IMU: 解锁→115200→200Hz→保存')

            commands = [
                bytes([0xFF, 0xAA, 0x69, 0x88, 0xB5]),   # 解锁
                bytes([0xFF, 0xAA, 0x04, 0x06, 0x00]),   # 波特率→115200
                bytes([0xFF, 0xAA, 0x03, 0x0B, 0x00]),   # 输出频率→200Hz
                bytes([0xFF, 0xAA, 0x00, 0x00, 0x00]),   # 保存
            ]

            for cmd in commands:
                ser.write(cmd)
                time.sleep(0.05)

            ser.close()
            time.sleep(0.2)
            self.get_logger().info('IMU 配置完成')
        except Exception as e:
            self.get_logger().warn(f'IMU 9600配置失败(可能已配置过): {e}')

    # ----------------------------------------------------------
    # 串口读线程
    # ----------------------------------------------------------

    def _read_loop(self):
        """持续读取串口，收到完整数据周期即发布."""
        # 缓存当前周期的字段
        acc = None      # (ax, ay, az)
        gyro = None     # (gx, gy, gz)
        quat = None     # (q0, q1, q2, q3)

        while self._running:
            try:
                raw = self._ser.read(FRAME_LEN * 4)
                if not raw:
                    continue

                frames = self._parser.feed(raw)
                if not frames:
                    continue

                for ftype, payload in frames:
                    if ftype == TYPE_ACC:
                        ax = _s16(payload[0], payload[1]) * ACC_SCALE
                        ay = _s16(payload[2], payload[3]) * ACC_SCALE
                        az = _s16(payload[4], payload[5]) * ACC_SCALE
                        acc = (ax, ay, az)

                    elif ftype == TYPE_GYRO:
                        gx = _s16(payload[0], payload[1]) * GYRO_SCALE
                        gy = _s16(payload[2], payload[3]) * GYRO_SCALE
                        gz = _s16(payload[4], payload[5]) * GYRO_SCALE
                        gyro = (gx, gy, gz)

                    elif ftype == TYPE_QUAT:
                        q0 = _s16(payload[0], payload[1]) * QUAT_SCALE
                        q1 = _s16(payload[2], payload[3]) * QUAT_SCALE
                        q2 = _s16(payload[4], payload[5]) * QUAT_SCALE
                        q3 = _s16(payload[6], payload[7]) * QUAT_SCALE
                        quat = (q0, q1, q2, q3)

                    elif ftype == TYPE_ANGLE:
                        pass  # 不使用角度，四元数更可靠

                # 每次解析到新数据就发布（用当前缓存的最新值）
                if acc is not None and gyro is not None:
                    self._publish(acc, gyro, quat)

            except serial.SerialException as e:
                self.get_logger().error(f'串口异常: {e}')
                time.sleep(0.5)
            except Exception:
                time.sleep(0.01)

    # ----------------------------------------------------------
    # 发布
    # ----------------------------------------------------------

    def _publish(self, acc, gyro, quat):
        """构建并发布 sensor_msgs/Imu."""
        now = self.get_clock().now().to_msg()

        # ---- /imu ----
        msg = Imu()
        msg.header.stamp = now
        msg.header.frame_id = self._frame_id

        msg.linear_acceleration.x = acc[0]
        msg.linear_acceleration.y = acc[1]
        msg.linear_acceleration.z = acc[2]
        msg.linear_acceleration_covariance = self._acc_cov

        msg.angular_velocity.x = math.radians(gyro[0])
        msg.angular_velocity.y = math.radians(gyro[1])
        msg.angular_velocity.z = math.radians(gyro[2])
        msg.angular_velocity_covariance = self._gyro_cov

        if quat is not None:
            msg.orientation.w = quat[0]
            msg.orientation.x = quat[1]
            msg.orientation.y = quat[2]
            msg.orientation.z = quat[3]
        else:
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0
        msg.orientation_covariance = self._ori_cov

        self._pub_imu.publish(msg)

        # ---- /imu_data_raw (仅 acc + gyro) ----
        raw = Imu()
        raw.header.stamp = now
        raw.header.frame_id = self._frame_id

        raw.linear_acceleration.x = acc[0]
        raw.linear_acceleration.y = acc[1]
        raw.linear_acceleration.z = acc[2]
        raw.linear_acceleration_covariance = self._acc_cov

        raw.angular_velocity.x = math.radians(gyro[0])
        raw.angular_velocity.y = math.radians(gyro[1])
        raw.angular_velocity.z = math.radians(gyro[2])
        raw.angular_velocity_covariance = self._gyro_cov

        raw.orientation_covariance[0] = -1.0
        self._pub_raw.publish(raw)

    # ----------------------------------------------------------
    # 生命周期
    # ----------------------------------------------------------

    def destroy_node(self):
        self._running = False
        if hasattr(self, '_ser') and self._ser.is_open:
            self._ser.close()
            self.get_logger().info('串口已关闭')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
