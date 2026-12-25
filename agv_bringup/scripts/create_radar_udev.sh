#!/bin/bash
# ============================================================
# 创建 udev 规则, 固定 USB 串口设备名
#
#  根据实际硬件(见 udevadm info):
#    - ydlidar   (CP2102, 端口 1-1.4, 原 ttyUSB0) -> /dev/ttylidar2
#    - lslidar   (CP2102, 端口 1-1.2, 原 ttyUSB1) -> /dev/ttylidar1
#    - 底盘/IMU  (FTDI,   serial=FTDPN1IA, 原 ttyUSB10) -> /dev/ttyserial
#
# 注: 两个雷达的 CP2102 序列号相同(0001), 无法用序列号区分,
#     只能用物理 USB 端口位置 (KERNELS) 区分.
#     若更换 USB 插口, 需要重新执行本脚本并更新端口路径.
#
# 用法: sudo bash create_radar_udev.sh
# ============================================================

RULES=/etc/udev/rules.d/10-robot-usb.rules

echo "创建 udev 规则: $RULES"

# ydlidar -> /dev/ttylidar2 (CP2102 端口 1-1.4)
echo 'SUBSYSTEM=="tty", KERNELS=="1-1.4:1.0", MODE:="0777", GROUP:="dialout", SYMLINK+="ttylidar2"' > "$RULES"

# lslidar -> /dev/ttylidar1 (CP2102 端口 1-1.2)
echo 'SUBSYSTEM=="tty", KERNELS=="1-1.2:1.0", MODE:="0777", GROUP:="dialout", SYMLINK+="ttylidar1"' >> "$RULES"

# 底盘/IMU -> /dev/ttyserial (FTDI, 序列号唯一)
echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTRS{serial}=="FTDPN1IA", MODE:="0777", GROUP:="dialout", SYMLINK+="ttyserial"' >> "$RULES"

echo "规则内容:"
cat "$RULES"

echo ""
echo "重载 udev..."
udevadm control --reload-rules
udevadm trigger

echo ""
echo "等待设备重新枚举..."
sleep 2

echo "检查生成的符号链接:"
ls -l /dev/ttylidar1 /dev/ttylidar2 /dev/ttyserial 2>/dev/null || echo "(部分设备未生成, 请检查规则中的端口/序列号)"

echo ""
echo "完成!"
