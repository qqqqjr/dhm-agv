#!/bin/bash
# 查找扫码枪的 evdev 设备路径
# 用法: ./find_barcode_scanner.sh
# 输出设备路径或提示无设备

echo "=== 查找扫码枪设备 ==="
echo ""

found=false
for dev in /dev/input/event*; do
    name=$(cat /sys/class/input/$(basename $dev)/device/name 2>/dev/null)
    if [ -z "$name" ]; then continue; fi
  
    # 检查是否为键盘类设备
    if udevadm info --query=property --name="$dev" 2>/dev/null | grep -q "ID_INPUT_KEYBOARD=1"; then
        phys=$(cat /sys/class/input/$(basename $dev)/device/phys 2>/dev/null)
        vendor=$(cat /sys/class/input/$(basename $dev)/device/id/vendor 2>/dev/null)
        product=$(cat /sys/class/input/$(basename $dev)/device/id/product 2>/dev/null)
        printf "%-20s name=%-30s phys=%s\n" "$dev" "\"$name\"" "$phys"
        printf "  vendor: 0x%04x  product: 0x%04x\n" "0x${vendor}" "0x${product}"
        found=true
    fi
done

if ! $found; then
    echo "未找到键盘类设备, 尝试列出所有 input 设备:"
    for dev in /dev/input/event*; do
        name=$(cat /sys/class/input/$(basename $dev)/device/name 2>/dev/null)
        printf "%-20s device name: %s\n" "$dev" "\"$name\""
    done
fi

echo ""
echo "提示: 记下扫码枪对应的 event* 路径, 设置到 launch 的 device_path 参数"
