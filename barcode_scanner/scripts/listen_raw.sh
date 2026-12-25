#!/bin/bash
# 持续监听扫码枪, 打印原始 evdev 事件 (调试用)
# 用法: ./listen_raw.sh /dev/input/event3

DEV=${1:-/dev/input/event0}
echo "监听 $DEV ... (Ctrl+C 退出)"
echo ""

# 安装过 evtest 则使用它
if command -v evtest &>/dev/null; then
    evtest "$DEV"
else
    echo "未安装 evtest, 使用 od 显示原始数据 (不易读)"
    echo "建议: sudo apt install evtest"
    od -x "$DEV"
fi
