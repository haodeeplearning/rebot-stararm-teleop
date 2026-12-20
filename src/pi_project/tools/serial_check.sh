#!/bin/bash
# 主臂串口体检：设备节点 / USB 总线 / 驱动 / 谁占用 / 程序自己的判断
# 用法：bash tools/serial_check.sh
set -u

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 1

if [ -x ".venv/bin/python" ]; then PY=".venv/bin/python"; else PY="python3"; fi

echo "=== /dev 里的串口 ==="
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyCH34* 2>/dev/null || echo "  （一个都没有）"

echo
echo "=== USB 总线上的 CH34x（1a86）==="
found=0
for f in /sys/bus/usb/devices/*/idVendor; do
    [ -e "$f" ] || continue
    if [ "$(cat "$f")" = "1a86" ]; then
        d=$(dirname "$f")
        echo "  $d  idProduct=$(cat "$d/idProduct" 2>/dev/null)  $(cat "$d/manufacturer" 2>/dev/null)"
        found=1
    fi
done
[ "$found" = 0 ] && echo "  （空 —— USB 总线上没有 CH340：线/口/12V 供电的问题）"

echo
echo "=== 驱动模块 ==="
lsmod | grep -E 'ch34|usbserial|peak' || echo "  ch341 / usbserial 未加载"

echo
echo "=== 谁占着串口 ==="
for p in /dev/ttyUSB* /dev/ttyACM*; do
    [ -e "$p" ] || continue
    echo "  $p:"
    fuser -v "$p" 2>&1 | sed 's/^/    /'
done

echo
echo "=== 程序自己的判断（main.serial_diagnosis）==="
QT_QPA_PLATFORM=offscreen "$PY" - <<'PY' 2>&1 | tail -20
import main
print("ports        =", main.detect_serial_ports())
print("ch34x_on_bus =", main.count_ch34x_on_bus())
print("诊断：")
print(main.serial_diagnosis() or "  （找到串口了）")
PY
