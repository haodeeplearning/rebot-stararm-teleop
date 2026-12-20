#!/bin/bash
# CAN 接口归属体检：哪个是 USB-CAN（PEAK），哪个是板载 mttcan，谁在跑
echo "=== ip -br ==="
ip -br link show type can

echo
echo "=== 每个接口的驱动 ==="
for n in $(ls /sys/class/net | grep '^can'); do
    drv=$(readlink -f "/sys/class/net/$n/device/driver" 2>/dev/null)
    dev=$(readlink -f "/sys/class/net/$n/device" 2>/dev/null)
    echo "  $n  driver=${drv##*/}  device=${dev##*/}"
done

echo
echo "=== /proc/pcan（PEAK 用它建了哪个 netdev）==="
sed -n '1,12p' /proc/pcan

echo
echo "=== 收发计数与错误 ==="
for n in $(ls /sys/class/net | grep '^can'); do
    echo "  --- $n ---"
    ip -s link show "$n" | sed -n '/RX:/,+2p'
    ip -details link show "$n" | grep -o 'bus-off [0-9]*' | head -1
done

echo
echo "=== 谁在用 CAN ==="
ls -l /proc/*/fd 2>/dev/null | grep -c . >/dev/null
for p in $(pgrep -f 'unified.py|main.py|motorbridge' 2>/dev/null); do
    echo "  pid $p: $(tr '\0' ' ' < /proc/$p/cmdline)"
done

echo
echo "=== 程序会怎么选 ==="
cd ~/Desktop/reBot_Project/rebot_teleop 2>/dev/null && QT_QPA_PLATFORM=offscreen ./.venv/bin/python - <<'PY' 2>&1 | tail -5
import main
ch = main.detect_can_channels()
print("channels =", ch)
print("preferred =", main.preferred_can_channel(ch))
PY
