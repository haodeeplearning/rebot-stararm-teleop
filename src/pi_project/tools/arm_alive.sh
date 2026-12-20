#!/bin/bash
# 从臂在线体检：USB-CAN 在不在 + 六轴/夹爪认不认得
echo "=== USB-CAN 设备 ==="
lsusb | grep -iE 'peak|0c72' || echo "  没看到 PEAK 适配器"

echo
echo "=== CAN 接口 ==="
ip -br link show type can

echo
echo "=== 六轴连接（走程序自己的路径）==="
cd ~/Desktop/reBot_Project/rebot_teleop || exit 1
QT_QPA_PLATFORM=offscreen ./.venv/bin/python - <<'PY' 2>&1 | tail -6
import sys
sys.path.insert(0, ".")
from app.follower import ReBotFollower
f = ReBotFollower()
try:
    f.connect("can0")
    print(f"connected={f.connected} 六轴应答={f.responding}/6 夹爪={f.gripper_responding}")
    p = f.positions_deg()
    print("位置:", None if p is None else [round(v, 2) for v in p])
    f.close()
except Exception as exc:
    print("连接失败：", str(exc).splitlines()[0])
PY
