#!/bin/bash
# 真机连接检查：连接从臂（不使能）→ 打印六轴 + 夹爪电机状态
cd ~/Desktop/reBot_Project/rebot_teleop || exit 1
export QT_QPA_PLATFORM=offscreen
./.venv/bin/python - <<'PY'
import sys
sys.path.insert(0, ".")
from app.follower import ReBotFollower
import time

f = ReBotFollower()
ch = "can0"
print("连接", ch, flush=True)
f.connect(ch)
print(f"connected={f.connected} 六轴应答={f.responding}/6")
print(f"夹爪电机在线={f.gripper_responding}")
rad = f.gripper_rad()
print(f"夹爪角度={rad:+.4f} rad ({rad*57.2958:+.2f}°)" if rad is not None else "夹爪角度=None")
print(f"夹爪已标定={f.gripper_mapped}  grip_mm={f.grip_mm()}")
print("配置:", f.gripper_cfg)
for i in range(6):
    time.sleep(0.1)
print("六轴位置:", [None if p is None else round(v, 2) for p, v in zip([1]*6, f.positions_deg() or [])])
print("力矩:", [round(v, 2) for v in (f.torques() or [])])
f.close()
print("已断开")
PY
