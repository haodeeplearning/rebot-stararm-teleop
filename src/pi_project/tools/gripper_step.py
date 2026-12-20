"""夹爪电机步进响应追踪：在当前位置 ±5° 内走，打印轨迹。

用来确认方向、响应速度、有没有角度回绕（±180°）。
用法： ./.venv/bin/python tools/gripper_step.py [channel] [幅度°]
"""

from __future__ import annotations

import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_ID, HOST_ID  # noqa: E402

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
AMPL = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
DEG = 180.0 / math.pi
KP, KD = 20.0, 2.0

from motorbridge import Controller  # noqa: E402

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")
try:
    motor.robstride_write_param_i8(0x7005, 0)
except Exception:
    pass
ctrl.enable_all()

state = {"pos": None, "torq": 0.0}


def tick(target, seconds, label):
    t0 = time.time()
    print(f"  {label}: 目标 {math.degrees(target):+.2f}°", flush=True)
    nxt = t0
    while time.time() - t0 < seconds:
        motor.send_mit(target, 0.0, KP, KD, 0.0)
        ctrl.poll_feedback_once()
        st = motor.get_state()
        if st is not None:
            state["pos"] = float(st.pos)
            state["torq"] = float(st.torq)
        if time.time() >= nxt:
            nxt += 0.2
            print(f"    t={time.time()-t0:4.1f}s  pos={math.degrees(state['pos']):+8.2f}°  "
                  f"torq={state['torq']:+.3f}", flush=True)
        time.sleep(0.008)


# 先用零刚度读一下真实位置
for _ in range(30):
    motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
    ctrl.poll_feedback_once()
    time.sleep(0.01)
st = motor.get_state()
p0 = float(st.pos)
print(f"零刚度读数 p0 = {p0:+.4f} rad = {math.degrees(p0):+.2f}°", flush=True)

tick(p0, 1.0, "保位")
tick(p0 + math.radians(AMPL), 1.5, f"正向 +{AMPL:.0f}°")
tick(p0, 1.5, "回 p0")
tick(p0 - math.radians(AMPL), 1.5, f"负向 -{AMPL:.0f}°")
tick(p0, 1.5, "回 p0")

import json  # noqa: E402

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
