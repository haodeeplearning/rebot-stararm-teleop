"""夹爪电机「到底能不能被推动」的定量试验。

固定在起始位置附近，用一个较大的目标（+20°）持续顶 3 秒，
每 0.2 秒记录 位置/力矩/故障码，看清三种情况：
  A. 位置一路跟过去      → 电机正常，之前是别的问题
  B. 力矩明显不为 0 但位置不动 → 撞到机械硬限位
  C. 力矩恒为 0 且位置不动     → 电机没使能 / 处于故障

用法： ./.venv/bin/python tools/gripper_push.py [channel] [角度]
"""

from __future__ import annotations

import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_ID, HOST_ID, prepare_gripper_motor  # noqa: E402

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
DELTA = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
DEG = 180.0 / math.pi
KP, KD = 20.0, 2.0

from motorbridge import Controller  # noqa: E402

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")
prepare_gripper_motor(motor)
try:
    ctrl.enable_all()
except Exception:
    pass


def step(target, kp, kd):
    motor.send_mit(target, 0.0, kp, kd, 0.0)
    ctrl.poll_feedback_once()
    st = motor.get_state()
    return st


# 零刚度读起点
st = None
for _ in range(40):
    st = step(0.0, 0.0, 0.0)
    time.sleep(0.01)
p0 = float(st.pos)
print(f"起点 {math.degrees(p0):+.2f}°  fault={st.fault_code} status={st.status_code}", flush=True)

target = p0 + math.radians(DELTA)
print(f"\n朝 {DELTA:+.0f}° 顶 3 秒（目标 {math.degrees(target):+.2f}°，kp={KP}）", flush=True)
t0 = time.time()
nxt = t0
last = None
while time.time() - t0 < 3.0:
    st = step(target, KP, KD)
    if time.time() >= nxt:
        nxt += 0.3
        cur = float(st.pos)
        move = "" if last is None else f"  Δ={math.degrees(cur - last):+6.2f}°"
        print(f"  t={time.time()-t0:4.1f}s  pos={math.degrees(cur):+8.2f}°  "
              f"torq={st.torq:+7.3f}  fault={st.fault_code}  status={st.status_code}{move}", flush=True)
        last = cur
    time.sleep(0.008)

st = step(target, KP, KD)
print(f"\n结果：走了 {math.degrees(float(st.pos) - p0):+.2f}° / 目标 {DELTA:+.0f}°  "
      f"torq={st.torq:+.3f} fault={st.fault_code}")

print("\n回起点 …", flush=True)
for _ in range(120):
    step(p0, KP, KD)
    time.sleep(0.008)

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
