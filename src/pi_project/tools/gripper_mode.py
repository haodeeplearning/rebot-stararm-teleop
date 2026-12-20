"""夹爪电机模式/使能彻底复位：ensure_mode(MIT) → clear_error → enable → 小步试动。

用法： ./.venv/bin/python tools/gripper_mode.py [channel]
"""

from __future__ import annotations

import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_ID, HOST_ID  # noqa: E402

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
DEG = 180.0 / math.pi

from motorbridge import Controller  # noqa: E402
from motorbridge.models import Mode  # noqa: E402

print("可用模式：", [(m.name, int(m)) for m in Mode], flush=True)

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")


def spin(target, kp, kd, seconds):
    t0 = time.time()
    while time.time() - t0 < seconds:
        motor.send_mit(target, 0.0, kp, kd, 0.0)
        ctrl.poll_feedback_once()
        time.sleep(0.01)


spin(0.0, 0.0, 0.0, 0.4)
st = motor.get_state()
p0 = float(st.pos)
print(f"起点 {math.degrees(p0):+.2f}° fault={st.fault_code} status={st.status_code}", flush=True)

steps = [
    ("ensure_mode(MIT)", lambda: motor.ensure_mode(Mode.MIT, 1000)),
    ("clear_error", lambda: motor.clear_error()),
    ("enable", lambda: motor.enable()),
]
for name, fn in steps:
    try:
        fn()
        print(f"  {name:<18} OK", flush=True)
    except Exception as exc:
        print(f"  {name:<18} 失败：{exc}", flush=True)
    spin(p0, 0.0, 0.0, 0.3)

print("\n小步 −3° / +3°：", flush=True)
for delta, tag in ((-3.0, "-3°"), (0.0, "回位"), (+3.0, "+3°"), (0.0, "回位")):
    spin(p0 + math.radians(delta), 20.0, 2.0, 1.2)
    st = motor.get_state()
    print(f"  {tag:<5} pos={math.degrees(st.pos):+8.2f}° torq={st.torq:+.3f} "
          f"fault={st.fault_code} status={st.status_code}", flush=True)

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
