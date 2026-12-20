"""夹爪电机使能/反馈体检：逐个手段尝试，看清楚到底是「没使能」还是「反馈停了」。

每一步都打印 pos/torq/fault 和快照时间戳。
用法： ./.venv/bin/python tools/gripper_enable_diag.py [channel]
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

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")


def show(tag):
    st = motor.get_state()
    snap = motor.get_state_snapshot()
    if st is None:
        print(f"{tag:<24} 无状态")
        return None
    recv = getattr(snap, "received_at", None) if snap is not None else None
    print(f"{tag:<24} pos={math.degrees(st.pos):+8.2f}° torq={st.torq:+.3f} "
          f"fault={st.fault_code} status={st.status_code} t_mos={st.t_mos:.0f} "
          f"recv={recv}")
    return st


def spin(target, kp, kd, seconds, label):
    t0 = time.time()
    while time.time() - t0 < seconds:
        motor.send_mit(target, 0.0, kp, kd, 0.0)
        ctrl.poll_feedback_once()
        time.sleep(0.01)
    show(label)


print("=== 1. 刚注册，零刚度读 ===")
spin(0.0, 0.0, 0.0, 0.5, "零刚度")

print("\n=== 2. 控制器级 enable_all ===")
try:
    ctrl.enable_all()
except Exception as exc:
    print("  enable_all 报错：", exc)
spin(0.0, 0.0, 0.0, 0.5, "enable_all 后")

print("\n=== 3. 单电机 enable() ===")
try:
    motor.enable()
    print("  motor.enable() 返回正常")
except Exception as exc:
    print("  motor.enable() 报错：", exc)
spin(0.0, 0.0, 0.0, 0.5, "motor.enable 后")

st = motor.get_state()
cur = float(st.pos) if st else 0.0

print(f"\n=== 4. 保位 kp=20（目标 {math.degrees(cur):+.2f}°）===")
spin(cur, 20.0, 2.0, 0.8, "保位")

print(f"\n=== 5. 目标 +3° ===")
spin(cur + math.radians(3.0), 20.0, 2.0, 1.5, "+3° 后")

print(f"\n=== 6. 目标 -3° ===")
spin(cur - math.radians(3.0), 20.0, 2.0, 1.5, "-3° 后")

print(f"\n=== 7. 回原位 ===")
spin(cur, 20.0, 2.0, 1.0, "回位")

for fn in (ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
