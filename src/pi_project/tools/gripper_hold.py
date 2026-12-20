"""夹爪电机保位/出力测试：用不同 kp 顶住当前位置，看会不会漂。

只在本位置附近 ±2° 内动，不会跑远。
用法： ./.venv/bin/python tools/gripper_hold.py [channel]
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
try:
    motor.robstride_write_param_i8(0x7005, 0)
except Exception:
    pass
ctrl.enable_all()


def read(target, kp, kd, seconds):
    t0 = time.time()
    samples = []
    while time.time() - t0 < seconds:
        motor.send_mit(target, 0.0, kp, kd, 0.0)
        ctrl.poll_feedback_once()
        st = motor.get_state()
        if st is not None:
            samples.append(float(st.pos))
        time.sleep(0.01)
    return samples


base = read(0.0, 0.0, 0.0, 0.5)
print(f"零刚度自由状态：{math.degrees(base[-1]):+.2f}° （漂移 {math.degrees(base[-1] - base[0]):+.2f}°）")

hold = base[-1]
for kp, kd in ((6, 0.8), (15, 1.5), (30, 2.5), (60, 4.0)):
    data = read(hold, kp, kd, 1.0)
    drift = math.degrees(data[-1] - hold)
    err = [abs(v - hold) for v in data]
    print(f"kp={kp:5.1f} kd={kd:4.1f} → 末位 {math.degrees(data[-1]):+8.2f}°  "
          f"漂移 {drift:+6.2f}°  最大偏差 {math.degrees(max(err)):5.2f}°")

print("\n再把目标挪 +2° 看跟不跟得上：")
for kp, kd in ((15, 1.5), (30, 2.5), (60, 4.0)):
    target = hold + math.radians(2.0)
    data = read(target, kp, kd, 1.0)
    print(f"kp={kp:5.1f} → 实际 {math.degrees(data[-1]):+8.2f}°（目标 {math.degrees(target):+.2f}°，"
          f"误差 {math.degrees(target - data[-1]):+5.2f}°）")

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
