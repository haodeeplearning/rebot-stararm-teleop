"""夹爪整程验证：按界面 mm 走一遍 0→全开→0，看电机跟不跟得上、会不会顶墙。

用真机、低速度、有力矩闸。不动六轴。
用法： ./.venv/bin/python tools/gripper_sweep_test.py [channel]
"""

from __future__ import annotations

import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_ID, HOST_ID, load_gripper_config, prepare_gripper_motor  # noqa: E402

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
DEG = 180.0 / math.pi

from motorbridge import Controller  # noqa: E402

cfg = load_gripper_config()
zero = float(cfg["deg_at_zero"])
per_mm = float(cfg["deg_per_mm"])
max_mm = float(cfg["open_mm"])
kp = float(cfg["kp"])
kd = float(cfg["kd"])
limit = float(cfg["torque_limit"])

print(f"配置：deg_at_zero={zero:+.1f}°  deg_per_mm={per_mm}  kp={kp} kd={kd}")
print(f"      ⇒ 0mm→{zero:+.1f}°   全开 {max_mm:.1f}mm→{zero + per_mm * max_mm:+.1f}°")
print(f"      力矩闸 {limit} Nm\n")

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, cfg.get("model", "rs-00"))

st = {"deg": None, "torq": 0.0, "fault": 0}


def pump(target_deg: float) -> None:
    motor.send_mit(target_deg / DEG, 0.0, kp, kd, 0.0)
    ctrl.poll_feedback_once()
    s = motor.get_state()
    if s is not None:
        st["deg"] = float(s.pos) * DEG
        st["torq"] = float(s.torq)
        st["fault"] = int(s.fault_code)


# 先零刚度把状态读上来（电机这时候不出力），再切 MIT + 使能
for _ in range(120):
    motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
    ctrl.poll_feedback_once()
    s = motor.get_state()
    if s is not None:
        st["deg"] = float(s.pos) * DEG
        st["torq"] = float(s.torq)
        st["fault"] = int(s.fault_code)
        break
    time.sleep(0.01)
if st["deg"] is None:
    print("读不到夹爪状态，放弃")
    raise SystemExit(1)

prepare_gripper_motor(motor)
try:
    ctrl.enable_all()
except Exception:
    pass
time.sleep(0.2)

print(f"起点 {st['deg']:+.2f}°  fault={st['fault']}\n", flush=True)

plan = [0, 10, 20, 30, 40, 50, 60, 71.5, 60, 40, 20, 0]
print(f"{'目标mm':>7} {'目标°':>9} {'实际°':>9} {'误差°':>7} {'力矩':>7} {'fault':>6}")
worst = 0.0
for mm in plan:
    target = zero + per_mm * mm
    t0 = time.time()
    while time.time() - t0 < 1.2:
        pump(target)
        time.sleep(0.008)
    err = target - st["deg"]
    worst = max(worst, abs(err))
    print(f"{mm:7.1f} {target:9.2f} {st['deg']:9.2f} {err:+7.2f} "
          f"{st['torq']:+7.2f} {st['fault']:6d}", flush=True)
    if abs(st["torq"]) >= limit:
        print(f"  ⚠ 力矩到闸 {st['torq']:+.2f} Nm，停止推进")
        break
    if st["fault"]:
        print(f"  ⚠ 故障位 {st['fault']}，停止")
        break

print(f"\n最大跟踪误差 {worst:.2f}°")
print("回 0mm …", flush=True)
for _ in range(150):
    pump(zero)
    time.sleep(0.008)

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
