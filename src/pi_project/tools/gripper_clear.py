"""夹爪电机故障码处理：读 fault → clear_error → 再小步试动。

用法： ./.venv/bin/python tools/gripper_clear.py [channel]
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

# RobStride / CyberGear 故障位（按位叠加）
FAULTS = {
    0x01: "欠压",
    0x02: "过压",
    0x04: "过流",
    0x08: "过温",
    0x10: "磁编码故障",
    0x20: "过载/堵转",
    0x40: "未标定",
    0x80: "通信丢失",
}


def explain(code: int) -> str:
    if code == 0:
        return "无故障"
    return " + ".join(name for bit, name in FAULTS.items() if code & bit) or f"未知位 0x{code:X}"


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
print(f"初始：pos={math.degrees(st.pos):+.2f}° torq={st.torq:+.3f} "
      f"fault={st.fault_code}（{explain(st.fault_code)}）", flush=True)
cur = float(st.pos)

print("\n调用 clear_error() …", flush=True)
try:
    motor.clear_error()
    print("  已调用")
except Exception as exc:
    print("  报错：", exc)
spin(cur, 0.0, 0.0, 0.5)
st = motor.get_state()
print(f"清除后：fault={st.fault_code}（{explain(st.fault_code)}）", flush=True)

if st.fault_code:
    print("\n故障仍在，可能不是软件可复位类型。先不强行推电机。")
    for fn in (ctrl.shutdown, ctrl.close):
        try:
            fn()
        except Exception:
            pass
    sys.exit(1)

print("\n故障已清除。小步试探 ±2°（kp=15）…", flush=True)
for delta, tag in ((+2.0, "+2°"), (-2.0, "-2°"), (0.0, "回原位")):
    spin(cur + math.radians(delta), 15.0, 1.5, 1.2)
    st = motor.get_state()
    print(f"  {tag:<6} pos={math.degrees(st.pos):+8.2f}° torq={st.torq:+.3f} "
          f"fault={st.fault_code}（{explain(st.fault_code)}）", flush=True)

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
