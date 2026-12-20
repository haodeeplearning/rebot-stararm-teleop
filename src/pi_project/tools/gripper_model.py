"""夹爪电机型号试探：rs-00 / rs-01 / rs-02 各试一次小步，看哪个真的会动。

不同型号的回帧标定系数不同：型号选错时「位置能读到、但下指令不动」。
每次只走 ±2°，跑完回原位。
用法： ./.venv/bin/python tools/gripper_model.py [channel]
"""

from __future__ import annotations

import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_ID, HOST_ID  # noqa: E402

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
DEG = 180.0 / math.pi
MODELS = ("rs-00", "rs-01", "rs-02", "rs-03")

from motorbridge import Controller  # noqa: E402


def try_model(model: str) -> None:
    ctrl = Controller(CHANNEL)
    motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, model)
    try:
        motor.robstride_write_param_i8(0x7005, 0)   # MIT 模式
    except Exception as exc:
        print(f"  run_mode 写入失败：{exc}")
    try:
        ctrl.enable_all()
        motor.enable()
    except Exception:
        pass
    try:
        motor.clear_error()
    except Exception:
        pass

    def spin(target, kp, kd, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            motor.send_mit(target, 0.0, kp, kd, 0.0)
            ctrl.poll_feedback_once()
            time.sleep(0.01)

    spin(0.0, 0.0, 0.0, 0.4)
    st = motor.get_state()
    if st is None:
        print("  读不到状态")
        return
    p0 = float(st.pos)
    print(f"  p0={math.degrees(p0):+8.2f}° fault={st.fault_code} torq={st.torq:+.3f}")

    trace = []
    for target, tag in ((p0 + math.radians(2.0), "+2°"), (p0 - math.radians(2.0), "-2°")):
        spin(target, 20.0, 2.0, 1.2)
        st = motor.get_state()
        trace.append((tag, math.degrees(st.pos), st.torq, st.fault_code))
        print(f"    {tag:<4} → {math.degrees(st.pos):+8.2f}°  torq={st.torq:+.3f} "
              f"fault={st.fault_code}")

    spin(p0, 20.0, 2.0, 0.8)
    moved = max(abs(pos - math.degrees(p0)) for _, pos, _, _ in trace)
    verdict = "✅ 会动" if moved > 0.5 else "❌ 不动"
    print(f"  结论：{verdict}（最大位移 {moved:.2f}°）\n")

    for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
        try:
            fn()
        except Exception:
            pass


for model in MODELS:
    print(f"=== {model} ===", flush=True)
    try:
        try_model(model)
    except Exception as exc:
        print(f"  异常：{exc}\n")
