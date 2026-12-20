"""ID 7 电机（从臂夹爪）状态探测。

RobStride 没有「单次查询状态」命令（motorbridge 的 request_feedback 对它是空操作），
回帧只跟着 MIT 指令一起回来。所以这里发 **零刚度零力矩** 的 MIT 帧：
kp=0、kd=0、tau=0 → 电机不出力、不锁死，仅仅把当前状态带回来。
用法： ./.venv/bin/python tools/gripper_probe.py [channel] [model]
"""

from __future__ import annotations

import math
import sys
import time

CHANNEL = sys.argv[1] if len(sys.argv) > 1 else "can0"
MODEL = sys.argv[2] if len(sys.argv) > 2 else "rs-00"
MOTOR_ID = 7
HOST_ID = 0xFD
DEG = 180.0 / math.pi

from motorbridge import Controller  # noqa: E402

for model in (MODEL, "rs-01", "rs-02", "rs-00"):
    ctrl = None
    try:
        ctrl = Controller(CHANNEL)
        motor = ctrl.add_robstride_motor(MOTOR_ID, HOST_ID, model)
        state = None
        # 零刚度 MIT：不出力，只为了让电机回帧
        for _ in range(20):
            motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
            ctrl.poll_feedback_once()
            state = motor.get_state()
            if state is not None:
                break
            time.sleep(0.02)
    except Exception as exc:
        print(f"[{model}] 异常：{exc}")
        state = None
    finally:
        if ctrl is not None:
            for fn in (ctrl.shutdown, ctrl.close):
                try:
                    fn()
                except Exception:
                    pass

    if state is None:
        print(f"[{model}] 无应答")
        continue

    print(f"[{model}] 有应答：")
    print(f"  pos   = {state.pos:+.4f} rad = {state.pos * DEG:+.2f}°")
    print(f"  vel   = {state.vel:+.4f}")
    print(f"  torq  = {state.torq:+.4f}")
    print(f"  t_mos = {state.t_mos:.1f}  t_rotor = {state.t_rotor:.1f}")
    print(f"  fault = {state.fault_code}  status = {state.status_code}")
    print(f"  arbitration_id = 0x{state.arbitration_id:X}")
    break
