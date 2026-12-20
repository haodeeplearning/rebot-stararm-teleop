"""只读探测：打开 can0，读 6 个 RobStride 电机的反馈（不使能、不发 MIT 指令）。"""

from __future__ import annotations

import math
import sys
import time

DEG = 180.0 / math.pi
HOST_ID = 0xFD

MOTORS = [
    (0x01, "rs-06"),
    (0x02, "rs-06"),
    (0x03, "rs-06"),
    (0x04, "rs-00"),
    (0x05, "rs-00"),
    (0x06, "rs-00"),
]


def main() -> int:
    channel = sys.argv[1] if len(sys.argv) > 1 else "can0"
    ids = list(range(0x01, 0x09)) if "--scan" in sys.argv else [m[0] for m in MOTORS]

    try:
        from motorbridge import Controller
    except Exception as exc:
        print(f"motorbridge 不可用：{exc}")
        return 1

    print(f"打开 {channel} …")
    ctrl = Controller(channel)
    motors = {}
    for motor_id, model in MOTORS:
        motors[motor_id] = ctrl.add_robstride_motor(motor_id, HOST_ID, model)
    for motor_id in ids:
        if motor_id not in motors:
            motors[motor_id] = ctrl.add_robstride_motor(motor_id, HOST_ID, "rs-00")

    print("读取反馈（不使能）…")
    seen: dict[int, object] = {}
    for round_index in range(12):
        for motor_id in ids:
            try:
                motors[motor_id].request_feedback()
            except Exception as exc:
                print(f"  id {motor_id:#04x} 请求失败：{exc}")
        try:
            ctrl.poll_feedback_once()
        except Exception as exc:
            print(f"  poll 失败：{exc}")
        for motor_id in ids:
            if motor_id in seen:
                continue
            state = motors[motor_id].get_state()
            if state is not None:
                seen[motor_id] = state
        if len(seen) == len(ids):
            break
        time.sleep(0.08)

    print(f"\n应答 {len(seen)}/{len(ids)}")
    print("ID    型号    位置(°)     速度(rpm)   力矩(Nm)   MOS温度  转子温度")
    for motor_id in ids:
        state = seen.get(motor_id)
        if state is None:
            print(f"{motor_id:#04x}  无应答")
            continue
        print(
            f"{motor_id:#04x}          {state.pos * DEG:8.2f}  "
            f"{getattr(state, 'vel', float('nan')):9.2f}  "
            f"{getattr(state, 'torq', float('nan')):8.2f}  "
            f"{getattr(state, 't_mos', float('nan')):7.1f}  "
            f"{getattr(state, 't_rotor', float('nan')):7.1f}"
        )

    for action in (lambda: ctrl.disable_all(), lambda: ctrl.shutdown(), lambda: ctrl.close()):
        try:
            action()
        except Exception:
            pass
    return 0 if seen else 2


if __name__ == "__main__":
    raise SystemExit(main())
