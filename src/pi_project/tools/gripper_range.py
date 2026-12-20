"""夹爪真实行程测量：慢速推到两端，量出「0mm↔全开」需要多少电机角度。

判据是**力矩**，不是"跟不上"：
  力矩升到 STALL_TORQUE 以上、并且位置 0.4s 没动 → 认为顶到机械端
这样不会把「电机响应延迟」误判成「到端」（以前就是这么误判的）。

用法：
  ./.venv/bin/python tools/gripper_range.py --dry-run    # 只量，不写配置
  ./.venv/bin/python tools/gripper_range.py              # 量完写 config/gripper.json
"""

from __future__ import annotations

import json
import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import GRIPPER_CONFIG, GRIPPER_ID, HOST_ID, prepare_gripper_motor  # noqa: E402

CHANNEL = "can0"
if "--channel" in sys.argv:
    CHANNEL = sys.argv[sys.argv.index("--channel") + 1]
DRY = "--dry-run" in sys.argv
OPEN_MM = 71.5
if "--open-mm" in sys.argv:
    OPEN_MM = float(sys.argv[sys.argv.index("--open-mm") + 1])

DEG = 180.0 / math.pi
KP, KD = 15.0, 2.0
STEP_DPS = 3.0           # 目标推进速度（°/s）
# 力矩到了就立刻停：以前用「位置不动」判断，结果位置还在慢慢爬，
# 力矩一路顶到 13.7 Nm 才触发故障。这里改成纯力矩阈值，触到就退。
STOP_TORQUE = 0.85
MAX_TRAVEL_DPS = 560.0   # 单方向最多走这么多度（张开方向行程比想象的长）

from motorbridge import Controller  # noqa: E402

ctrl = Controller(CHANNEL)
motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")
prepare_gripper_motor(motor)
try:
    ctrl.enable_all()
except Exception:
    pass

state = {"deg": None, "torq": 0.0, "fault": 0}


def pump(target_deg: float) -> None:
    motor.send_mit(target_deg / DEG, 0.0, KP, KD, 0.0)
    ctrl.poll_feedback_once()
    st = motor.get_state()
    if st is not None:
        state["deg"] = float(st.pos) * DEG
        state["torq"] = float(st.torq)
        state["fault"] = int(st.fault_code)


# 零刚度读起点
for _ in range(40):
    motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
    ctrl.poll_feedback_once()
    time.sleep(0.01)
st = motor.get_state()
start = float(st.pos) * DEG
print(f"起点 {start:+.2f}°  通道 {CHANNEL}  kp={KP} kd={KD}", flush=True)
print(f"判据：|力矩| > {STOP_TORQUE} Nm 立刻停（纯力矩，不再用「位置不动」判断）\n", flush=True)


def ramp(direction: int, label: str) -> float:
    print(f"--- {label} ---", flush=True)
    cmd = state["deg"] if state["deg"] is not None else start
    t0 = time.time()
    nxt_print = t0
    while abs(cmd - start) < MAX_TRAVEL_DPS:
        cmd += direction * STEP_DPS * 0.01
        pump(cmd)
        now = time.time()
        if now >= nxt_print:
            nxt_print = now + 0.5
            print(f"    指令 {cmd:+8.2f}°  实际 {state['deg']:+8.2f}°  "
                  f"力矩 {state['torq']:+6.3f}  fault={state['fault']}", flush=True)
        # 纯力矩判据：一触到就停，绝不再往里怼
        if abs(state["torq"]) >= STOP_TORQUE:
            print(f"    → 力矩 {state['torq']:+.3f} 到阈值，停在这里 {state['deg']:+.2f}°",
                  flush=True)
            return state["deg"]
        if state["fault"]:
            print(f"    ⚠ 出现故障位 {state['fault']}，停在 {state['deg']:+.2f}°", flush=True)
            return state["deg"]
        time.sleep(0.008)
    print(f"    → 走了 {MAX_TRAVEL_DPS:.0f}° 还没顶到，按此记", flush=True)
    return state["deg"]


def settle_back(deg: float) -> None:
    """从顶住的位置退回来一点，等力矩卸掉，否则反向一上来就又被力矩判据截住。"""
    for _ in range(120):
        pump(deg)
        time.sleep(0.008)
        if abs(state["torq"]) < 0.15:
            break


low = ramp(-1, "朝负方向")
settle_back(low + 4.0)
print()
high = ramp(+1, "朝正方向")

travel = abs(high - low)
print(f"\n行程 = {travel:.2f}°（{low:+.2f}° ~ {high:+.2f}°）")
print(f"按 {OPEN_MM}mm 开口换算：deg_per_mm = {travel / OPEN_MM:.4f}")

print("\n回起点 …", flush=True)
for _ in range(150):
    pump(start)
    time.sleep(0.008)

if DRY:
    print("\n--dry-run：不写配置")
else:
    cfg = json.loads(GRIPPER_CONFIG.read_text(encoding="utf-8")) if GRIPPER_CONFIG.exists() else {}
    cfg.update(
        {
            "enabled": True,
            "model": "rs-00",
            "sign": 1.0,
            "deg_at_zero": round(min(low, high), 4),
            "deg_per_mm": round(travel / OPEN_MM, 6),
            "min_deg": round(min(low, high) - 2.0, 4),
            "max_deg": round(max(low, high) + 2.0, 4),
            "kp": 20.0,
            "kd": 2.0,
            "open_mm": OPEN_MM,
        }
    )
    GRIPPER_CONFIG.parent.mkdir(parents=True, exist_ok=True)
    GRIPPER_CONFIG.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\n已写入 {GRIPPER_CONFIG}")
    print(json.dumps(cfg, indent=2, ensure_ascii=False))

for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
    try:
        fn()
    except Exception:
        pass
