"""夹爪行程标定：让 ID 7 电机慢慢走到两端，量出「开口 mm ↔ 电机 rad」的比例。

⚠️ 会真的动夹爪。跑之前确认夹爪里没有东西、手别放在钳口里。

做法：
  1. 目标角以固定角速度连续推进（不一步步跳），每 10ms 发一帧
  2. 「推不动」的判据是「目标一直在走，实际位置 0.8 秒没动」——不是"跟不上"
     （电机本来就有 100ms 级响应延迟，用"跟不上"判断会误判，实测过）
  3. 两端都量完 → 行程 = rad_max - rad_min → 按 OPEN_MM 算 rad_per_mm
  4. 写 config/gripper.json，最后回到起点

用法：
  ./.venv/bin/python tools/gripper_learn.py --dry-run   # 只量，不写配置（先跑这个）
  ./.venv/bin/python tools/gripper_learn.py             # 量完写配置
  ./.venv/bin/python tools/gripper_learn.py --open-mm 100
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
KP, KD = 20.0, 2.0          # 保位实测：kp=20 已能稳稳跟住
RATE_DPS = 8.0              # 目标推进速度 °/s（慢，安全）
MOVE_EPS = math.radians(0.15)   # 认为「动了」的最小位移
STALL_TIME = 1.0            # 这么久不动 = 到端
MAX_TRAVEL = math.radians(200.0)

from motorbridge import Controller  # noqa: E402


class Grip:
    def __init__(self, ctrl, motor, pos: float) -> None:
        self.ctrl = ctrl
        self.motor = motor
        self.pos = pos
        self.unwrapped = pos          # 处理 ±180° 回绕后的连续角度

    def step(self, target: float, kp: float = KP, kd: float = KD) -> float:
        self.motor.send_mit(target, 0.0, kp, kd, 0.0)
        self.ctrl.poll_feedback_once()
        st = self.motor.get_state()
        if st is not None:
            raw = float(st.pos)
            delta = raw - self.pos
            if delta > math.pi:
                delta -= 2 * math.pi
            elif delta < -math.pi:
                delta += 2 * math.pi
            self.unwrapped += delta
            self.pos = raw
        return self.unwrapped

    def hold(self, target: float, seconds: float = 0.0) -> float:
        t0 = time.time()
        value = self.unwrapped
        while True:
            value = self.step(target)
            if time.time() - t0 >= seconds:
                return value
            time.sleep(0.008)

    def ramp(self, direction: int, max_deg: float = 90.0) -> float:
        """以 RATE_DPS 朝 direction 推进，直到位置不动；返回停住时的连续角度（rad）。"""
        cmd = self.unwrapped
        last = self.unwrapped
        last_move = time.time()
        t0 = time.time()
        while abs(self.unwrapped - cmd) < math.radians(max_deg):
            now = time.time()
            cmd += direction * math.radians(RATE_DPS) * 0.01
            actual = self.step(cmd)
            if abs(actual - last) > MOVE_EPS:
                last = actual
                last_move = now
            elif now - last_move > STALL_TIME:
                print(f"    到端：目标还在走，实际 {math.degrees(actual):+.1f}° 已 "
                      f"{STALL_TIME:.1f}s 没动", flush=True)
                return actual
            time.sleep(0.008)
        print(f"    走了 {max_deg:.0f}° 还没到端，按 {max_deg:.0f}° 记", flush=True)
        return self.unwrapped


def main() -> int:
    ctrl = Controller(CHANNEL)
    motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, "rs-00")
    prepare_gripper_motor(motor)     # 不显式切 MIT + 使能，电机只回数据不出力
    try:
        ctrl.enable_all()
    except Exception:
        pass

    # 先用零刚度读真实位置：千万别在不知道位置时用带 kp 的目标（会直接把夹爪拽走）
    seed = Grip(ctrl, motor, 0.0)
    for _ in range(40):
        seed.step(0.0, kp=0.0, kd=0.0)
        time.sleep(0.01)
    start = seed.unwrapped
    grip = Grip(ctrl, motor, seed.pos)
    grip.unwrapped = start
    print(f"起点 {math.degrees(start):+.2f}°（{start:+.4f} rad）  通道 {CHANNEL}", flush=True)
    grip.hold(grip.pos, 0.4)

    print("\n[1/3] 朝负方向推进 …", flush=True)
    low = grip.ramp(-1)
    print(f"  负端 = {math.degrees(low):+.2f}°", flush=True)

    print("\n[2/3] 朝正方向推进 …", flush=True)
    high = grip.ramp(+1)
    print(f"  正端 = {math.degrees(high):+.2f}°", flush=True)

    travel = high - low
    print(f"\n行程 = {math.degrees(travel):.2f}°（{travel:+.4f} rad）")
    if abs(travel) < math.radians(3):
        print("行程太小，判定失败")
        return 1

    rad_per_mm = travel / OPEN_MM
    print(f"按 {OPEN_MM}mm 开口换算：rad_per_mm = {rad_per_mm:.6f}"
          f"（每毫米 {math.degrees(rad_per_mm):.3f}°）")

    print("\n[3/3] 回到起点 …", flush=True)
    grip.hold(start, 0.8)

    if DRY:
        print("\n--dry-run：不写配置")
    else:
        cfg = {
            "enabled": True,
            "model": "rs-00",
            "sign": 1.0,
            "rad_per_mm": round(rad_per_mm, 6),
            "rad_at_zero": round(low, 6),
            "min_rad": round(low, 6),
            "max_rad": round(high, 6),
            "kp": 20.0,
            "kd": 2.0,
        }
        GRIPPER_CONFIG.parent.mkdir(parents=True, exist_ok=True)
        GRIPPER_CONFIG.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\n已写入 {GRIPPER_CONFIG}")
        print(json.dumps(cfg, indent=2, ensure_ascii=False))

    for fn in (ctrl.disable_all, ctrl.shutdown, ctrl.close):
        try:
            fn()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
