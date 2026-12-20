"""阶段 19 回归：从臂「台阶填平」（插值 + 速度前馈）。

用户报的现象：主臂跟随时 reBot 有明显顿挫，像齿轮一样一格一格。
根因是上层 ~50-62Hz 给的是离散台阶，而 200Hz 发送线程照抄台阶、速度项恒 0，
电机每 20ms 用 Kp 踹一脚再被 Kd 刹停（见 docx/19）。

这个测试盯四件事：
1. 200Hz 实际下发的序列里不能再出现「台阶」——老代码每 3 帧里 2 帧位移为 0，
   第 3 帧一次跳满上层台阶；新代码应该几乎每帧都在走小增量；
2. MIT 的速度项不能再恒为 0，且要和位置差分对得上；
3. 插值不许过冲、不许振荡、大跳变要限速、未使能/刚使能时行为和以前一致；
4. 夹爪同一套逻辑。

纯软件：不连 CAN、不连串口，电机用假的。
"""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from app import follower as fw  # noqa: E402
from app.follower import DEG, MOTORS, RAMP_MAX_DPS, SEND_HZ, ReBotFollower  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def near(a: float, b: float, tol: float = 1e-6) -> bool:
    return abs(a - b) <= tol


# ---------------------------------------------------------------- 1. 纯插值行为
print("=" * 72)
print("1. _ramp 纯函数行为")
print("=" * 72)

bot = ReBotFollower()
zero = [0.0] * 7

# 1a 未使能：必须直接对齐（不下发运动）
out = bot._ramp([10.0, 0, 0, 0, 0, 0, 0], 0.005, enabled=False)
check("未使能时直接对齐目标", near(out[0], 10.0, 1e-9), f"got {out[0]:.3f}")
check("未使能时速度保持 0", near(bot._ramp_v[0], 0.0, 1e-12))

# 1b 刚使能那一帧：也必须对齐（第一帧和以前完全一样，绝不自己动）
out = bot._ramp(zero, 0.005, enabled=True)
check("使能首帧对齐（不磨蹭）", all(near(v, 0.0, 1e-9) for v in out))
check("使能后进入插值状态", bot._ramp_ready)

# 1c 台阶响应：0 → 10°
targets = [10.0, 0, 0, 0, 0, 0, 0]
dt = 1.0 / SEND_HZ
poses: list[float] = []
vels: list[float] = []
for _ in range(200):                     # 200 帧 = 1.0 s
    bot._ramp(targets, dt, enabled=True)
    poses.append(bot._ramped[0])
    vels.append(bot._ramp_v[0])

steps = [poses[0]] + [poses[i] - poses[i - 1] for i in range(1, len(poses))]
check("单帧位移远小于台阶本身", max(steps) < 1.2, f"max {max(steps):.3f}° / 台阶 10°")
check("单调逼近（不来回）", all(d >= -1e-9 for d in steps), f"min step {min(steps):.5f}°")
check("不过冲", max(poses) <= 10.0 + 1e-6, f"max pose {max(poses):.4f}°")
check("速度不超限", max(abs(v) for v in vels) <= RAMP_MAX_DPS + 1e-6,
      f"max |v| {max(abs(v) for v in vels):.1f}°/s")
check("速度项非零（这就是以前缺的那一半）", max(abs(v) for v in vels) > 50.0,
      f"max |v| {max(abs(v) for v in vels):.1f}°/s")

# 1d 到位时间：100ms 内小于 1°，200ms 内小于 0.05°
i100, i200 = int(0.10 * SEND_HZ), int(0.20 * SEND_HZ)
check("100ms 时误差 < 1°", abs(10.0 - poses[i100]) < 1.0, f"{abs(10.0 - poses[i100]):.3f}°")
check("200ms 时误差 < 0.05°", abs(10.0 - poses[i200]) < 0.05, f"{abs(10.0 - poses[i200]):.4f}°")
check("末态完全到位", near(poses[-1], 10.0, 0.01), f"{poses[-1]:.4f}°")
check("末态速度归零", abs(vels[-1]) < 1.0, f"{vels[-1]:.3f}°/s")

# 1e 大跳变限速（比如接合/重连那种 200°）
big = ReBotFollower()
big._ramp(zero, dt, enabled=True)
worst = 0.0
for _ in range(400):
    big._ramp([200.0, 0, 0, 0, 0, 0, 0], dt, enabled=True)
    worst = max(worst, big._ramp_v[0])
check("大跳变被限速", worst <= RAMP_MAX_DPS + 1e-6, f"max {worst:.1f}°/s")

# 1f 目标往回拐：不许抖
back = ReBotFollower()
back._ramp(zero, dt, enabled=True)
for _ in range(60):
    back._ramp([30.0, 0, 0, 0, 0, 0, 0], dt, enabled=True)
for _ in range(240):
    back._ramp([10.0, 0, 0, 0, 0, 0, 0], dt, enabled=True)
check("目标回拐后停在 10°（不过冲、不振）", near(back._ramped[0], 10.0, 0.01),
      f"{back._ramped[0]:.4f}°")
check("回拐后速度归零", abs(back._ramp_v[0]) < 0.5, f"{back._ramp_v[0]:.3f}°/s")

# ---------------------------------------------------------------- 2. 200Hz 确定性仿真
print()
print("=" * 72)
print("2. 200Hz 确定性仿真：上层每 3 帧才更新一次目标（= 主臂跟随时序）")
print("=" * 72)

sim = ReBotFollower()
DT = 1.0 / 200.0
FEED_DPS = 60.0
FEED_EVERY = 3                            # 200Hz / 3 ≈ 62Hz，和 Qt 主循环一个节拍
sim._ramp([0.0] * 7, DT, enabled=True)

poses, vels, raw = [], [], []
for k in range(200):                      # 1.0s
    t = k * DT
    tgt = FEED_DPS * min(t, 0.8)          # 0.8s 开始停手
    if k % FEED_EVERY == 0:
        raw.append(tgt)                   # 老代码：每 3 帧才动一次，其余帧原地不动
    sim._ramp([tgt, 0, 0, 0, 0, 0, 0], DT, enabled=True)
    poses.append(sim._ramped[0])
    vels.append(sim._ramp_v[0])

# 老代码的落点序列（每帧都发当前目标，不做插值）：目标是 62Hz 的台阶，
# 于是 200Hz 的发送里 2/3 的帧原地不动、第 3 帧一次跳满
old_pos = [
    FEED_DPS * min((k // FEED_EVERY) * FEED_EVERY * DT, 0.8) for k in range(200)
]
old_steps = [old_pos[i] - old_pos[i - 1] for i in range(1, 200)]
old_still = sum(1 for d in old_steps if abs(d) < 1e-9)
old_jump = max(old_steps)

# 新代码只看「还在走」的那一段（0.8s 停手，200ms 后已经稳住，后面当然是静止的）
move_end = int(0.8 / DT)
new_steps = [poses[i] - poses[i - 1] for i in range(1, move_end)]
new_speed = [d / DT for d in new_steps]

print(f"  老代码：{100 * old_still / len(old_steps):.0f}% 的帧原地不动，"
      f"然后每次跳 {old_jump:.2f}°（199 帧里只有 {len(old_steps) - old_still} 帧在动）")
still_new = sum(1 for d in new_steps if abs(d) < 1e-9)
check("新代码：匀速段没有一帧是「原地不动」的", still_new == 0, f"{still_new} 帧静止")
check("新代码：单帧位移只有台阶的零头", max(new_steps) < old_jump / 2,
      f"max {max(new_steps):.3f}° vs 老代码 {old_jump:.2f}°")

moving = [s for k, s in enumerate(new_speed) if 0.15 < k * DT < 0.75]
check("匀速段速度平坦（±10%）",
      max(moving) < 1.10 * FEED_DPS and min(moving) > 0.90 * FEED_DPS,
      f"{min(moving):.1f}~{max(moving):.1f}°/s（目标 {FEED_DPS:.0f}）")
check("速度项 ≈ 位置差分（前馈对得上）",
      max(abs(v - FEED_DPS) for v in vels[30:150]) < 0.10 * FEED_DPS,
      f"max 偏差 {max(abs(v - FEED_DPS) for v in vels[30:150]):.2f}°/s")
check("停手后 200ms 内追平并停住", abs(poses[-1] - FEED_DPS * 0.8) < 0.05,
      f"末位 {poses[-1]:.3f}° / 目标 {FEED_DPS * 0.8:.3f}°")
print(f"  滞后量：匀速段稳态落后 {FEED_DPS * fw.SMOOTH_TAU_S:.2f}°"
      f"（= 速度 × {fw.SMOOTH_TAU_S * 1000:.0f}ms，这是插值必然的代价）")

# ---------------------------------------------------------------- 3. 真线程冒烟
print()
print("=" * 72)
print("3. 发送线程冒烟：真跑 200Hz 循环，确认没把发送逻辑搞坏")
print("=" * 72)


class FakeMotor:
    def __init__(self) -> None:
        self.frames: list[tuple[float, float, float, float, float, float]] = []

    def send_mit(self, pos, vel, kp, kd, tq) -> None:
        self.frames.append((time.perf_counter(), pos, vel, kp, kd, tq))

    def request_feedback(self) -> None:
        pass

    def get_state(self):
        return None


bot = ReBotFollower()
motors = [FakeMotor() for _ in range(6)]
bot._motors = motors
bot._ctrl = None
bot._enabled = True
bot._connected = True

thread = threading.Thread(target=bot._loop, name="test-follower", daemon=True)
thread.start()
time.sleep(0.08)                          # 让插值先对齐到 0

FEED_DPS = 60.0                           # 主臂以 60°/s 匀速摆
FEED_HZ = 62.0                            # Qt 主循环给的节拍
t_start = time.perf_counter()
t_feed_end = 1.0
t_hold_end = 1.3                          # 停手后再给 0.3s 让插值追平
next_feed = 0.0
target = 0.0
while True:
    t = time.perf_counter() - t_start
    if t >= next_feed:
        target = FEED_DPS * min(t, t_feed_end)
        bot.set_targets_deg([target, 0, 0, 0, 0, 0, 0])
        next_feed += 1.0 / FEED_HZ
    if t > t_hold_end:
        break
    time.sleep(0.001)

bot._stop.set()
thread.join(timeout=2.0)
check("发送线程已退出", not thread.is_alive())

frames = motors[0].frames
span = frames[-1][0] - frames[0][0]
print(f"  收到 {len(frames)} 帧，实测 {len(frames) / span:.0f} Hz"
      f"（Windows 的 sleep 精度只有 ~15ms，板子上会接近 200Hz）")
check("下发频率够高（>100Hz）", len(frames) / span > 100.0, f"{len(frames) / span:.0f} Hz")

times = [f[0] for f in frames]
posed = [math.degrees(f[1]) for f in frames]
vel_deg = [math.degrees(f[2]) for f in frames]

# Windows 的 sleep 精度只有 ~15ms，线程会跑成「一长一短」的突发节奏，
# 所以这里只做冒烟级断言（算法本身由上面第 2 段确定性仿真负责）。
lo, hi = int(0.15 * len(frames)), int(0.78 * len(frames))
deltas = [posed[i] - posed[i - 1] for i in range(lo + 1, hi)]
still = sum(1 for d in deltas if abs(d) < 0.005)
print(f"  「一帧没动」的帧占比 {100 * still / len(deltas):.0f}%")
check("线程里也没有「原地不动」的帧",
      still / len(deltas) < 0.20, f"{100 * still / len(deltas):.0f}%")
check("速度项不再恒为 0",
      sum(1 for v in vel_deg[lo:hi] if abs(v) > 1e-9) > 0.9 * (hi - lo),
      f"{sum(1 for v in vel_deg[lo:hi] if abs(v) > 1e-9)}/{hi - lo} 帧非零")
check("速度项符号与运动方向一致", sum(1 for v in vel_deg[lo:hi] if v > 0) > 0.9 * (hi - lo))

check("kp/kd 保持原样",
      near(frames[0][3], MOTORS[0]["kp"], 1e-9) and near(frames[0][4], MOTORS[0]["kd"], 1e-9))
check("力矩前馈仍是 0（这轮不碰重力补偿）", all(near(f[5], 0.0, 1e-12) for f in frames))

check("停手后追平目标", abs(posed[-1] - target) < 0.5,
      f"末位 {posed[-1]:.2f}° / 目标 {target:.2f}°")
check("停手后速度归零", abs(vel_deg[-1]) < 2.0, f"{vel_deg[-1]:.2f}°/s")

# ---------------------------------------------------------------- 4. 夹爪也跟着插值
print()
print("=" * 72)
print("4. 夹爪：用插值后的角度和速度，不再硬跳")
print("=" * 72)


class FakeGripper:
    def __init__(self) -> None:
        self.frames: list[tuple[float, float, float, float, float]] = []

    def send_mit(self, pos, vel, kp, kd, tq) -> None:
        self.frames.append((pos, vel, kp, kd, tq))


grip = ReBotFollower()
gm = FakeGripper()
grip._gripper_motor = gm
grip._gripper_rad = 2.0                   # 约 114.6°
grip._ramp([0, 0, 0, 0, 0, 0, grip._gripper_rad * DEG], 0.005, enabled=True)
start_deg = grip._ramped[6]
for _ in range(100):
    grip._ramp([0, 0, 0, 0, 0, 0, start_deg + 20.0], 0.005, enabled=True)
    grip._send_gripper(True, grip._ramped[6], grip._ramp_v[6])

pos_deg = [math.degrees(f[0]) for f in gm.frames]
steps_g = [pos_deg[i] - pos_deg[i - 1] for i in range(1, len(pos_deg))]
check("夹爪下发角度是插值后的", near(pos_deg[-1], start_deg + 20.0, 0.1),
      f"{pos_deg[-1]:.2f}° / 目标 {start_deg + 20.0:.2f}°")
check("夹爪单帧不再跳 20°", max(steps_g) < 8.0, f"max {max(steps_g):.2f}°")
check("夹爪速度项非零", any(abs(f[1]) > 1e-6 for f in gm.frames))
check("夹爪 kp/kd 还是配的那套",
      near(gm.frames[0][2], float(grip.gripper_cfg["kp"]), 1e-9))

# 未使能时仍然是零刚度、只回状态
grip._send_gripper(False)
last = gm.frames[-1]
check("未使能：零刚度零力矩",
      near(last[2], 0.0) and near(last[3], 0.0) and near(last[1], 0.0))

# ---------------------------------------------------------------- 5. 常量 sanity
print()
print("=" * 72)
print("5. 参数 sanity")
print("=" * 72)
check("插值时间常数合理（20~80ms）", 0.02 <= fw.SMOOTH_TAU_S <= 0.08,
      f"{fw.SMOOTH_TAU_S * 1000:.0f}ms")
check("速度滤波比位置快", fw.VEL_TAU_S < fw.SMOOTH_TAU_S)
check("六轴限速高于 mapper 的 220°/s（不参与正常跟随）", fw.RAMP_MAX_DPS > 220.0)
check("夹爪限速高于六轴（行程大）", fw.GRIPPER_RAMP_MAX_DPS > fw.RAMP_MAX_DPS)
check("夹爪换算常量没被改动", near(DEG, 180.0 / math.pi, 1e-12))

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("ramp OK")
