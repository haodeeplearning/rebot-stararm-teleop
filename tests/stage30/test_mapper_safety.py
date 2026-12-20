"""阶段 30 回归：主臂 ±180 折返点展开 + 下发前强制限幅（从臂失控的修复）。

事故回顾（2026-12-07，docx/24）：unified 这条链路把 backend 归一化后的 ±180 角度
直接喂给 `Mapper`，`Mapper` 却假设「已经展开」。主臂 J2 抬到 180° 翻成 -180° 时，
delta 变成 -360°，从臂目标以 220°/s 朝反方向冲，48V 的臂从空中砸下来。

这个测试盯六件事：
1. J2 抬过 180°：目标**不许反向**，必须平滑顶在 177.9°（179.9 - 2°）；
2. J3 压过 -180°：同上（注意 J3 是反向轴，sign=-1）；
3. J6 两端都会翻：两个方向都验；
4. 六轴逐个驱到远超出行程：目标永远落在 [极限+2, 极限-2] 内，一帧都不许越；
5. 单拍跳变 > 90°：整拍丢弃（目标保持），并记进 glitches，下一拍还能继续跟；
6. 正常 1:1 跟随不受影响（别把安全逻辑做成跟随逻辑的破坏）。

另外验：接合瞬间如果从臂正贴着极限，第一拍就把目标收回安全区间。
"""

from __future__ import annotations

import sys
from pathlib import Path

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from app.mapper import (  # noqa: E402
    FOLLOWER_LIMITS,
    GLITCH_DEG,
    JOINTS,
    LIMIT_MARGIN_DEG,
    Mapper,
    safe_range,
)

DT = 0.01
SPEED = 220.0
MAX_STEP = SPEED * DT

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def drive(joint: str, leader0: float, follower0: float, values: list[float]):
    """把一串主臂读数喂给 Mapper，返回 (mapper, [(主臂, 目标, 位移, 钳位, 坏帧)])。"""
    m = Mapper(max_speed=SPEED)
    start = {j: 0.0 for j in JOINTS}
    start[joint] = leader0
    follow = {j: 0.0 for j in JOINTS}
    follow[joint] = follower0
    m.engage(start, follow)
    prev = m._target[joint]
    out = []
    for value in values:
        leader = {j: 0.0 for j in JOINTS}
        leader[joint] = value
        target = m.step(leader, DT)[joint]
        out.append((value, target, target - prev, joint in m.clamped, joint in m.glitches))
        prev = target
    return m, out


def show(rows) -> None:
    for value, target, step, clamped, glitch in rows:
        print(
            f"     主臂 {value:>8.1f}°  目标 {target:>8.1f}°  位移 {step:>+6.3f}°"
            + ("  [钳位]" if clamped else "")
            + ("  [坏帧丢弃]" if glitch else "")
        )


# ---------------------------------------------------------------- 0. 常量
print("0. 常量")
check("安全余量就是 2°", LIMIT_MARGIN_DEG == 2.0, f"{LIMIT_MARGIN_DEG}")
check("防呆阈值 90°", GLITCH_DEG == 90.0, f"{GLITCH_DEG}")
for joint in JOINTS:
    lo, hi = FOLLOWER_LIMITS[joint]
    slo, shi = safe_range(joint)
    check(
        f"{joint} 安全区间 = 极限内收 2°",
        abs(slo - (lo + 2)) < 1e-9 and abs(shi - (hi - 2)) < 1e-9,
        f"[{slo:.1f}, {shi:.1f}]  (极限 [{lo:.1f}, {hi:.1f}])",
    )

# ------------------------------------------------------- 1. J2 抬过 180° 折返点
print("\n1. J2 抬过 180°（事故复现的那条路径）")
m, rows = drive("joint2", 175.0, 175.0, [177.0, 179.0, 179.9, -180.0, -179.0, -178.0, 178.0, 179.5])
show(rows)
slo, shi = safe_range("joint2")
targets = [r[1] for r in rows]
steps = [r[2] for r in rows]
check("目标从不反向掉头", min(targets) >= 175.0 - 1e-9, f"min={min(targets):.1f}")
check("目标顶在 177.9 而不是被拉到 0", abs(max(targets) - shi) < 1e-6, f"max={max(targets):.1f}")
check("每拍位移不超过限速", max(abs(s) for s in steps) <= MAX_STEP + 1e-9, f"{max(abs(s) for s in steps):.3f}°")
check("没有一拍被当成坏帧丢掉", not any(r[4] for r in rows))

# ------------------------------------------------------ 2. J3 压过 -180° 折返点
print("\n2. J3 压过 -180°（反向轴 sign=-1：主臂 -170° ↔ 从臂 +170°）")
m, rows = drive("joint3", -170.0, 170.0, [-172.0, -176.0, -179.0, -179.9, 180.0, 179.5, 179.0])
show(rows)
targets = [r[1] for r in rows]
slo, shi = safe_range("joint3")
check("目标单调向上、从不反向", all(b >= a - 1e-9 for a, b in zip(targets, targets[1:])), f"{[round(t, 1) for t in targets]}")
check("目标停在 177.9 上限", abs(max(targets) - shi) < 1e-6, f"max={max(targets):.1f}")

# --------------------------------------------------------- 3. J6 两端都会翻
print("\n3. J6（±179.9，两端都在折返点上）")
m, rows = drive("joint6", 170.0, 170.0, [172.0, 176.0, 179.9, -180.0, -179.5])
print("     +180 端：")
show(rows)
targets = [r[1] for r in rows]
check("J6 +180 端顶在 +177.9", abs(max(targets) - 177.9) < 1e-6, f"max={max(targets):.1f}")
check("J6 +180 端没有反向", min(targets) >= 170.0 - 1e-9, f"min={min(targets):.1f}")

m, rows = drive("joint6", -170.0, -170.0, [-172.0, -176.0, -179.9, 180.0, 179.5])
print("     -180 端：")
show(rows)
targets = [r[1] for r in rows]
check("J6 -180 端顶在 -177.9", abs(min(targets) + 177.9) < 1e-6, f"min={min(targets):.1f}")
check("J6 -180 端没有反向", max(targets) <= -170.0 + 1e-9, f"max={max(targets):.1f}")

# --------------------------------------------- 4. 六轴逐个驱到远超出行程
print("\n4. 六轴各从中间位置驱到 ±1000°（远超行程）：一帧都不许越界")
for joint in JOINTS:
    slo, shi = safe_range(joint)
    mid = (slo + shi) / 2.0
    for direction in (1, -1):
        m, rows = drive(joint, mid, mid, [mid + direction * 40.0 * k for k in range(1, 26)])
        targets = [r[1] for r in rows]
        inside = all(slo - 1e-9 <= t <= shi + 1e-9 for t in targets)
        check(
            f"{joint} 朝 {'+' if direction > 0 else '-'} 方向冲：全程在 [{slo:.1f}, {shi:.1f}] 内",
            inside,
            f"实际 [{min(targets):.1f}, {max(targets):.1f}]",
        )

# ------------------------------------------------------------- 5. 坏帧丢弃
print("\n5. 单拍跳变 > 90°：整拍丢弃，目标保持，下一拍能继续跟")
m = Mapper(max_speed=SPEED)
start = {j: 0.0 for j in JOINTS}
start["joint1"] = 10.0
follow = {j: 0.0 for j in JOINTS}
follow["joint1"] = 10.0
m.engage(start, follow)
before = m.step({**{j: 0.0 for j in JOINTS}, "joint1": 12.0}, DT)["joint1"]
bad = {**{j: 0.0 for j in JOINTS}, "joint1": 200.0}      # 10 → 200：展开后 -170°
after = m.step(bad, DT)["joint1"]
check("坏帧这一拍目标不动", abs(after - before) < 1e-9, f"{before:.2f} → {after:.2f}")
check("记进 glitches", "joint1" in m.glitches, str(sorted(m.glitches)))
recovered = m.step({**{j: 0.0 for j in JOINTS}, "joint1": 12.5}, DT)["joint1"]
check("下一拍恢复跟随（12.0 → 12.5）", abs(recovered - 12.5) < 1e-6, f"{recovered:.2f}")

# --------------------------------------------------------- 6. 正常跟随没被搞坏
print("\n6. 中间行程的 1:1 跟随保持不变")
m, rows = drive("joint2", 90.0, 90.0, [92.0, 94.0, 96.0, 98.0])
deltas = [r[1] - r[0] for r in rows]
check("1:1 跟随（目标-主臂 ≈ 0）", all(abs(d) < 1e-6 for d in deltas), f"{[round(d, 3) for d in deltas]}")
check("每拍位移 = 主臂位移", all(abs(r[2] - 2.0) < 1e-6 for r in rows), f"{[round(r[2], 3) for r in rows]}")

# ------------------------------------------------- 7. 接合时贴着极限要先收回
print("\n7. 接合时从臂正贴着极限（179.5°）")
m = Mapper(max_speed=SPEED)
start = {j: 0.0 for j in JOINTS}
start["joint2"] = 179.5
follow = {j: 0.0 for j in JOINTS}
follow["joint2"] = 179.5
m.engage(start, follow)
first = m.step({**{j: 0.0 for j in JOINTS}, "joint2": 179.5}, DT)["joint2"]
slo, shi = safe_range("joint2")
check("第一拍目标已收进安全区间", slo <= first <= shi, f"{first:.2f}°")

# --------------------------------------- 8. 在 180° 上来回摩擦（验收动作）
print("\n8. 在 180° 附近快速来回摩擦 3 秒（验收动作）")
rub = [178.0, 179.9, -180.0, -179.5, 179.8, -179.9, 179.9, -180.0] * 40
m, rows = drive("joint2", 176.0, 176.0, rub[:300])
targets = [r[1] for r in rows]
steps = [r[2] for r in rows]
slo, shi = safe_range("joint2")
check("摩擦过程中目标从不反向暴冲", min(targets) >= 176.0 - 1e-9, f"min={min(targets):.1f}")
check("目标稳在 177.9 上限", abs(max(targets) - shi) < 1e-6, f"max={max(targets):.1f}")
check("每拍位移都在限速内", max(abs(s) for s in steps) <= MAX_STEP + 1e-9, f"{max(abs(s) for s in steps):.3f}°")
check("没有坏帧误判", not any(r[4] for r in rows))

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("mapper_safety OK")
