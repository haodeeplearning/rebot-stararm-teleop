"""真机点动验证：can1 连接 → 使能 → J1 +1.5° → 读回 → 回原位 → 下使能。

只动 J1，其余五轴目标 = 当前实测位置（不会动）。
用法： ./.venv/bin/python tools/jog_test.py [步长度] [保持秒]
"""

from __future__ import annotations

import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.follower import ReBotFollower  # noqa: E402

STEP = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
HOLD = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0


def show(tag, pos):
    if pos is None:
        print(f"{tag:<14} 位置=None")
        return
    print(f"{tag:<14} " + "  ".join(f"{v:+7.2f}" for v in pos))


f = ReBotFollower()
print("连接 can1 ...", flush=True)
f.connect("can1")
print(f"connected={f.connected} responding={f.responding}")
time.sleep(0.3)

p0 = f.positions_deg()
show("使能前", p0)
if p0 is None:
    raise SystemExit("读不到位置，停")

f.enable()
time.sleep(0.5)
show("使能后", f.positions_deg())
print("torque =", [f"{v:+.2f}" for v in (f.torques() or [])])

target = list(p0)
target[0] += STEP
print(f"\n下发目标：J1 {p0[0]:+.2f} → {target[0]:+.2f}（其余不变）", flush=True)
f.set_targets_deg(target)

t0 = time.time()
while time.time() - t0 < HOLD:
    time.sleep(0.1)
    cur = f.positions_deg()
    if cur:
        print(f"  t={time.time() - t0:4.1f}s  J1={cur[0]:+7.2f}  Δ={cur[0] - p0[0]:+.2f}")

p1 = f.positions_deg()
show("到位后", p1)
if p1:
    print(f"J1 实际走了 {p1[0] - p0[0]:+.2f}°（目标 {STEP:+.2f}°），误差 {(p1[0] - p0[0]) - STEP:+.2f}°")

print("\n回原位 ...", flush=True)
f.set_targets_deg(list(p0))
t0 = time.time()
while time.time() - t0 < HOLD:
    time.sleep(0.1)
p2 = f.positions_deg()
show("回位后", p2)

f.disable()
f.close()
print("已下使能并断开。")
