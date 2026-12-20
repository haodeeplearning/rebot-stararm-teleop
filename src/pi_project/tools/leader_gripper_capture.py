"""捕捉主臂夹爪的实际行程：连续采 N 秒，打印最小/最大值和轨迹。

用法： ./.venv/bin/python tools/leader_gripper_capture.py [秒数] [端口]
期间请用手把**主臂夹爪**从全合开到全开，来回两次。
"""

from __future__ import annotations

import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.leader import StarArmLeader  # noqa: E402

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
PORT = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyUSB0"

leader = StarArmLeader(PORT)
print(f"开始采样 {SECONDS:.0f} 秒 —— 请把主臂夹爪来回全合 / 全开", flush=True)

samples: list[tuple[float, float]] = []
t0 = time.time()
nxt = t0
last_print = t0
while time.time() - t0 < SECONDS:
    values = leader.read()
    now = time.time()
    if values is not None:
        samples.append((now - t0, values["joint7_left"]))
    if now - last_print >= 2.0:
        last_print = now
        if samples:
            cur = samples[-1][1]
            lo = min(v for _, v in samples)
            hi = max(v for _, v in samples)
            print(f"  t={now - t0:5.1f}s  当前 {cur:+7.2f}°   区间 [{lo:+.2f}, {hi:+.2f}]", flush=True)
    time.sleep(1 / 80.0)

leader.close()

if not samples:
    print("没读到数据")
    raise SystemExit(1)

values = [v for _, v in samples]
lo, hi = min(values), max(values)
print(f"\n采样 {len(samples)} 点")
print(f"主臂夹爪实测区间：{lo:+.2f}° ~ {hi:+.2f}°   跨度 {hi - lo:.2f}°")
print(f"当前程序里假设的是 LEADER_GRIPPER_RANGE = (0.0, 112.7)")
print(f"→ 如果实测跨度只有这个的一半左右，说明主臂这一侧也被截断了")
