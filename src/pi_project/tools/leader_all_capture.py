"""主臂 7 轴全量捕捉：每 2 秒打印一次全部轴，用来确认「夹爪那根轴到底动不动」。

用法： ./.venv/bin/python tools/leader_all_capture.py [秒数] [端口]
期间请把**主臂的夹爪**（最前面那个小夹子）来回全合 / 全开。
"""

from __future__ import annotations

import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.leader import JOINTS, StarArmLeader  # noqa: E402

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
PORT = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyUSB0"

leader = StarArmLeader(PORT)
print(f"模式={leader.mode}  采样 {SECONDS:.0f} 秒", flush=True)
print("请把主臂最前面的小夹子来回全合 / 全开几遍\n", flush=True)

samples: dict[str, list[float]] = {joint: [] for joint in JOINTS}
t0 = time.time()
last_print = 0.0
while time.time() - t0 < SECONDS:
    values = leader.read()
    now = time.time()
    if values is not None:
        for joint in JOINTS:
            samples[joint].append(values[joint])
    if now - t0 - last_print >= 2.0:
        last_print = now - t0
        row = "  ".join(f"{j[-1]}:{values[j]:+7.1f}" if values else f"{j[-1]}:--" for j in JOINTS)
        print(f"t={now - t0:5.1f}s  {row}", flush=True)
    time.sleep(1 / 50.0)

print(f"\n{'轴':<14}{'最小':>9}{'最大':>9}{'跨度':>9}")
for joint in JOINTS:
    data = samples[joint]
    if not data:
        print(f"{joint:<14}{'无数据':>9}")
        continue
    lo, hi = min(data), max(data)
    print(f"{joint:<14}{lo:+9.2f}{hi:+9.2f}{hi - lo:9.2f}")

leader.close()
