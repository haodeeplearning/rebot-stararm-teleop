"""主臂串口读数体检：打开端口 → 连读 2 秒 → 打印角度与帧率 → 关闭。

用法： ./.venv/bin/python tools/leader_check.py [端口] [秒数]
默认端口自动取 /dev/ttyUSB0。
"""

from __future__ import annotations

import sys
import time

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])

from app.leader import JOINTS, StarArmLeader  # noqa: E402

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0

print(f"打开 {port} ...", flush=True)
t0 = time.perf_counter()
leader = StarArmLeader(port)
print(f"打开耗时 {time.perf_counter() - t0:.2f}s，模式={leader.mode}", flush=True)

frames = 0
last = None
fails = 0
t0 = time.perf_counter()
while time.perf_counter() - t0 < seconds:
    values = leader.read()
    if values is None:
        fails += 1
    else:
        frames += 1
        last = values
    time.sleep(1.0 / 80.0)

dt = time.perf_counter() - t0
if last is None:
    print(f"读不到角度：失败 {fails} 次 / {frames} 次成功")
else:
    print(f"成功 {frames} 帧，失败 {fails} 次，{frames / dt:.1f} 帧/秒")
    print("  " + "  ".join(f"{j[-1]}:{last[j]:+7.1f}" for j in JOINTS if j != "joint7_left"))
    print(f"  夹爪:{last['joint7_left']:+7.1f}°")
    print(f"温度(°C) = {leader.temperatures()}")

leader.close()
print("已关闭。")
