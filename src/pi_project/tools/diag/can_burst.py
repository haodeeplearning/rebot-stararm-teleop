"""CAN 发送基准：模拟从臂「一拍连发 7 帧、每 5ms 一拍」的真实节奏。

只用标准库，ID 用 0x7FF（不存在，电机只回 ACK、不会动）。
用途：判断 H（发送本身 3.4ms/拍）到底是**驱动队列满了**还是**抢 GIL**——
单线程跑同样的节奏，没有别的线程争 GIL。

用法（Jetson 上）：.venv/bin/python tools/diag/can_burst.py [拍数] [每拍帧数] [周期ms]
"""

from __future__ import annotations

import socket
import statistics
import struct
import sys
import time

ticks = int(sys.argv[1]) if len(sys.argv) > 1 else 400
per_tick = int(sys.argv[2]) if len(sys.argv) > 2 else 7
period_ms = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind(("can0",))
sock.settimeout(0.05)
frame = struct.pack("=IB3x8s", 0x7FF, 8, b"\x00" * 8)

for _ in range(20):
    sock.send(frame)
time.sleep(0.05)

bursts: list[float] = []
errs = 0
next_tick = time.perf_counter()
t_all0 = next_tick
for _ in range(ticks):
    next_tick += period_ms / 1000.0
    t0 = time.perf_counter()
    for _ in range(per_tick):
        try:
            sock.send(frame)
        except OSError:
            errs += 1
    bursts.append((time.perf_counter() - t0) * 1000.0)
    sleep_for = next_tick - time.perf_counter()
    if sleep_for > 0:
        time.sleep(sleep_for)
    else:
        next_tick = time.perf_counter()
total = time.perf_counter() - t_all0

ordered = sorted(bursts)
p = lambda q: ordered[min(len(ordered) - 1, int(q * len(ordered)))]  # noqa: E731
print(f"{ticks} 拍 × {per_tick} 帧，周期 {period_ms}ms，总耗时 {total:.2f}s "
      f"→ 实际 {ticks * per_tick / total:.0f} 帧/秒，ENOBUFS {errs} 次")
print(f"每拍「连发 {per_tick} 帧」耗时：mean {statistics.fmean(bursts):.3f} ms  "
      f"p50 {p(0.5):.3f}  p95 {p(0.95):.3f}  p99 {p(0.99):.3f}  max {max(bursts):.3f} ms")
sock.close()
