"""CAN 发送基准：测「一帧写进 socket」到底要多久（不碰任何电机）。

只用标准库，直接往 can0 发 **不存在的 ID 0x7FF**（没有任何节点会响应它的内容，
电机只会照常回 ACK）。用途：判断 200Hz × 7 帧到底能不能喂得动这个 USB-CAN。

用法（Jetson 上）：.venv/bin/python tools/diag/can_bench.py [帧数] [间隔ms]
"""

from __future__ import annotations

import socket
import statistics
import struct
import sys
import time

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000

frames = int(sys.argv[1]) if len(sys.argv) > 1 else 2000
gap_ms = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind(("can0",))
sock.settimeout(0.05)

frame = struct.pack("=IB3x8s", 0x7FF, 8, b"\x00" * 8)

# 预热，让驱动把队列/URB 都建起来
for _ in range(50):
    sock.send(frame)

times: list[float] = []
t_all0 = time.perf_counter()
for _ in range(frames):
    t0 = time.perf_counter()
    sock.send(frame)
    times.append((time.perf_counter() - t0) * 1000.0)
    if gap_ms > 0:
        time.sleep(gap_ms / 1000.0)
total = time.perf_counter() - t_all0

ordered = sorted(times)
p = lambda q: ordered[min(len(ordered) - 1, int(q * len(ordered)))]  # noqa: E731
print(f"发了 {frames} 帧，总耗时 {total:.3f}s → 实际 {frames / total:.0f} 帧/秒")
print(f"单帧 send() 耗时：mean {statistics.fmean(times):.3f} ms  "
      f"p50 {p(0.5):.3f}  p95 {p(0.95):.3f}  p99 {p(0.99):.3f}  max {max(times):.3f} ms")
print(f"换算：7 帧/拍 → 一拍要 {7 * statistics.fmean(times):.2f} ms；"
      f"200Hz 的预算是 5.00 ms")
sock.close()
