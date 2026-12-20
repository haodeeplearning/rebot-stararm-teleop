import statistics
import sys
import time

import serial
from fashionstar_uart_sdk import UartServoManager

PORT = "/dev/ttyUSB0"
IDS = [0, 1, 2, 3, 4, 5, 6]

s = serial.Serial(PORT, 1_000_000, timeout=0, parity=serial.PARITY_NONE,
                  stopbits=1, bytesize=8)
m = UartServoManager(s)

# 采样 120 次，统计每次监控读取的耗时
times = []
missing = []
values = {i: [] for i in IDS}

for _ in range(120):
    t0 = time.perf_counter()
    m.send_sync_servo_monitor(IDS)
    dt = (time.perf_counter() - t0) * 1000
    times.append(dt)
    count = 0
    for i in IDS:
        v = m.servos[i].angle_monitor
        if v is None:
            missing.append(i)
        else:
            count += 1
            values[i].append(v)
    time.sleep(0.005)

s.close()

print(f"读取 {len(times)} 次")
print(f"耗时 ms: min={min(times):.1f} avg={statistics.mean(times):.1f} max={max(times):.1f}")
print(f"等效速率: {1000/statistics.mean(times):.1f} Hz（不含 sleep）")
print(f"缺失次数: {len(missing)}（按舵机: {sorted(set(missing))}）")
for i in IDS:
    v = values[i]
    if v:
        print(f"  ID{i}: 样本 {len(v)}  首值 {v[0]:.1f}  末值 {v[-1]:.1f}  变化 {max(v)-min(v):.2f}")
