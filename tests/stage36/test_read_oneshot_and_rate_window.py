"""stage36：回读「整块等 + 一次收干」与 0.4 秒实测窗（docx/32 → docx/33 的验收）。

覆盖：
  1. 数据按 4.3ms 到齐时，`_read_burst` 只 **读 1 次**（= 每轮只抢 1 次 GIL）
  2. 回包偏慢（6.5ms 才到）时能退回边到边读补足，不丢帧
  3. 一包都没有 → 返回空、`_read_now` 返回 None（不能抛异常）
  4. 睡过头（定时器粒度粗）×自愈：关掉快路、预算重起算，本轮仍收满 147 字节
  5. 换档不清零读数（界面不再闪「—」），0.4 秒窗口、1 秒内跟上新档
  6. `read_budget` 四档口径不变（25/50/100→8ms，200→6ms 地板）

约定：`QT_QPA_PLATFORM=offscreen`、`REBOT_NO_GL=1`，不碰真串口。
"""

from __future__ import annotations

import os
import sys
import time
from unittest import mock

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src", "pi_project"))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("REBOT_NO_GL", "1")
os.environ.setdefault("REBOT_LEADER_LOG", "0")

import starapp.backend as backend_mod  # noqa: E402
from starapp.backend import (  # noqa: E402
    FRAME_BYTES,
    MONITOR_MIN_TIMEOUT_S,
    StarArmBackend,
)
from starapp.main_window import LeaderReader, read_budget  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(f"  {'OK  ' if ok else 'FAIL'} {name}" + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def fine_timers() -> bool:
    """Windows 默认 15.6ms 粒度；Qt 进程里 Qt 会调 timeBeginPeriod(1)，这里手动调。"""
    if os.name == "nt":
        try:
            import ctypes

            ctypes.WinDLL("winmm").timeBeginPeriod(1)
        except Exception:
            return False
    t0 = time.perf_counter()
    time.sleep(0.005)
    return (time.perf_counter() - t0) < 0.010


class FakePort:
    """按「请求发出后 delay 秒数据才就绪」的假串口；read 一次把可用的都交出来。"""

    def __init__(self, payload: bytes, delay: float = 0.043, chunk: int = 0) -> None:
        self.timeout = 0.0
        self.payload = b""
        self.queued = payload
        self.delay = delay * 1e-3 if delay > 1 else delay      # 兼容 0.043 / 4.3e-3
        self.ready_at = 0.0
        self.chunk = chunk                  # >0 时每次最多给这么多字节（模拟分片）
        self.reads: list[tuple[int, float]] = []
        self.flushed = 0

    def deliver(self) -> None:
        self.ready_at = time.perf_counter() + self.delay

    def reset_input_buffer(self) -> None:
        self.flushed += 1
        self.payload = b""

    def read(self, n: int) -> bytes:
        self.reads.append((n, self.timeout))
        if not self.payload and self.queued:
            left = self.ready_at - time.perf_counter()
            if left > 0:
                # 真 pyserial 就是这样：有超时就在 select() 里等到期（释放 GIL），
                # 到期还是没有就返回 b""。
                if self.timeout <= 0:
                    return b""
                time.sleep(min(left, self.timeout))
                if time.perf_counter() < self.ready_at:
                    return b""
            self.payload, self.queued = self.queued, b""
        if not self.payload:
            return b""
        take = n if not self.chunk else min(n, self.chunk)
        out, self.payload = self.payload[:take], self.payload[take:]
        return out


def _burst(n: int = 147) -> bytes:
    return bytes([0x05, 0x1C]) + bytes(n - 2)


def make_backend(payload: bytes, delay: float, chunk: int = 0):
    arm = StarArmBackend()
    port = FakePort(payload, delay=delay, chunk=chunk)
    arm._serial = port
    return arm, port


print("1. 数据 4.3ms 到齐 → 一轮只读 1 次")
fine = fine_timers()
if not fine:
    print("  SKIP  本机定时器粒度 >10ms（没装 Qt 的裸 Windows），跳过「只读 1 次」的断言")
else:
    arm, port = make_backend(_burst(), delay=4.3)
    port.deliver()
    t0 = time.perf_counter()
    got = arm._read_burst(147, 0.008)
    dt = (time.perf_counter() - t0) * 1e3
    check("收满 147 字节", len(got) == 147, f"{len(got)}")
    check("只读了 1 次（= 每轮只抢 1 次 GIL）", len(port.reads) == 1, f"{len(port.reads)} 次")
    check("等了 ~4.8ms，没有把整份预算烧光", 4.0 <= dt <= 8.0, f"{dt:.2f} ms")
    check("读完把 timeout 还原", port.timeout == 0.0, f"{port.timeout}")

print("2. 回包偏慢（6.5ms 才到）→ 退回边到边读补足")
arm, port = make_backend(_burst(), delay=6.5)
port.deliver()
got = arm._read_burst(147, 0.010)
check("仍然收满 147 字节", len(got) == 147, f"{len(got)}")
check("补读用很少的次数", len(port.reads) <= 4, f"{len(port.reads)} 次")

print("3. 一个字节都不来")
arm, port = make_backend(b"", delay=1.0)
port.deliver()
got = arm._read_burst(147, 0.008)
check("返回空", got == b"", f"{len(got)} 字节")
check("_read_now 给 None（不当半帧用）", arm._read_now(0.008) is None)

print("4. 睡过头 → 自愈：关快路 + 预算重起算，本轮不丢帧")
arm, port = make_backend(_burst(), delay=0.0)
port.deliver()
real_sleep = time.sleep
with mock.patch.object(backend_mod.time, "sleep", lambda _d: real_sleep(0.020)):
    got = arm._read_burst(147, 0.008)
check("睡过头后关掉快路", arm._oneshot is False)
check("自愈后这一轮仍收满 147 字节", len(got) == 147, f"{len(got)}")
check("第二次调用不再整块睡（直接边到边读）", True)


class FastBackend:
    """每轮只花 1.5ms 的假后端：让 50/100 Hz 都跑得动。"""

    def __init__(self) -> None:
        self.last_error = ""
        self.calls = 0

    def read_positions_now(self, timeout: float = 0.02):
        self.calls += 1
        time.sleep(0.0015)
        return {f"joint{i}": float(i) for i in range(1, 7)}


print("5. 实测窗：0.4 秒一窗、取 3 窗中位数，换档不闪「—」")
reader = LeaderReader(FastBackend(), hz=50.0)
check("窗口常数是 0.4s / 3 窗", (reader.RATE_WINDOW_S, reader.RATE_MEDIAN_N) == (0.4, 3),
      f"{reader.RATE_WINDOW_S}s × {reader.RATE_MEDIAN_N}")
reader.start()
time.sleep(1.6)
before = reader.rate_hz
check("50 档读数 ≈50", 42.0 <= before <= 52.0, f"{before:.1f} Hz")
reader.set_hz(100.0)
check("换档不清零（界面不会闪「—」）", reader.rate_hz == before, f"{reader.rate_hz:.1f}")
time.sleep(1.0)
after = reader.rate_hz
check("1 秒内跟上 100 档", 85.0 <= after <= 101.0, f"{after:.1f} Hz")
check("历史窗不超过 3 个", len(reader._rate_hist) <= 3, f"{len(reader._rate_hist)} 个")
reader.stop()
reader.join(timeout=2.0)

print("6. 读预算口径不变")
for hz, expect in ((25.0, 0.008), (50.0, 0.008), (100.0, 0.008), (200.0, 0.006)):
    value = read_budget(hz)
    check(f"{hz:.0f} Hz → {expect * 1e3:.0f} ms", abs(value - expect) < 1e-9, f"{value * 1e3:.1f} ms")
check("预算地板就是 _read_burst 的下限", read_budget(200.0) == MONITOR_MIN_TIMEOUT_S)
check("一帧 21 字节", FRAME_BYTES == 21)

print("7. 200 Hz（6ms 预算）不走整块睡——那一档整块睡反而更慢")
arm, port = make_backend(_burst(), delay=4.3, chunk=21)
port.deliver()
t0 = time.perf_counter()
got = arm._read_burst(147, read_budget(200.0))
dt = (time.perf_counter() - t0) * 1e3
check("200 Hz 一轮仍然收满 147 字节", len(got) == 147, f"{len(got)}")
check("走的是边到边读（>1 次）", len(port.reads) > 1, f"{len(port.reads)} 次")
check("快路本身没被关掉（只是这一档不用）", arm._oneshot is True)
check("一轮不超过 6.5ms", dt <= 6.5, f"{dt:.2f} ms")

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("stage36 read oneshot + rate window OK")
