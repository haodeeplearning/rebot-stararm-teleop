"""阶段 22：主臂回读线程（把阻塞串口读搬出 GUI 线程）。

只验「读取链路」，不碰控制：
1. 快照语义：读端拿到的永远是**同一帧的完整角度 + 时间戳**，不会半更新；
2. 节拍：线程按 PERIOD_S 跑，A 秒表记在这个线程里，E 记单次读耗时；
3. 失败不致命：读返回 None 时不覆盖旧快照、不抛异常、下一轮继续；
4. 有效新值率 F：值没变就不记，变了才记一次间隔；
5. stop() 能干净退出，不留僵尸线程；
6. `_poll_real()` 不再碰串口（用假 backend 断言：调用 _poll_real 期间读取次数不变）。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

os.environ["PROBE"] = "1"
os.environ["PROBE_OUT"] = str(Path(os.environ["TEMP"]) / "stage22_probe.txt")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

import probe  # noqa: E402
from starapp.main_window import LeaderReader  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def reset_meters() -> None:
    for name in probe.NAMES:
        meter = probe._meters[name]
        with meter.lock:
            meter.samples.clear()
            meter.count = 0
        meter.last = None
        probe._reported[name] = 0


class FakeBackend:
    """假后端：按帧号返回整帧角度（每个值里都带帧号，能查半更新）。"""

    def __init__(self, fail_after: int | None = None, hold_frames: int = 0) -> None:
        self.calls = 0
        self.fail_after = fail_after
        self.hold_frames = hold_frames      # 前 N 帧值不变（模拟固件没更新）
        self.last_error = ""
        self.enabled = False        # _poll_real 会看这个：未使能时走快照
        self.lock = threading.Lock()

    def read_positions_now(self, timeout: float = 0.02):
        with self.lock:
            self.calls += 1
            n = self.calls
        if self.fail_after is not None and n > self.fail_after:
            return None
        frame = 0 if n <= self.hold_frames else n
        return {f"joint{i}": float(frame) for i in range(1, 8)}


# ---------------------------------------------------------------- 1. 快照语义
print("=" * 72)
print("1. 快照：同一帧、完整、带时间戳")
print("=" * 72)

reset_meters()
fake = FakeBackend()
reader = LeaderReader(fake)
reader.start()
seen = []
deadline = time.perf_counter() + 0.4
while time.perf_counter() < deadline:
    snap = reader.snapshot()
    if snap is not None:
        seen.append(snap)
    time.sleep(0.003)
reader.stop()
reader.join(timeout=2.0)

check("线程已退出（无僵尸）", not reader.is_alive())
check("拿到了快照", bool(seen), f"{len(seen)} 次")
if seen:
    stamp, angles = seen[-1]
    check("快照是 (时间戳, 角度) 二元组", isinstance(stamp, float) and isinstance(angles, dict))
    check("7 个关节都在（整帧）", len(angles) == 7, str(sorted(angles)))
    frames = {int(v) for v in angles.values()}
    check("同一帧里所有值帧号一致（没读到半更新）", len(frames) == 1, str(frames))
check("时间戳是单调递增的 perf_counter", all(
    seen[i][0] <= seen[i + 1][0] for i in range(len(seen) - 1)) if len(seen) > 1 else True)
check("A 秒表记到了回读节拍", probe._meters["A_poll_real"].count > 5,
      str(probe._meters["A_poll_real"].count))
check("E 秒表记到了串口读耗时", probe._meters["E_serial_read"].count > 5,
      str(probe._meters["E_serial_read"].count))

# ---------------------------------------------------------------- 2. 节拍
print()
print("=" * 72)
print("2. 节拍与读耗时")
print("=" * 72)

reset_meters()
fake = FakeBackend()
reader = LeaderReader(fake)
reader.start()
time.sleep(0.6)
reader.stop()
reader.join(timeout=2.0)
a = probe.snapshot().get("A_poll_real")
e = probe.snapshot().get("E_serial_read")
check("A 有统计", a is not None, "")
check("回读节拍接近 50 Hz（20ms ±60%）",
      a is not None and 12.0 <= a["mean"] <= 32.0, f"{a['mean']:.2f}ms" if a else "")
check("E 有统计", e is not None, "")
check("E（单次读）小于 A（整轮）",
      a is not None and e is not None and e["mean"] <= a["mean"],
      f"E {e['mean']:.2f}ms vs A {a['mean']:.2f}ms" if a and e else "")

# ---------------------------------------------------------------- 3. 读失败
print()
print("=" * 72)
print("3. 读失败：不覆盖旧快照、不抛异常")
print("=" * 72)

reset_meters()
fake = FakeBackend(fail_after=3)
reader = LeaderReader(fake)
reader.start()
time.sleep(0.35)
reader.stop()
reader.join(timeout=2.0)
snap = reader.snapshot()
check("失败后仍有快照（保留最后一帧好数据）", snap is not None)
check("失败后线程照常退出", not reader.is_alive())
check("调用次数 > 3（失败后还在重试）", fake.calls > 3, f"{fake.calls} 次")
if snap is not None:
    check("保留的是第 3 帧", int(list(snap[1].values())[0]) == 3,
          str(int(list(snap[1].values())[0])))

# ---------------------------------------------------------------- 4. 有效新值率
print()
print("=" * 72)
print("4. 有效新值率 F：值不变就不记")
print("=" * 72)

reset_meters()
fake = FakeBackend(hold_frames=5)          # 前 5 帧值不变
reader = LeaderReader(fake)
reader.start()
time.sleep(0.5)
reader.stop()
reader.join(timeout=2.0)
f_st = probe.snapshot().get("F_new_value")
a_st = probe.snapshot().get("A_poll_real")
check("F 有统计", f_st is not None, "")
check("F 的 count 明显少于 A（值没变不算新值）",
      f_st is not None and a_st is not None and f_st["count"] < a_st["count"] * 0.9,
      f"F {f_st['count']} vs A {a_st['count']}" if f_st and a_st else "")
check("F 的间隔比 A 长", f_st is not None and a_st is not None and f_st["mean"] >= a_st["mean"] * 0.9,
      f"F {f_st['mean']:.1f}ms vs A {a_st['mean']:.1f}ms" if f_st and a_st else "")

# ---------------------------------------------------------------- 5. _poll_real 不碰串口
print()
print("=" * 72)
print("5. _poll_real() 不再读串口")
print("=" * 72)


class StubWindow:
    """只借用 _poll_real 的方法：把窗口对象需要的东西都塞进来。"""

    from starapp.main_window import MainWindow as _W

    _poll_real = _W._poll_real
    leader_snapshot = _W.leader_snapshot

    def __init__(self, backend) -> None:
        self.backend = backend
        self._leader_reader = None
        self._last_fb_t = 0.0


stub = StubWindow(fake)
fake2 = FakeBackend()
stub._leader_reader = LeaderReader(fake2)
stub._leader_reader.start()
time.sleep(0.15)
before = fake2.calls
for _ in range(20):
    try:
        stub._poll_real()      # 过了取快照那一段就会撞到 UI 相关属性，这里不管
    except AttributeError:
        pass
after = fake2.calls
stub._leader_reader.stop()
stub._leader_reader.join(timeout=2.0)
check("_poll_real 调用 20 次，串口读次数没跟着涨", after - before <= 1,
      f"读 {after - before} 次")
check("_poll_real 用的是快照时间戳", stub._last_fb_t > 0.0)

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("leader_reader OK")
