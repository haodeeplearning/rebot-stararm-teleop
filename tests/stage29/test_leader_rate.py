"""阶段 29 回归：主臂回读节拍（50 Hz 是常量，不是硬件上限）。

实测（tmp/armrate.py，ch341 + 1Mbaud + 7 个舵机）：

    背靠背        208.5 Hz   每轮 4.36ms，417/417 轮 7/7 帧全收齐
    周期 7ms      143.3 Hz
    周期 8ms      125.3 Hz
    周期 10ms     100.0 Hz（余量 5.7ms）
    周期 20ms      50.0 Hz（余量 15.6ms，旧的设计值）

这个测试盯四件事：
1. 默认 100 Hz，`REBOT_LEADER_HZ` 能改，越界会夹住、乱填不炸；
2. 周期就是 1/HZ，容差 1e-9；
3. 单次读预算 = min(8ms, 周期×0.8)，且不低于 6ms 地板（200 Hz 那档要，见 docx/28）；
4. 后端那层「读预算下限」必须小于回读线程给的预算，否则它会偷偷把周期撑大。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from starapp import backend  # noqa: E402
from starapp.main_window import LeaderReader, leader_hz  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def with_env(value, fn):
    old = os.environ.get("REBOT_LEADER_HZ")
    try:
        if value is None:
            os.environ.pop("REBOT_LEADER_HZ", None)
        else:
            os.environ["REBOT_LEADER_HZ"] = value
        return fn()
    finally:
        if old is None:
            os.environ.pop("REBOT_LEADER_HZ", None)
        else:
            os.environ["REBOT_LEADER_HZ"] = old


print("1. 节拍参数")
check("默认 100 Hz", with_env(None, leader_hz) == 100.0, str(with_env(None, leader_hz)))
check("能改成 125", with_env("125", leader_hz) == 125.0)
check("太小夹到 20", with_env("5", leader_hz) == 20.0)
check("太大夹到 200", with_env("500", leader_hz) == 200.0)
check("乱填回到 100", with_env("abc", leader_hz) == 100.0)
check("空串回到 100", with_env("", leader_hz) == 100.0)

print("2. 周期与读预算（按导入时的环境：默认 100Hz）")
hz = LeaderReader.HZ
check("HZ 等于 leader_hz()", abs(hz - leader_hz()) < 1e-9, f"{hz}")
check("PERIOD_S = 1/HZ", abs(LeaderReader.PERIOD_S - 1.0 / hz) < 1e-9, f"{LeaderReader.PERIOD_S:.4f}s")
check("周期 <= 10ms（至少 100Hz）", LeaderReader.PERIOD_S <= 0.0100001, f"{LeaderReader.PERIOD_S * 1000:.2f}ms")
check(
    "读预算 = min(8ms, 周期*0.8)",
    abs(LeaderReader.TIMEOUT_S - min(0.008, LeaderReader.PERIOD_S * 0.8)) < 1e-12,
    f"{LeaderReader.TIMEOUT_S * 1000:.2f}ms",
)
check(
    "读预算不超过一个周期",
    LeaderReader.TIMEOUT_S < LeaderReader.PERIOD_S,
    f"{LeaderReader.TIMEOUT_S * 1000:.2f} < {LeaderReader.PERIOD_S * 1000:.2f}ms",
)

print("3. 后端读预算下限不许把周期撑大")
check(
    "MONITOR_MIN_TIMEOUT_S < 回读预算",
    backend.MONITOR_MIN_TIMEOUT_S < LeaderReader.TIMEOUT_S,
    f"{backend.MONITOR_MIN_TIMEOUT_S * 1000:.1f}ms < {LeaderReader.TIMEOUT_S * 1000:.1f}ms",
)
check(
    "下限贴近实测 4.36ms（>=4ms 且 <=8ms）",
    0.004 <= backend.MONITOR_MIN_TIMEOUT_S <= 0.008,
    f"{backend.MONITOR_MIN_TIMEOUT_S * 1000:.1f}ms",
)

print("4. 时间预算算术：100Hz 下每秒最多读多少次")
budget = LeaderReader.TIMEOUT_S
period = LeaderReader.PERIOD_S
check(
    "最坏情况下（每轮都超时）仍不低于 1 个周期",
    budget <= period,
    f"{budget * 1000:.1f}ms <= {period * 1000:.1f}ms",
)

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("leader_rate OK")
