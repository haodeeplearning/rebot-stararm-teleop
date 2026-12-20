"""阶段 19b：诊断录制器（只读，不许影响控制）。

用来判断「力矩来回震荡」到底是目标台阶、闭环自激、还是反馈被抽稀的混叠：
按发送线程的真节拍把 指令 / 实际 / 力矩 / 反馈序号 落成 CSV。

这里只验三件事：
1. CSV 列数、表头、行数对得上；
2. 电机没有 get_state_snapshot（老版 motorbridge）时能退回 get_state；
3. 录制出任何问题都只停录制，**不许**把异常抛回发送线程。
"""

from __future__ import annotations

import os
import sys
import tempfile
import threading
import time
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from app import follower as fw  # noqa: E402
from app.follower import DEG, ReBotFollower  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def flush_trace(bot) -> None:
    """录制是带缓冲的，读文件前先刷一下。"""
    fp = getattr(bot, "_trace_fp", None)
    if fp is not None:
        fp.flush()


class _State:
    def __init__(self, pos_rad: float, vel_rad: float, torq: float) -> None:
        self.pos = pos_rad
        self.vel = vel_rad
        self.torq = torq


class _Snap:
    def __init__(self, state, seq: int) -> None:
        self.state = state
        self.feedback_sequence = seq
        self.feedback_age_s = 0.001


class SnapMotor:
    """带 get_state_snapshot 的电机（新版 motorbridge）。"""

    def __init__(self, index: int) -> None:
        self.index = index
        self.seq = 0

    def send_mit(self, pos, vel, kp, kd, tq) -> None:
        self.seq += 1

    def get_state_snapshot(self):
        return _Snap(_State(0.1 * self.index, 0.0, 0.5 + 0.1 * self.index), self.seq)

    def get_state(self):
        return _State(0.1 * self.index, 0.0, 0.5)


class PlainMotor:
    """只有 get_state 的电机（老版 motorbridge）。"""

    def send_mit(self, pos, vel, kp, kd, tq) -> None:
        pass

    def get_state(self):
        return _State(0.25, 0.02, 1.25)


print("=" * 72)
print("1. CSV 结构")
print("=" * 72)

tmpdir = Path(tempfile.mkdtemp(prefix="rebot_trace_"))
csv_path = tmpdir / "torque.csv"
fw.TRACE_PATH = str(csv_path)
fw.TRACE_FAST_POLL = False
fw.TRACE_MAX_ROWS = 500

bot = ReBotFollower()
bot._motors = [SnapMotor(i) for i in range(6)]
bot._trace_done = False
cmds = [10.0, 20.0, 30.0, -10.0, -20.0, 0.5]
for i in range(7):
    bot._ramp_v = [0.1 * (i + 1)] * 7
    bot._trace_tick(0.005, True, cmds)
if bot._trace_fp is not None:
    bot._trace_fp.flush()

lines = csv_path.read_text(encoding="utf-8").strip().splitlines()
header = lines[0].split(",")
rows = [line.split(",") for line in lines[1:]]
print(f"  文件 {csv_path.name}: {len(lines)} 行，表头 {len(header)} 列，数据 {len(rows)} 行")

check("表头列数 = 4 + 6×6", len(header) == 4 + 6 * 6, f"{len(header)} 列")
check("表头字段名对", header[:4] == ["t", "dt_ms", "enabled", "holding"]
      and header[4] == "d1" and header[-1] == "seq6", str(header[:5]))
check("数据行数 = 调用次数", len(rows) == 7, f"{len(rows)} 行")
check("每行列数一致", all(len(r) == len(header) for r in rows))
check("指令列写的是插值后的角", rows[0][4] == "10.000", rows[0][4])
check("实际角按度输出", abs(float(rows[0][6]) - 0.0) < 1e-6, rows[0][6])
check("力矩列有值", abs(float(rows[0][8]) - 0.5) < 1e-6, rows[0][8])
check("反馈序号是整数", all(r[9].lstrip("-").isdigit() for r in rows), rows[-1][9])
check("dt 列是毫秒", abs(float(rows[0][1]) - 5.0) < 0.01, rows[0][1])

print()
print("=" * 72)
print("2. 老版 motorbridge（没有 get_state_snapshot）")
print("=" * 72)

fw.TRACE_MAX_ROWS = 500
bot2 = ReBotFollower()
bot2._motors = [PlainMotor() for _ in range(6)]
bot2._trace_done = False
bot2._ramp_v = [0.0] * 7
csv_path.write_text("", encoding="utf-8")
bot2._trace_tick(0.005, True, [0.0] * 6)
flush_trace(bot2)
lines = csv_path.read_text(encoding="utf-8").strip().splitlines()
rows = [line.split(",") for line in lines[1:]]
check("退回 get_state 也能录", len(rows) == 1, f"{len(rows)} 行")
check("退回时力矩仍然正确", abs(float(rows[0][8]) - 1.25) < 1e-6, rows[0][8])
check("退回时序号写 -1", rows[0][9] == "-1", rows[0][9])

print()
print("=" * 72)
print("3. 录制出错只能停录制，不许影响控制")
print("=" * 72)

fw.TRACE_PATH = str(tmpdir / "no_such_dir" / "x.csv")   # 打不开
bot3 = ReBotFollower()
bot3._motors = [SnapMotor(i) for i in range(6)]
bot3._trace_done = False
bot3._ramp_v = [0.0] * 7
try:
    bot3._trace_tick(0.005, True, [0.0] * 6)
    raised = False
except Exception as exc:            # noqa: BLE001
    raised = True
    print(f"  抛异常了：{exc}")
check("打不开文件不抛异常", not raised)
check("出错后自动停录制", bot3._trace_done)

print()
print("=" * 72)
print("4. 录制开着时发送线程照常发帧")
print("=" * 72)

fw.TRACE_PATH = str(csv_path)
csv_path.write_text("", encoding="utf-8")
fw.TRACE_MAX_ROWS = 2000
bot4 = ReBotFollower()
motors = [SnapMotor(i) for i in range(6)]
bot4._motors = motors
bot4._ctrl = None
bot4._enabled = True
bot4._connected = True
bot4._trace_done = False
thread = threading.Thread(target=bot4._loop, daemon=True)
thread.start()
time.sleep(0.3)
bot4._stop.set()
thread.join(timeout=2.0)
flush_trace(bot4)
n_rows = len(csv_path.read_text(encoding="utf-8").strip().splitlines()) - 1
sent = motors[0].seq
print(f"  发送 {sent} 帧，录了 {n_rows} 行")
check("线程已退出", not thread.is_alive())
check("录制行数和发送帧数同量级", abs(n_rows - sent) <= 2, f"{n_rows} vs {sent}")
check("录制不影响发帧", sent > 5, f"{sent} 帧")

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("trace OK")
