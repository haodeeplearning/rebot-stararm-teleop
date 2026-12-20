"""阶段 34 回归：主臂回读节拍实验台（25/50/100/200）+ 按上下使能存力矩图。

盯四件事：
1. 节拍四档可选，越界夹住；`leader_hz()` 上限从 160 提到 200；
2. `LeaderReader.set_hz()` 能热改，周期/读预算当场跟着变，且 200 Hz 那档
   读预算不会掉到实测 4.36ms 以下（否则每轮都读成半帧，跟随会断）；
3. `_start_leader_reader()` 连上时按界面选的那档起线程（重连不悄悄回默认）；
4. `TorqueSession` 按一次上下使能攒一段、存一张 PNG，统计值算得对。
"""

from __future__ import annotations

import os
import struct
import sys
import tempfile
import time
import zlib
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROBOT = Path(r"C:\Users\guan\Desktop\robot")
PI = ROBOT / "src" / "pi_project"
sys.path.insert(0, str(PI))

from PySide6.QtWidgets import QApplication  # noqa: E402

from starapp.main_window import (  # noqa: E402
    LEADER_HZ_CHOICES,
    LeaderReader,
    leader_hz,
    read_budget,
)

# 先建 QApplication：存图时要用 QFont，Qt 规定字体库必须在 QGuiApplication 之后碰
APP = QApplication.instance() or QApplication([])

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


print("1. 四档节拍")
check("四档 = 25/50/100/200", LEADER_HZ_CHOICES == (25.0, 50.0, 100.0, 200.0), str(LEADER_HZ_CHOICES))
check("默认 100", with_env(None, leader_hz) == 100.0)
for hz in LEADER_HZ_CHOICES:
    check(f"能选 {hz:.0f} Hz", with_env(str(int(hz)), leader_hz) == hz)
check("上限从 160 提到 200", with_env("500", leader_hz) == 200.0, str(with_env("500", leader_hz)))
check("下限还是 20", with_env("3", leader_hz) == 20.0)

print("\n2. 读预算（含 200 Hz 的 6ms 地板）")
for hz in LEADER_HZ_CHOICES:
    budget = read_budget(hz)
    check(
        f"{hz:.0f} Hz 读预算 {budget * 1000:.1f}ms 在 [6, 8]ms",
        0.006 - 1e-12 <= budget <= 0.008 + 1e-12,
        f"{budget * 1000:.2f}ms",
    )
check("25/50/100 Hz 仍是 8ms 封顶", all(read_budget(h) == 0.008 for h in (25.0, 50.0, 100.0)))
check("200 Hz 保住 >= 实测 4.36ms", read_budget(200.0) >= 0.00436 + 1e-12,
      f"{read_budget(200.0) * 1000:.2f}ms vs 4.36ms")
check("25/50/100 Hz 读预算都小于周期", all(read_budget(h) < 1.0 / h for h in (25.0, 50.0, 100.0)))
# 200 Hz 是**故意**让预算超过周期的：一轮实测 4.36~5.78ms，比 5ms 周期还长，
# 按 80% 砍成 4ms 的话每一轮都读成半帧，跟随直接断（见 docx/28 §3）
check("200 Hz 读预算故意超过周期（不砍成 4ms）", read_budget(200.0) > 1.0 / 200.0,
      f"{read_budget(200.0) * 1000:.1f}ms > 5.0ms")

print("\n3. set_hz 热改（不重连）")


class _FakeBackend:
    connected = False
    last_error = ""

    def read_positions_now(self, timeout=0.02):     # 不会被调用：线程不 start
        return None


reader = LeaderReader(_FakeBackend(), hz=100.0)
check("默认按 100 Hz 起", reader.hz == 100.0, f"{reader.hz}")
check("PERIOD_S = 1/hz", abs(reader.PERIOD_S - 0.01) < 1e-12, f"{reader.PERIOD_S:.4f}")
for hz in (25.0, 50.0, 100.0, 200.0):
    reader.set_hz(hz)
    check(
        f"set_hz({hz:.0f}) 周期={1 / hz * 1000:.1f}ms 预算={read_budget(hz) * 1000:.1f}ms",
        abs(reader.PERIOD_S - 1.0 / hz) < 1e-12 and reader.TIMEOUT_S == read_budget(hz),
        f"{reader.PERIOD_S * 1000:.2f}ms / {reader.TIMEOUT_S * 1000:.2f}ms",
    )
reader.set_hz(500)
check("set_hz 上限夹到 200", reader.hz == 200.0, f"{reader.hz}")
reader.set_hz(1)
check("set_hz 下限夹到 20", reader.hz == 20.0, f"{reader.hz}")

source = (PI / "starapp" / "main_window.py").read_text(encoding="utf-8")
check(
    "起线程时带上界面选的档位",
    "LeaderReader(self.backend, hz=self._leader_hz)" in source,
)
check("StarArmWindow 记住用户选的档位", "self._leader_hz = leader_hz()" in source)

print("\n4. 力矩存图（一次上下使能 = 一张 PNG）")
from app.torque_session import (  # noqa: E402
    SERIES,
    TorqueSession,
    default_dir,
    make_name,
)

check("7 条曲线（六轴 + 夹爪）", SERIES == (
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"), str(SERIES))

tmp = Path(tempfile.gettempdir()) / "stage34_torque"
import shutil  # noqa: E402

shutil.rmtree(tmp, ignore_errors=True)     # 上一轮留下的图会干扰「落了几张」的断言
tmp.mkdir(parents=True, exist_ok=True)
t0 = time.time()
session = TorqueSession(7, t0, note="单测")
for i in range(200):                       # 10 秒 @ 20Hz
    session.add(t0 + i / 20.0, {joint: 0.5 for joint in SERIES} | {"joint3": -3.25 * (i % 2)})
check("20Hz 采样 10 秒 = 200 帧", len(session.t) == 200, f"{len(session.t)}")
extra = session.add(t0 + 199 / 20.0 + 0.001, {joint: 0.0 for joint in SERIES})
check("比 20Hz 快的一帧被抽稀掉", not extra and len(session.t) == 200, f"{len(session.t)}")

stats = session.stats()
check("J3 谷值 = -3.25", abs(stats["joint3"][0] + 3.25) < 1e-9, f"{stats['joint3']}")
peak_joint, peak_value = session.peak_axis()
check("峰值轴 = J3", peak_joint == "joint3" and abs(abs(peak_value) - 3.25) < 1e-9,
      f"{peak_joint} {peak_value:+.2f}")

session.finish(t0 + 10.0)
check("时长 10 秒", abs(session.duration - 10.0) < 1e-6, f"{session.duration:.3f}s")

name = make_name(session.index, session.t0, session.duration)
check("文件名带序号和时长", "s007" in name and "-10s.png" in name, name)
target = session.save_png(tmp / name)
raw = target.read_bytes()
check("PNG 落盘", target.exists() and raw[:8] == b"\x89PNG\r\n\x1a\n", f"{len(raw)} 字节")
check("图不是空的（> 20KB）", len(raw) > 20_000, f"{len(raw)} 字节")
width, height = struct.unpack(">II", raw[16:24])
check("尺寸 1600x900", (width, height) == (1600, 900), f"{width}x{height}")
check("落盘目录默认在项目里", default_dir().name == "torque" and default_dir().parent.name == "data",
      str(default_dir()))

empty = TorqueSession(8, time.time())
empty_path = empty.save_png(tmp / "empty.png")
check("没数据的会话也能出图（不炸）", empty_path.exists() and empty_path.stat().st_size > 3000,
      f"{empty_path.stat().st_size} 字节")

print("\n5. 主窗口接线：上使能开一段、下使能存一张；采样走从臂 20Hz 回调")
import main as rebot_main  # noqa: E402
from app.model import Model  # noqa: E402

app = QApplication.instance() or QApplication([])
model = Model.from_urdf(PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf")
window = rebot_main.MainWindow(model)
window._torque_dir = tmp / "sessions"
window._torque_dir.mkdir(parents=True, exist_ok=True)
follower = window.follower
follower._connected = True         # 假装从臂连着（不碰硬件；connected/enabled 是只读属性）
follower._enabled = False

now = time.perf_counter()
window._track_torque_session(now)
check("未使能时不开会话", window._torque_session is None and window._torque_seq == 0)

follower._enabled = True
for i in range(3):
    window._track_torque_session(now + i * 0.016)      # 界面节拍只负责开/收，不采样
check("上使能开第 1 段", window._torque_session is not None and window._torque_seq == 1,
      f"seq={window._torque_seq}")
check("界面节拍不再自己采样（0 帧）", len(window._torque_session.t) == 0,
      f"{len(window._torque_session.t)} 帧")

for i in range(60):                 # 从臂线程每 50ms 排空一次反馈 → 3 秒 60 帧
    window._on_follower_torque(now + i / 20.0, [0.1 * i] * 6, True, 0.4)
check("从臂 20Hz 回调填满 60 帧", len(window._torque_session.t) == 60,
      f"{len(window._torque_session.t)} 帧")

follower._enabled = False
window._track_torque_session(now + 3.0)
files = sorted(window._torque_dir.glob("*.png"))
check("下使能落一张 PNG", len(files) == 1, str([p.name for p in files]))
check("会话已收尾", window._torque_session is None)
if files:
    check("文件名带序号和时长", "-s001-3s.png" in files[0].name, files[0].name)

follower._enabled = True
window._track_torque_session(now + 5.0)
for i in range(4):
    window._on_follower_torque(now + 5.0 + i / 20.0, [0.0] * 6, True, 0.0)
window.close()                     # 还没下使能就关窗：必须自己收尾
files = sorted(window._torque_dir.glob("*.png"))
check("关窗时也把没结束的那段落盘", len(files) == 2, f"{len(files)} 张：{[p.name for p in files]}")

print("\n6. 真实回读节拍：换档后实测帧率跟着变（假后端，模拟一轮 4.4ms 串口往返）")


class _TimedBackend:
    """按真实串口的时间开销返回一帧；超预算就返回 None（等价于半帧被丢弃）。"""

    connected = True
    last_error = ""

    def __init__(self, read_s: float = 0.0044) -> None:
        self.read_s = read_s
        self.calls = 0

    def read_positions_now(self, timeout: float = 0.02):
        self.calls += 1
        time.sleep(min(self.read_s, float(timeout)))
        if self.read_s > float(timeout):
            return None
        return {f"joint{i}": 0.0 for i in range(1, 7)} | {"joint7_left": 0.0}


hot = LeaderReader(_TimedBackend(), hz=25.0)
hot.start()
rates: dict[float, float] = {}
try:
    for hz in (25.0, 50.0, 100.0, 200.0):
        hot.set_hz(hz)
        time.sleep(2.6)
        rates[hz] = float(hot.rate_hz)
finally:
    hot.stop()
    hot.join(timeout=1.5)

for hz, measured in rates.items():
    check(
        f"选 {hz:.0f} Hz → 实测 {measured:.1f} Hz（±35%）",
        abs(measured - hz) <= hz * 0.35,
        f"{measured:.1f}",
    )
check(
    "四档单调递增（不是摆设）",
    rates[25.0] < rates[50.0] < rates[100.0] < rates[200.0],
    " < ".join(f"{rates[h]:.0f}" for h in (25.0, 50.0, 100.0, 200.0)),
)
check(
    "25 Hz 档确实掉到 30 以下",
    rates[25.0] < 30.0,
    f"{rates[25.0]:.1f} Hz",
)

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("stage34 leader_hz + torque session OK")
