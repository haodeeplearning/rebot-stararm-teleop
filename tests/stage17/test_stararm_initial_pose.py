"""Star Arm「初始位置」逻辑的离线冒烟测试（不碰串口、不建 3D 视图）。

覆盖：
1. 设置初始位置：按舵机出厂刻度原样记录，不产生 offset；
2. 恢复初始位置：逐轴走到记录值；
3. 全部归零：逐轴回到 0°，且不改动已记录的自定义初始位置；
4. 文件持久化：重新加载后还是上次那组角度。
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

ROOT = Path(r"C:\Users\guan\Desktop\robot\src\stararm")
sys.path.insert(0, str(ROOT))

from PySide6.QtWidgets import QApplication, QWidget  # noqa: E402

import app.main_window as mw  # noqa: E402
from app import pose_store  # noqa: E402
from app.urdf_model import RobotModel  # noqa: E402


class DummyView(QWidget):
    _alarm = set()

    def __init__(self, model):
        super().__init__()

    def update_pose(self, transforms):
        pass

    def set_alarm(self, links):
        self._alarm = set(links)


class DummyBox:
    @staticmethod
    def warning(*args, **kwargs):
        print("[DummyBox.warning]", args[1] if len(args) > 1 else "")

    @staticmethod
    def critical(*args, **kwargs):
        print("[DummyBox.critical]", args[1] if len(args) > 1 else "")

    @staticmethod
    def information(*args, **kwargs):
        print("[DummyBox.information]", args[1] if len(args) > 1 else "")


class FakeBackend:
    """只实现 _start_move / _poll_real / _push_targets 用到的那几个方法。"""

    def __init__(self, positions):
        self.connected = True
        self.enabled = False
        self.positions = dict(positions)
        self.targets = dict(positions)

    def read_positions_deg(self, from_cache=False):
        return dict(self.positions)

    def read_monitor(self):
        return {}

    def read_temperatures(self):
        return {}

    def enable(self):
        self.enabled = True

    def disable(self):
        self.enabled = False

    def set_targets_deg(self, targets):
        self.targets = {key: float(value) for key, value in targets.items()}
        self.positions = dict(self.targets)

    def disconnect(self):
        self.connected = False
        self.enabled = False


mw.Arm3DView = DummyView
mw.QMessageBox = DummyBox

app = QApplication([])
model = RobotModel.from_urdf(ROOT / "assets" / "ros2" / "urdf" / "star-arm-102.urdf")
w = mw.MainWindow(model)

tmp = Path(os.environ.get("TEMP", ".")) / "stage17_initial_pose"
tmp.mkdir(parents=True, exist_ok=True)
w._initial_pose_file = tmp / "initial_pose.json"
w._initial_pose = None
w._initial_pose_time = ""
w._update_initial_label()
w._apply_state()

if w._mode() != "sim":
    raise SystemExit("测试应在仿真模式启动")

# ±180° 折返点：J2 量程 0~180，读到 -180 要还原成 +180，不能记成 -180
assert w._shift_wrap("joint2", -180.0) == 180.0
assert w._shift_wrap("joint2", -179.5) == -179.5
assert w._shift_wrap("joint1", 110.0) == 110.0

zero_calls = []
w.backend.zero_all = lambda: zero_calls.append(1)

# ---------------------------------------------------------------- 1. 设置初始位置
pose = {
    "joint1": 30.0,
    "joint2": 20.0,
    "joint3": -30.0,
    "joint4": 10.0,
    "joint5": 0.0,
    "joint6": 20.0,
    "joint7_left": 40.0,
}
w.command = dict(pose)
w.target = dict(pose)
w._update_pose()
w._on_set_initial_clicked()

assert w._initial_pose == pose, w._initial_pose
assert not zero_calls, "设置初始位置不应写舵机零点"
assert w.spins["joint1"].value() == pose["joint1"], "设置初始位置不应改变显示角度"
assert w._initial_pose_file.exists(), "initial_pose.json 没有落盘"

saved = json.loads(w._initial_pose_file.read_text(encoding="utf-8"))
assert saved["angles"] == pose, saved
assert saved["scale"] == "servo_raw_deg"
assert "time" in saved
print("1) 设置初始位置 OK:", saved["angles"])

# ---------------------------------------------------------------- 2. 恢复初始位置
w.command = {j: 0.0 for j in pose}
w.target = dict(w.command)
w._on_goto_initial_clicked()
assert w._auto_moving, "恢复初始位置没有启动"

start = time.perf_counter()
ticks = 0
while w._auto_moving and time.perf_counter() - start < 90.0:
    w._last_tick = time.perf_counter() - 0.05  # 模拟 50 ms 一帧（30°/s → 1.5°/帧）
    w._on_tick()
    app.processEvents()
    ticks += 1
    time.sleep(0.001)

assert not w._auto_moving, f"恢复初始位置超时（{ticks} 帧）"
for joint, goal in pose.items():
    assert abs(w.command[joint] - goal) < 0.35, (joint, w.command[joint], goal)
print(f"2) 恢复初始位置 OK（{ticks} 帧）:", {j: round(v, 1) for j, v in w.command.items()})

# ---------------------------------------------------------------- 3. 全部归零
w._on_factory_zero_clicked()
assert w._auto_moving, "全部归零没有启动"
start = time.perf_counter()
while w._auto_moving and time.perf_counter() - start < 90.0:
    w._last_tick = time.perf_counter() - 0.05
    w._on_tick()
    app.processEvents()
    time.sleep(0.001)

assert not w._auto_moving, "全部归零超时"
for joint in pose:
    assert abs(w.command[joint]) < 0.35, (joint, w.command[joint])
assert w._initial_pose == pose, "全部归零不应清掉自定义初始位置"
print("3) 全部归零 OK:", {j: round(v, 1) for j, v in w.command.items()})

# ---------------------------------------------------------------- 4. 真机路径（假后端）
w.mode_combo.setCurrentIndex(1)  # 切真机模式（此时还没接假后端）
fake = FakeBackend({joint: 0.0 for joint in pose})
w.backend = fake
w._apply_state()
assert w.btn_goto_initial.isEnabled(), "真机模式下按钮应可用"

w._on_goto_initial_clicked()
assert fake.enabled, "「恢复初始位置」应自动上使能"
start = time.perf_counter()
while w._auto_moving and time.perf_counter() - start < 90.0:
    w._last_tick = time.perf_counter() - 0.05
    w._on_tick()
    app.processEvents()
    time.sleep(0.001)
assert not w._auto_moving, "真机路径恢复初始位置超时"
for joint, goal in pose.items():
    assert abs(fake.targets[joint] - goal) < 1.0, (joint, fake.targets[joint], goal)
print("4) 真机路径（假后端）OK:", {j: round(v, 1) for j, v in fake.targets.items()})

# ---------------------------------------------------------------- 5. J2 在 ±180 折返点
fake2 = FakeBackend({joint: 0.0 for joint in pose} | {"joint2": -180.0})
w.backend = fake2
w._auto_moving = False
w._homing = []
w._on_goto_initial_clicked()
assert fake2.targets["joint2"] == 180.0, fake2.targets["joint2"]
w._homing = []
w._auto_moving = False
print("5) J2=-180 折返点 OK: 目标 =", fake2.targets["joint2"])

# ---------------------------------------------------------------- 6. 持久化
loaded = pose_store.load(w._initial_pose_file)
assert loaded is not None
values, stamp = loaded
assert values == pose, values
assert stamp, "记录时间丢失"

w2 = mw.MainWindow.__new__(mw.MainWindow)  # 只验证读取逻辑，不建界面
w2._initial_pose_file = w._initial_pose_file
w2._initial_pose_time = ""
assert w2._load_initial_pose() == pose
print("4) 断点重载 OK:", values)

print("ALL OK")
