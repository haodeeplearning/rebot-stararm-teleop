"""starapp（统一界面里的 Star Arm 面板）的初始位置逻辑测试。"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

PI = Path(r"C:\Users\guan\Desktop\robot\src\pi_project")
STARARM = Path(r"C:\Users\guan\Desktop\robot\src\stararm")
sys.path.insert(0, str(PI))

from PySide6.QtWidgets import QApplication, QWidget  # noqa: E402

import starapp.main_window as sm  # noqa: E402
from starapp import pose_store  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402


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
        print("[warn]", args[1] if len(args) > 1 else "")

    @staticmethod
    def critical(*args, **kwargs):
        print("[crit]", args[1] if len(args) > 1 else "")

    @staticmethod
    def information(*args, **kwargs):
        print("[info]", args[1] if len(args) > 1 else "")


sm.Arm3DView = DummyView
sm.QMessageBox = DummyBox

app = QApplication([])
model = RobotModel.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")

# with_3d=False：统一界面用的模式
w = sm.MainWindow(model, with_3d=False)
assert w.view3d is None, "with_3d=False 时 view3d 应为 None"
assert w._initial_pose_file == STARARM / "config" / "initial_pose.json", w._initial_pose_file
assert w._mode() == "sim"

# 模拟统一界面：构造完再把外部 OpenGL 视图塞进来
w.view3d = DummyView(None)
w._update_pose()
w.view3d = None
print("0) starapp with_3d=False + 外部视图 OK")

tmp = Path(os.environ.get("TEMP", ".")) / "stage17_initial_pose"
tmp.mkdir(parents=True, exist_ok=True)
w._initial_pose_file = tmp / "starapp_initial_pose.json"
w._initial_pose = None
w._initial_pose_time = ""
w._update_initial_label()
w._apply_state()

assert w._shift_wrap("joint2", -180.0) == 180.0

pose = {
    "joint1": 25.0,
    "joint2": 15.0,
    "joint3": -20.0,
    "joint4": 8.0,
    "joint5": 0.0,
    "joint6": 12.0,
    "joint7_left": 35.0,
}
w.command = dict(pose)
w.target = dict(pose)
w._update_pose()          # view3d=None 也必须不崩
w._on_set_initial_clicked()
assert w._initial_pose == pose, w._initial_pose
assert json.loads(w._initial_pose_file.read_text(encoding="utf-8"))["angles"] == pose
print("1) starapp 设置初始位置 OK")

w.command = {joint: 0.0 for joint in pose}
w.target = dict(w.command)
w._on_goto_initial_clicked()
assert w._auto_moving
start = time.perf_counter()
while w._auto_moving and time.perf_counter() - start < 90.0:
    w._last_tick = time.perf_counter() - 0.05
    w._on_tick()
    app.processEvents()
    time.sleep(0.001)
assert not w._auto_moving
for joint, goal in pose.items():
    assert abs(w.command[joint] - goal) < 0.35, (joint, w.command[joint], goal)
print("2) starapp 恢复初始位置 OK")

w._on_factory_zero_clicked()
start = time.perf_counter()
while w._auto_moving and time.perf_counter() - start < 90.0:
    w._last_tick = time.perf_counter() - 0.05
    w._on_tick()
    app.processEvents()
    time.sleep(0.001)
assert not w._auto_moving
for joint in pose:
    # 「全部归零」= 回到可达的最近点：J3 的出厂 0° 在机械限位外 1.4°，只能到 −1.4
    _low, _high = sm.CMD_RANGES[joint]
    _zero = max(_low, min(_high, 0.0))
    assert abs(w.command[joint] - _zero) < 0.35, (joint, w.command[joint], _zero)
assert w._initial_pose == pose
print("3) starapp 全部归零 OK")

# with_3d=True：单独窗口模式仍能构建
w2 = sm.MainWindow(model, with_3d=True)
assert w2.view3d is not None
assert w2._initial_pose_file == STARARM / "config" / "initial_pose.json"
w2.close()
print("4) starapp with_3d=True OK")

# 共用同一份文件
assert pose_store.load(w._initial_pose_file) is not None
print("ALL OK")
