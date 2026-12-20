"""统一界面「恢复初始位置 / 全部归零」的离线流程测试（仿真，不碰硬件）。"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROBOT = Path(r"C:\Users\guan\Desktop\robot")
PI = ROBOT / "src" / "pi_project"
STARARM = ROBOT / "src" / "stararm"
sys.path.insert(0, str(PI))

from PySide6.QtWidgets import QApplication, QMessageBox  # noqa: E402

import main as rebot_main  # noqa: E402
import unified  # noqa: E402
from app.model import Model  # noqa: E402
from starapp import pose_store  # noqa: E402
from starapp.main_window import CMD_RANGES  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402


def zero_attainable(joint: str) -> float:
    """「全部归零」的可达目标：0° 若落在机械行程之外，就停在最近的边界。

    J3 实测行程是 −267.8 ~ −1.4（出厂 0° 在机械限位外 1.4°），所以归零停在 −1.4。
    见 docx/25 与 `backend.Channel.cmd_low / cmd_high`。
    """
    low, high = CMD_RANGES[joint]
    return max(low, min(high, 0.0))

unified.ArmGLView = rebot_main._NullView

app = QApplication.instance() or QApplication([])

# 测试里所有确认框都当「是」
_question = QMessageBox.question
QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)

rebot_model = Model.from_urdf(PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf")
star_robot = RobotModel.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")
star_gl = Model.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")

window = unified.UnifiedWindow(rebot_model, star_robot, star_gl)
window.resize(1600, 900)

tmp = Path(os.environ["TEMP"]) / "stage17_unified_flows"
tmp.mkdir(parents=True, exist_ok=True)
shared = tmp / "initial_pose.json"
shared.unlink(missing_ok=True)
window.teleop.leader_zero_file = shared
window.teleop.pose_file = shared
window.star._initial_pose_file = shared

angles = {
    "joint1": 25.0,
    "joint2": 40.0,
    "joint3": -55.0,
    "joint4": 15.0,
    "joint5": -5.0,
    "joint6": 80.0,
    "joint7_left": 60.0,
}
follower = window.teleop.initial_follower_pose(angles)
window.teleop.save_shared_pose(angles, follower)
window.star.reload_initial_pose()

# 让仿真里的 Star Arm 先离开初始位置
window.star.command.update({"joint1": 0.0, "joint2": 0.0, "joint3": 0.0, "joint6": 0.0})
window.star.target.update(window.star.command)
window.star._update_pose()

window.teleop.follower_mode.setCurrentIndex(0)   # 仿真
window.teleop._set_source(1)                     # 滑块手动


def pump(until, timeout: float, label: str) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        app.processEvents()
        if until():
            return
        time.sleep(0.02)
    raise AssertionError(f"{label} 超时（{timeout:.0f}s）")


# 恢复/归零
# ---------------- 恢复初始位置
window._on_pose_goto()
assert window._flow, "恢复流程没有开始"
pump(lambda: not window._flow and not window.star._auto_moving, 120, "恢复初始位置")
for joint, value in angles.items():
    assert abs(window.star.command[joint] - value) < 1.0, (
        "Star Arm", joint, window.star.command[joint], value
    )
for joint in rebot_main.JOINTS:
    assert abs(window.teleop.follower_cmd[joint] - follower[joint]) < 2.5, (
        "reBot", joint, window.teleop.follower_cmd[joint], follower[joint]
    )
print("恢复初始位置：两台都到位")

# ---------------- 全部归零
window._on_pose_zero()
assert window._flow, "归零流程没有开始"
pump(lambda: not window._flow and not window.star._auto_moving, 120, "全部归零")
for joint in angles:
    assert abs(window.star.command[joint] - zero_attainable(joint)) < 1.0, (
        "Star Arm", joint, window.star.command[joint], zero_attainable(joint)
    )
for joint in rebot_main.JOINTS:
    assert abs(window.teleop.follower_cmd[joint]) < 2.5, (
        "reBot", joint, window.teleop.follower_cmd[joint]
    )
print("全部归零：两台都回到 0°")

# 归零不动文件
saved = json.loads(shared.read_text(encoding="utf-8"))
assert saved["angles"] == angles, "归零居然改了初始位置文件"
assert saved["follower"]["gripper"] == follower["gripper"]

# ---------------- 「记录并让 reBot 跟随」这条路
window.star.command.update(angles)
window.star.target.update(angles)
window.star._update_pose()
window._follow_pose(angles)
assert window._flow, "跟随流程没有开始"
pump(lambda: not window._flow and not window.teleop.cal.active, 120, "记录后跟随")
for joint in rebot_main.JOINTS:
    assert abs(window.teleop.follower_cmd[joint] - follower[joint]) < 2.5, (
        "reBot 记录后跟随", joint, window.teleop.follower_cmd[joint], follower[joint]
    )
print("记录后立即跟随：reBot 到达同一姿态")

window.target_combo.setCurrentIndex(1)
app.processEvents()
window.grab().save(str(tmp / "unified_rebot_page.png"))
print("flows OK")
QMessageBox.question = _question
