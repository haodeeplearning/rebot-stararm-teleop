"""统一控制台的布局 / 对象切换 / 主臂跟随（仿真）回归测试。"""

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

from PySide6.QtWidgets import QApplication  # noqa: E402

import main as rebot_main  # noqa: E402
import unified  # noqa: E402
from app.model import Model  # noqa: E402
from starapp import pose_store  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

unified.ArmGLView = rebot_main._NullView

app = QApplication.instance() or QApplication([])
rebot_model = Model.from_urdf(PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf")
star_robot = RobotModel.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")
star_gl = Model.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")

window = unified.UnifiedWindow(rebot_model, star_robot, star_gl)
window.resize(1500, 900)
window.show()
for _ in range(10):
    app.processEvents()

# ---- 顶部两个选择器 + 两个大按钮
assert window.target_combo.count() == 3, window.target_combo.count()
assert [window.target_combo.itemData(i) for i in range(3)] == ["star", "rebot", "follow"]
assert window.mode_combo.count() == 2
assert window.btn_star_enable.isVisibleTo(window)
assert window.btn_rebot_enable.isVisibleTo(window)

# ---- 3D / 监控 四个格子在普通页里同时存在（不再翻页）
for widget in (window.star_view, window.teleop.view, window.star.current_plot, window.teleop.torque_plot):
    assert widget.isVisibleTo(window), widget

# ---- 控制区按对象切换
window.target_combo.setCurrentIndex(0)
app.processEvents()
assert window.control_stack.currentIndex() == 0, window.control_stack.currentIndex()

window.target_combo.setCurrentIndex(1)
app.processEvents()
assert window.control_stack.currentIndex() == 1
assert window.teleop.btn_cal.isHidden() and window.teleop.btn_zero.isHidden()
assert window.teleop.btn_sim.isHidden() and window.star.btn_enable.isHidden()

# 主臂跟随 + 仿真：没有真手，用 Star Arm 滑块当输入
window.target_combo.setCurrentIndex(2)
app.processEvents()
assert window.control_stack.currentIndex() == 0, "跟随仿真应该显示 Star Arm 滑块"
assert window.banner.isVisibleTo(window), "跟随仿真应显示提示"
assert window.teleop.source_combo.currentData() == "leader"

# ---- 共用文件路径：两边必须指向同一个文件
assert window.teleop.pose_file == window.star._initial_pose_file, (
    window.teleop.pose_file,
    window.star._initial_pose_file,
)

# ---- 记录 → 换算 → 保存同步
tmp = Path(os.environ["TEMP"]) / "stage18_unified"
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
pose_store.save(shared, angles)          # 只写 angles（单臂页的写法）
window.teleop.reload_pose()
assert window.teleop._initial_defined
derived = window.teleop.initial_follower_pose(angles)
for joint, value in derived.items():
    assert abs(window.teleop._follower_zero[joint] - value) < 0.05, joint

window.teleop.save_shared_pose(angles, derived)
document = json.loads(shared.read_text(encoding="utf-8"))
assert document["angles"] == angles
assert abs(document["follower"]["gripper"] - derived["gripper"]) < 1e-6
window.star.reload_initial_pose()
for joint, value in angles.items():
    assert abs(window.star._initial_pose[joint] - value) < 1e-6, joint

# ---- 主臂跟随（仿真）：定义后拖 Star Arm，reBot 要跟
window.star.command.update(angles)
window.star.target.update(angles)
window.star._update_pose()
window._follow_pose(angles)
assert window.teleop.cal.active, "跟随流程没有启动"
deadline = time.time() + 40
while window.teleop.cal.active and time.time() < deadline:
    app.processEvents()
    time.sleep(0.02)
assert not window.teleop.cal.active, "跟随流程超时"
for joint in rebot_main.JOINTS:
    assert abs(window.teleop.follower_cmd[joint] - derived[joint]) < 2.5, (
        joint, window.teleop.follower_cmd[joint], derived[joint]
    )

base = window.teleop.follower_cmd["joint1"]
window.star.command["joint1"] = angles["joint1"] + 12.0
window.star.target["joint1"] = window.star.command["joint1"]
window.star._update_pose()
for _ in range(80):
    app.processEvents()
    time.sleep(0.02)
moved = window.teleop.follower_cmd["joint1"] - base
assert moved > 6.0, f"拖 Star Arm 后 reBot 没有跟上（Δ={moved:.1f}°）"
print(f"跟随仿真 OK：主臂 +12° → reBot {moved:+.1f}°")

# ---- 真机模式（没有硬件也能切）：跟随页显示状态，不显示滑块
window.target_combo.setCurrentIndex(0)
app.processEvents()
window.mode_combo.setCurrentIndex(1)
app.processEvents()
assert window.star._mode() == "real"
assert not window.teleop._follower_is_sim()
window.target_combo.setCurrentIndex(2)
app.processEvents()
window._update_follow_state()
assert window.control_stack.currentIndex() == 2, window.control_stack.currentIndex()
assert not window.banner.isVisibleTo(window)
assert "未连接" in window.follow_state.text() or "阻尼" in window.follow_state.text(), window.follow_state.text()

window.grab().save(str(tmp / "layout.png"))
print("unified layout + follow OK")
