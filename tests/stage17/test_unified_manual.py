"""阶段 15 回归：接口连接是手动的、恢复/归零能单臂独立跑。

盯的是用户报的三个问题：
1. 「刷新接口」之后点「连接」没反应 —— 信号在 _wire 里被自己 disconnect 掉了；
2. 初始位置文件在哪、没连主臂时从臂能不能自己恢复；
3. 连接 / 上下使能只能人点，程序不许代劳。
"""

from __future__ import annotations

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
from starapp import main_window as sm  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

unified.ArmGLView = rebot_main._NullView

app = QApplication.instance() or QApplication([])
_window_titles: list[str] = []

# 弹框不许挡住测试：全部记下来，不真的弹
_dialogs: list[str] = []
for name in ("information", "warning", "critical"):
    setattr(
        QMessageBox,
        name,
        staticmethod(lambda *a, _n=name, **k: _dialogs.append(f"{_n}:{a[1] if len(a) > 1 else ''}")),
    )
QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)

rebot_model = Model.from_urdf(PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf")
star_robot = RobotModel.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")
star_gl = Model.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")

window = unified.UnifiedWindow(rebot_model, star_robot, star_gl)
window.resize(1600, 900)

tmp = Path(os.environ["TEMP"]) / "stage19_manual"
tmp.mkdir(parents=True, exist_ok=True)
shared = tmp / "initial_pose.json"
window.teleop.leader_zero_file = shared
window.teleop.pose_file = shared
window.star._initial_pose_file = shared


def pump(until, timeout: float, label: str) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        app.processEvents()
        if until():
            return
        time.sleep(0.02)
    raise AssertionError(f"{label} 超时（{timeout:.0f}s）")


# ---------------------------------------------------------------- 1. 连接按钮真的接到了入口
called: list[int] = []
window.star._on_connect_clicked = lambda: called.append(1)      # 只验证「点一下会进来」
assert window.btn_port_connect.isEnabled(), "仿真下也应该能点「连接」（点了会先切真机）"
window.btn_port_connect.click()
app.processEvents()
assert called, "点「连接」没有反应：按钮和 _on_interface_connect 之间的信号断了"
assert window.mode_combo.currentIndex() == 1, "点连接应该先切到真机模式"
print("连接按钮 → 入口 OK")

# 刷新接口不改变这个链路（用户报的就是「刷新后连不上」）
window.btn_port_refresh.click()
app.processEvents()
called.clear()
window.btn_port_connect.click()
app.processEvents()
assert called, "刷新接口之后「连接」又没反应了"
print("刷新接口后连接仍然可用 OK")

# ---------------------------------------------------------------- 2. 接口按钮的可用状态
window._sync_iface()
assert window.btn_can_connect.isEnabled() and not window.btn_can_disconnect.isEnabled()
assert window.label_can_state.text() == "未连接", window.label_can_state.text()
assert "initial_pose.json" in window.label_pose_path.text(), window.label_pose_path.text()
assert window.label_pose_path.toolTip().endswith("initial_pose.json"), window.label_pose_path.toolTip()

# 端口分类：板载 ttyTHS*/ttyS* 不能当成 UC-01
assert window.star._is_usb_serial("/dev/ttyUSB0")
assert window.star._is_usb_serial("/dev/ttyACM0")
assert window.star._is_usb_serial("COM3")
assert not window.star._is_usb_serial("/dev/ttyTHS1")
assert not window.star._is_usb_serial("/dev/ttyS0")
print("接口状态 / 文件路径 / 端口分类 OK")

# ---------------------------------------------------------------- 3. 上使能绝不自己连 CAN
opened: list[str] = []
window.teleop.follower.connect = lambda channel="can0": opened.append(channel)  # type: ignore[method-assign]
_dialogs.clear()
window._on_big_rebot()
assert not opened, "点「reBot 上使能」居然自己去连了 CAN"
assert any("还没连接" in text for text in _dialogs), _dialogs
print("上使能不自动连接 OK")

# ---------------------------------------------------------------- 4. 恢复/归零不自动上使能
window.teleop.follower_mode.setCurrentIndex(1)      # 真机
app.processEvents()
assert not window.teleop._follower_is_sim()
reason = window.teleop.power_follower_on("测试")
assert "连接" in reason, reason
assert not window.teleop.follower.connected
reason = window.teleop.power_follower_on("测试")
print(f"未连接时恢复被挡住：{reason.splitlines()[0]}")

# 两台都没连 → 计划里两台都是 off
star_state, rebot_state, skipped = window._pose_plan()
assert (star_state, rebot_state) == ("off", "off"), (star_state, rebot_state)
assert len(skipped) == 2, skipped
_dialogs.clear()
window._on_pose_zero()
assert any("没有可以动的臂" in text for text in _dialogs), _dialogs
assert not window._flow, "没有可动的臂还开始了流程"

# 只连上 Star Arm（不连从臂）→ 只动 Star Arm；已连接但没使能 = 先上使能再动
window.star.backend._manager = object()      # 只看计划，真串口不碰
window.star.backend._enabled = True
star_state, rebot_state, skipped = window._pose_plan()
assert (star_state, rebot_state) == ("ready", "off"), (star_state, rebot_state)
assert any("reBot" in text for text in skipped), skipped
window.star.backend._enabled = False
star_state, rebot_state, _ = window._pose_plan()
assert (star_state, rebot_state) == ("enable", "off"), (star_state, rebot_state)
print("单臂计划 OK：只有 Star Arm 时只动 Star Arm（没使能会先上使能）")
window.star.backend._manager = None

# ---------------------------------------------------------------- 5. 只动从臂：从文件恢复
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
pose_store.save(shared, angles)             # 只有 angles：从臂靠这套映射自己算
window.teleop.reload_pose()
window.teleop.follower_mode.setCurrentIndex(0)      # 仿真里跑这条流程（不碰硬件）
app.processEvents()
window.teleop._set_source(1)
window.teleop.mapper.disengage()

reason = window.teleop.cal.start(
    follower, follower.get("gripper"), follower_only=True, note="只动从臂：已按初始位置摆好"
)
assert not reason, reason
pump(lambda: not window.teleop.cal.active, 60, "只动从臂")
for joint in rebot_main.JOINTS:
    assert abs(window.teleop.follower_cmd[joint] - follower[joint]) < 2.5, (
        joint, window.teleop.follower_cmd[joint], follower[joint]
    )
assert not window.teleop.mapper.engaged, "只动从臂不该接合映射（没有主臂）"
assert "只动从臂" in window.teleop.cal_result, window.teleop.cal_result
print("只动从臂 OK：" + window.teleop.cal_result.replace("\u2705", "").strip())

# ---------------------------------------------------------------- 6. 从臂也没连时，Star Arm 也能单独归零
window.star.command.update(angles)
window.star.target.update(angles)
window.star._update_pose()
window.mode_combo.setCurrentIndex(0)        # 仿真
app.processEvents()
window._on_pose_zero()
assert window._flow, "归零流程没有开始"
pump(lambda: not window._flow and not window.star._auto_moving, 90, "归零")
for joint in angles:
    # 「全部归零」= 回到可达的最近点：J3 的出厂 0° 在机械限位外 1.4°，只能到 −1.4
    _low, _high = sm.CMD_RANGES[joint]
    _zero = max(_low, min(_high, 0.0))
    assert abs(window.star.command[joint] - _zero) < 1.0, (joint, window.star.command[joint], _zero)
print("归零 OK")

# ---------------------------------------------------------------- 7. 主臂跟随不用先「设置初始位置」
# 模拟「换了新场地 / 从没设置过」：把映射和历史标记全清掉，直接切到主臂跟随
window.teleop.mapper.disengage()
window.teleop.calibrated = False
window.target_combo.setCurrentIndex(2)       # 主臂跟随
app.processEvents()
assert window.teleop.source_combo.currentData() == "leader"
pump(lambda: window.teleop.mapper.engaged, 8, "主臂跟随自动接合")
assert window.teleop.calibrated, "自动接合后 calibrated 应该是 True"
print("主臂跟随自动接合 OK（没有点过设置初始位置）")

base_leader = window.star.command["joint1"]
base_follower = window.teleop.follower_cmd["joint1"]
window.star.command["joint1"] = base_leader + 10.0
window.star.target["joint1"] = window.star.command["joint1"]
window.star._update_pose()
pump(
    lambda: abs(window.teleop.follower_cmd["joint1"] - base_follower) > 5.0,
    6,
    "手掰主臂后从臂跟上",
)
print(
    f"跟随后从臂 J1 {base_follower:+.1f}° → {window.teleop.follower_cmd['joint1']:+.1f}°"
)

# 离开跟随再回来：必须按当时的姿态重新接合，不能拉回老参考
window.target_combo.setCurrentIndex(1)       # reBot
app.processEvents()
assert not window.teleop.mapper.engaged, "离开主臂跟随应该解开映射"
window.target_combo.setCurrentIndex(2)
pump(lambda: window.teleop.mapper.engaged, 8, "回到主臂跟随后重新接合")
print("离开再回来：重新按当前姿态接合 OK")

# 状态日志：真机/仿真要说对
assert "主臂：仿真" in window.teleop.status_label.text(), window.teleop.status_label.text()
window.mode_combo.setCurrentIndex(1)         # 真机（不连接任何设备）
app.processEvents()
assert window.teleop.mode_combo.currentData() == "real", "reBot 面板的模式没跟着切"
pump(lambda: "主臂：仿真" not in window.teleop.status_label.text(), 4, "状态文本刷新")
text = window.teleop.status_label.text()
assert "主臂：未连接" in text, text
print("状态日志跟真机/仿真一致 OK")

# ---------------------------------------------------------------- 8. 上使能前的主从姿态一致性判定
leader = {
    "joint1": 45.0,
    "joint2": 0.0,
    "joint3": -20.0,
    "joint4": 0.0,
    "joint5": 0.0,
    "joint6": 0.0,
    "joint7_left": 0.0,
}
expected = window.teleop.initial_follower_pose(leader)
same = [expected[joint] for joint in rebot_main.JOINTS]
assert window._pose_diffs(leader, expected, same, expected["gripper"]) == [], "一致时不该报差异"
diffs = window._pose_diffs(leader, expected, [0.0] * 6, expected["gripper"])
assert any("J1" in item for item in diffs), diffs
assert window._countdown_timer.interval() == 1000, "倒计时应该是 1 秒一拍"
print("姿态一致性判定 OK：" + "；".join(item.strip() for item in diffs))

window.grab().save(str(tmp / "unified_manual.png"))
print("manual OK")
