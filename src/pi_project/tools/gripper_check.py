"""夹爪链路体检：滑块 → gripper_target/cmd → 3D → CAN。

用假 motorbridge，只看数据流，不动真机。
用法：python tools/gripper_check.py
"""

from __future__ import annotations

import os
import sys
import types

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


class _State:
    def __init__(self, pos):
        self.pos = pos
        self.torq = 0.0
        self.t_mos = 30.0


class _Motor:
    def __init__(self, mid, host, model):
        self.mid = mid
        self.pos = 0.0
        self.sent = []

    def robstride_write_param_i8(self, *a):
        return None

    def request_feedback(self):
        return None

    def get_state(self):
        return _State(self.pos)

    def send_mit(self, pos, vel, kp, kd, tq):
        self.sent.append(pos)
        self.pos = pos


class _Ctrl:
    def __init__(self, channel):
        self.motors = []

    def add_robstride_motor(self, mid, host, model):
        m = _Motor(mid, host, model)
        self.motors.append(m)
        return m

    def poll_feedback_once(self):
        return None

    def enable_all(self):
        pass

    def disable_all(self):
        pass

    def shutdown(self):
        pass

    def close(self):
        pass


_mod = types.ModuleType("motorbridge")
_mod.Controller = _Ctrl
sys.modules["motorbridge"] = _mod

from PySide6.QtWidgets import QApplication  # noqa: E402

import main as rebot_main  # noqa: E402

app = QApplication(sys.argv[:1])
model = rebot_main.Model.from_urdf(rebot_main.URDF)
win = rebot_main.MainWindow(model)
win.timer.stop()


class _View:
    def __init__(self):
        self.last = None

    def update_pose(self, transforms):
        self.last = transforms

    def set_alarm(self, *a, **k):
        return None

    def set_boxes(self, *a, **k):
        return None

    def set_show_boxes(self, *a, **k):
        return None

    def update(self, *a, **k):
        return None


win.view = _View()

print(f"URDF 夹爪行程：left_max={win.gripper_left_max * 1000:.1f}mm  "
      f"right_max={win.gripper_right_max * 1000:.1f}mm  max_mm={win.gripper_max_mm:.1f}")
print(f"从臂电机数量：{len(win.follower._motors) if win.follower._motors else 0}"
      f"（follower.MOTORS 里定义 {len(rebot_main.ReBotFollower.__module__ and __import__('app.follower', fromlist=['x']).MOTORS)} 个）")

win.follower_mode.setCurrentIndex(1)
win._on_follower_connect()
win.btn_sim.setChecked(True)          # 上使能
print(f"connected={win.follower.connected} enabled={win.follower.enabled}")

# 滑块手动
win.source_combo.setCurrentIndex(1)

g = win.gripper_slider
print(f"\n夹爪滑块范围 {g.minimum()}..{g.maximum()}（=0..{g.maximum() / 10:.1f}mm）")
g.setValue(250)                        # 25mm
print(f"拖到 25mm 后：user_target={win.gripper_user_target:.1f} "
      f"target={win.gripper_target:.1f} cmd={win.gripper_cmd:.1f}")

import time  # noqa: E402

for _ in range(90):
    win._on_tick()
    app.processEvents()
    time.sleep(1 / 60)

print(f"90 帧后：      target={win.gripper_target:.1f} cmd={win.gripper_cmd:.1f}")
tr = win.view.last or {}
g1 = tr.get("gripper_joint1")
print(f"3D 里夹爪位姿：gripper_joint1 = {g1}")
if hasattr(g1, "translation"):
    print(f"  平移 = {g1.translation}")
elif isinstance(g1, dict):
    print(f"  内容 = {list(g1.items())[:3]}")

sent = [len(m.sent) for m in win.follower._motors]
print(f"\n各电机 send_mit 次数 = {sent}（共 {len(sent)} 个电机）")
print(f"从臂 set_targets_deg 只接受 6 个值：{win.follower.__class__.__name__}.set_targets_deg 参数 NUM=6")
win.follower.close()
