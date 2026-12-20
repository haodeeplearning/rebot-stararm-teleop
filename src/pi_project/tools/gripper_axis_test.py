"""夹爪当第 7 轴的自检：确认它和六轴走同一条通道、并且进了监控。

用假 motorbridge，不动真机。
用法：python tools/gripper_axis_test.py
"""

from __future__ import annotations

import os
import sys
import time
import types

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


class _State:
    def __init__(self, pos, torq=0.0):
        self.pos = pos
        self.torq = torq
        self.t_mos = 30.0


class _Motor:
    def __init__(self, mid, host, model):
        self.mid = mid
        self.pos = 0.0
        self.sent = []          # [(pos, kp)]

    def robstride_write_param_i8(self, *a):
        return None

    def ensure_mode(self, *a, **k):
        return None

    def clear_error(self):
        return None

    def enable(self):
        return None

    def request_feedback(self):
        return None

    def get_state(self):
        return _State(self.pos, torq=0.5 if self.mid == 7 else 0.1)

    def send_mit(self, pos, vel, kp, kd, tq):
        self.sent.append((pos, kp))
        if kp > 0:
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

    enable_all = disable_all = shutdown = close = poll_feedback_once


_mod = types.ModuleType("motorbridge")
_mod.Controller = _Ctrl
_models = types.ModuleType("motorbridge.models")


class _Mode:
    MIT = 1
    POS_VEL = 2


_models.Mode = _Mode
sys.modules["motorbridge"] = _mod
sys.modules["motorbridge.models"] = _models

from PySide6.QtWidgets import QApplication  # noqa: E402

import main as rebot_main  # noqa: E402

app = QApplication(sys.argv[:1])
win = rebot_main.MainWindow(rebot_main.Model.from_urdf(rebot_main.URDF))
win.timer.stop()


class _View:
    def update_pose(self, *a, **k):
        return None

    set_alarm = set_boxes = set_show_boxes = update = update_pose


win.view = _View()

win.follower_mode.setCurrentIndex(1)
win._on_follower_connect()
fw = win.follower
print(f"连接：connected={fw.connected} 六轴={fw.responding}/6 夹爪={fw.gripper_responding}")
print(f"夹爪在线角度={fw.gripper_deg():+.2f}°  开口={fw.grip_mm():+.1f}mm")
print(f"_targets 长度={len(fw._targets)}（应为 7：六轴 + 夹爪）")

win.btn_sim.setChecked(True)          # 上使能
win.source_combo.setCurrentIndex(1)   # 滑块手动
print(f"\n使能后 enabled={fw.enabled}")
print(f"夹爪用户目标被对齐到实际：{win.gripper_user_target:.1f} mm")

# 记录第 7 个电机收到的帧
grip_motor = fw._gripper_motor
before = len(grip_motor.sent) if grip_motor else 0

win.gripper_slider.setValue(int(win.gripper_max_mm * 10))   # 全开
for _ in range(60):
    win._on_tick()
    app.processEvents()
    time.sleep(1 / 60)

print(f"\n拖到全开 {win.gripper_user_target:.1f}mm → cmd={win.gripper_cmd:.1f}mm "
      f"→ 电机目标 {fw._targets[6]:+.2f}°")

if grip_motor is not None:
    frames = grip_motor.sent[before:]
    kps = {round(kp, 2) for _, kp in frames}
    print(f"第 7 个电机收到 {len(frames)} 帧，kp 取值 {kps}（必须 >0，不能只有 0）")
    moved = grip_motor.pos
    print(f"电机位置 = {moved * 57.2958:+.2f}°")

torques = fw.torques()
print(f"\n监控数据：torques 通道数 = {len(torques)}（应为 7）→ {[round(v, 2) for v in torques]}")

ok = (
    len(fw._targets) == 7
    and grip_motor is not None
    and any(kp > 0 for _, kp in grip_motor.sent[before:])
    and len(torques) == 7
)
print(f"\n结果：{'PASS' if ok else 'FAIL'}")
print("\n状态栏：\n" + win.status_label.text())
fw.close()
sys.exit(0 if ok else 1)
