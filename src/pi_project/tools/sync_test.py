"""使能同步测试：滑块+3D 摆好姿态 → 上使能 → 必须以固定 30°/s 走过去。

用假 CAN，不动真机。故意把界面速度设成 90°/s，验证同步期间被压到 30。
用法：python tools/sync_test.py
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
        self.sent.append((pos, kp))
        if kp > 0:            # 只有带刚度才算「真的在动」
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
win = rebot_main.MainWindow(rebot_main.Model.from_urdf(rebot_main.URDF))
win.timer.stop()


class _View:
    def update_pose(self, *a, **k):
        return None

    set_alarm = set_boxes = set_show_boxes = update = update_pose


win.view = _View()

# 故意把速度调高，看同步期间会不会被压到 30
for joint in rebot_main.JOINTS:
    win.speeds[joint] = 90.0

win.follower_mode.setCurrentIndex(1)
win._on_follower_connect()
win.source_combo.setCurrentIndex(1)          # 滑块手动
print(f"已连接（未使能）：connected={win.follower.connected} enabled={win.follower.enabled}")

# 3D/滑块摆一个姿态（未使能时 cmd 直接跟 target，3D 就是滑块位置）
win.sliders["joint1"].setValue(200)          # +20°
win.sliders["joint2"].setValue(150)          # +15°
for _ in range(10):
    win._on_tick()
    app.processEvents()
print(f"摆好姿态：J1 user={win.user_target['joint1']:+.1f} cmd={win.follower_cmd['joint1']:+.1f}  "
      f"J2 user={win.user_target['joint2']:+.1f} cmd={win.follower_cmd['joint2']:+.1f}")

# 上使能
win.btn_sim.setChecked(True)
print(f"\n上使能后：enabled={win.follower.enabled} sync={win._sync_pose}")
print(f"  cmd 被重置到实际姿态：J1={win.follower_cmd['joint1']:+.2f} J2={win.follower_cmd['joint2']:+.2f}")
print(f"  目标仍是 3D：        J1={win.user_target['joint1']:+.2f} J2={win.user_target['joint2']:+.2f}")

# 跑 0.5 秒，看走了多少
t0 = time.perf_counter()
samples = []
while time.perf_counter() - t0 < 0.6:
    win._on_tick()
    app.processEvents()
    samples.append((time.perf_counter() - t0, win.follower_cmd["joint1"]))
    time.sleep(1 / 120)

dt = samples[-1][0]
moved = samples[-1][1] - samples[0][1]
rate = moved / dt if dt > 0 else 0
print(f"\n0.6 秒内 J1 移动 {moved:+.2f}°，推算速度 {rate:.1f}°/s（界面设的是 90°/s，期望 30）")

# 继续跑到到位
limit = time.perf_counter() + 5
while win._sync_pose and time.perf_counter() < limit:
    win._on_tick()
    app.processEvents()
    time.sleep(1 / 120)
print(f"到位后：sync={win._sync_pose}  J1={win.follower_cmd['joint1']:+.2f}（目标 {win.user_target['joint1']:+.2f}）"
      f"  J2={win.follower_cmd['joint2']:+.2f}（目标 {win.user_target['joint2']:+.2f}）")

ok = 25.0 <= rate <= 35.0 and abs(win.follower_cmd["joint1"] - win.user_target["joint1"]) < 0.5
print(f"\n结果：{'PASS' if ok else 'FAIL'}（同步速度 {rate:.1f}°/s，最终到位差 "
      f"{abs(win.follower_cmd['joint1'] - win.user_target['joint1']):.2f}°）")
print("\n状态栏：\n" + win.status_label.text())
win.follower.close()
sys.exit(0 if ok else 1)
