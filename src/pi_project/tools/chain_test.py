"""链路自测：滑块 → follower_target → follower_cmd → set_targets_deg → send_mit。

用假的 motorbridge 顶替真 CAN，全程不动真机（Windows / Jetson 都能跑）。
用法： python tools/chain_test.py            （默认：连接 → 使能 → 滑块）
      python tools/chain_test.py noenable   （连接但不使能，验证滑块被锁 + 告警）
"""

import math
import os
import sys
import types

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # src/pi_project
sys.path.insert(0, ROOT)

ENABLE = "noenable" not in sys.argv


# ---------------------------------------------------------------- 假 motorbridge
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
        self.last = None

    def robstride_write_param_i8(self, *_a):
        return None

    def request_feedback(self):
        return None

    def get_state(self):
        return _State(self.pos)

    def send_mit(self, pos, vel, kp, kd, tq):
        self.sent.append(pos)
        self.last = pos          # 假设电机瞬间到位
        self.pos = pos


class _Ctrl:
    def __init__(self, channel):
        self.channel = channel
        self.motors = []

    def add_robstride_motor(self, mid, host, model):
        motor = _Motor(mid, host, model)
        self.motors.append(motor)
        return motor

    def poll_feedback_once(self):
        return None

    def enable_all(self):
        return None

    def disable_all(self):
        return None

    def shutdown(self):
        return None

    def close(self):
        return None


_mod = types.ModuleType("motorbridge")
_mod.Controller = _Ctrl
sys.modules["motorbridge"] = _mod

# ---------------------------------------------------------------- 起界面
from PySide6.QtWidgets import QApplication  # noqa: E402

import main as rebot_main  # noqa: E402

app = QApplication(sys.argv[:1])
model = rebot_main.Model.from_urdf(rebot_main.URDF)
win = rebot_main.MainWindow(model)
win.timer.stop()                       # 手动驱动 tick，结果可复现


class _View:                            # 3D 桩：不画图，只接收姿态
    def update_pose(self, *_a, **_k):
        return None

    def set_alarm(self, *_a, **_k):
        return None

    def set_boxes(self, *_a, **_k):
        return None

    def set_show_boxes(self, *_a, **_k):
        return None

    def update(self, *_a, **_k):
        return None


win.view = _View()

print(f"[1] 初始 控制源={win.source_combo.currentText()} 模式={win.follower_mode.currentText()}")

win.follower_mode.setCurrentIndex(1)   # 真机模式
win._on_follower_connect()
print(f"[2] 连接后 connected={win.follower.connected} enabled={win.follower.enabled} "
      f"responding={win.follower.responding} 大按钮={win.btn_sim.text()!r} 药丸={win.pill.text()!r}")

if ENABLE:
    win.btn_sim.setChecked(True)       # = 点「上使能」
    print(f"[3] 使能后 enabled={win.follower.enabled} 大按钮={win.btn_sim.text()!r} 药丸={win.pill.text()!r}")

print(f"[4] 控制源 index={win.source_combo.currentIndex()} data={win.source_combo.currentData()!r}")
print(f"    滑块可用={ {j: s.isEnabled() for j, s in win.sliders.items()} }")

# 切到滑块手动（模拟用户下拉选择）
win.source_combo.setCurrentIndex(1)
print(f"[5] 切手动后 控制源={win.source_combo.currentText()!r} "
      f"滑块可用={ {j: s.isEnabled() for j, s in win.sliders.items()} }")

joint = "joint1"
slider = win.sliders[joint]
start = win.follower_cmd[joint]
print(f"[6] 拖之前 cmd={start:+.2f} user_target={win.user_target[joint]:+.2f} 滑块值={slider.value()}")

target_value = slider.value() + 300    # +30°
slider.setValue(target_value)          # 触发 valueChanged → _on_slider
print(f"[7] 拖到 {target_value / 10:+.1f}° 后 user_target={win.user_target[joint]:+.2f} "
      f"follower_target={win.follower_target[joint]:+.2f}")

calls = []
orig = win.follower.set_targets_deg


def spy(values):
    calls.append(tuple(round(v, 3) for v in values))
    return orig(values)


win.follower.set_targets_deg = spy

import time  # noqa: E402

for _ in range(60):                    # 60 帧 ≈ 1 s @60Hz
    win._on_tick()
    app.processEvents()
    time.sleep(1 / 60)

motor = win.follower._motors[0]
print(f"[8] cmd={win.follower_cmd[joint]:+.2f} target={win.follower_target[joint]:+.2f} "
      f"actual={win.follower_actual[joint]:+.2f}")
print(f"    set_targets_deg 调用 {len(calls)} 次，前 3 = {calls[:3]}")
print(f"    首轴 send_mit 次数={len(motor.sent)} 前 3={['%.3f' % v for v in motor.sent[:3]]}")
print(f"    最后一条 send_mit pos={motor.last!r} rad = {math.degrees(motor.last or 0):.2f}°")
print(f"[9] 状态栏：\n{win.status_label.text()}")

expected = start + 30.0
ok = abs(win.follower_cmd[joint] - expected) < 35 and len(motor.sent) > 10
if not ENABLE:
    # 未使能：预期就是「一次都不下发」，这是安全行为
    ok = len(motor.sent) == 0
    print(f"\n结果：未使能模式，send_mit {len(motor.sent)} 次 → {'PASS（正确地没动）' if ok else 'FAIL'}")
else:
    print(f"\n结果：cmd 期望约 {expected:+.1f}°，实际 {win.follower_cmd[joint]:+.1f}° "
          f"→ {'PASS' if ok else 'FAIL'}")
win.follower.close()
sys.exit(0 if ok else 1)
