"""阶段 32 回归：滑块**看得见**余量，但拖**不进**余量区。

背景（docx/25 §9）：量程 = 实测行程 ± 2°。那 2° 是留给显示和折返点对齐的，
绝不能变成舵机目标 —— 目标超出机械行程就是顶牛：舵机顶在死点上持续出力，
电流发热，最坏报 fault 锁死（J2 就是这么躺下的）。

规则：
* 滑块**轨道**按显示量程画 → 用户看得见那 2° 的空间；
* 滑块/输入框能产生的**目标**一律钳在实测行程内 → 拖到尽头会停在边界；
* 发出去的最后一刻（`_push_targets`）再钳一次 → 任何路径都漏不出去。

纯离线：假后端，不碰串口。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("REBOT_NO_GL", "1")

ROBOT = Path(__file__).resolve().parents[2]
if not ROBOT.exists():
    ROBOT = Path(r"C:\Users\guan\Desktop\robot")
PI = ROBOT / "src" / "pi_project"
sys.path.insert(0, str(PI))

from PySide6.QtWidgets import QApplication, QWidget  # noqa: E402

import starapp.main_window as sm  # noqa: E402
from starapp.backend import CHANNELS  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


class DummyView(QWidget):
    _alarm = set()

    def __init__(self, model=None) -> None:
        super().__init__()

    def update_pose(self, transforms) -> None:
        pass

    def set_alarm(self, links) -> None:
        self._alarm = set(links)


class DummyBox:
    @staticmethod
    def warning(*args, **kwargs):
        pass

    @staticmethod
    def critical(*args, **kwargs):
        pass

    @staticmethod
    def information(*args, **kwargs):
        pass


class FakeBackend:
    """只记录下发出去的目标，用来检查最后一道闸。"""

    def __init__(self) -> None:
        self.enabled = True
        self.connected = True
        self.sent: list[dict[str, float]] = []

    def set_targets_deg(self, values) -> None:
        self.sent.append(dict(values))

    def read_positions_deg(self, *args, **kwargs):
        return None

    def read_monitor(self):
        return {}


def reset_home(w) -> None:
    """把界面摆回零位再测某一根轴 —— 否则别的轴还在极限位置，
    目标会被碰撞/触地合理地挡住，测的就不是「量程钳位」了。"""
    for joint, _ in sm.CHANNEL_INFO:
        w.command[joint] = 0.0
        w.target[joint] = 0.0
    w._blocked.clear()
    w._guard.clear()
    w._guard_dir.clear()
    w._wall_cache.clear()
    w._update_pose()


def disable_wall(w) -> None:
    """临时摘掉挡墙（碰撞/触地）判断。

    挡墙和量程是两套独立的保护：挡墙回答「这个姿态会不会撞到东西」，
    量程回答「这个角度舵机能不能去」。本节只想验证后者，
    否则一根轴从零位拖到极限时会被台面合理地挡住，测不出结论。
    """
    w._wall_limit = lambda joint, direction: (  # noqa: ARG005
        sm.RANGES[joint][1] if direction > 0 else sm.RANGES[joint][0],
        False,
    )


def main() -> int:
    sm.Arm3DView = DummyView
    sm.QMessageBox = DummyBox
    app = QApplication.instance() or QApplication([])  # noqa: F841

    model = RobotModel.from_urdf(ROBOT / "src" / "stararm" / "assets" / "ros2" / "urdf" / "star-arm-102.urdf")
    w = sm.MainWindow(model, with_3d=False)
    w.view3d = DummyView()

    print("1. 显示量程和可下发量程是两套，且差 2°")
    for joint, _ in sm.CHANNEL_INFO:
        low, high = sm.RANGES[joint]
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        ch = next(c for c in CHANNELS if c.joint == joint)
        if ch.cmd_min_deg is None:
            check(f"{joint} 没有实测数据 → 可下发=显示", (cmd_low, cmd_high) == (low, high))
            continue
        check(f"{joint} 可下发区间在显示量程内部", low <= cmd_low < cmd_high <= high,
              f"显示 {low:+.1f}~{high:+.1f} / 下发 {cmd_low:+.1f}~{cmd_high:+.1f}")
        check(f"{joint} 两侧各留出余量", cmd_low - low > 0.5 and high - cmd_high > 0.5,
              f"{(cmd_low - low):.1f}° / {(high - cmd_high):.1f}°")

    print("\n2. 滑块轨道 = 显示量程（那 2° 看得见）")
    for joint, _ in sm.CHANNEL_INFO:
        low, high = sm.RANGES[joint]
        slider = w.sliders[joint]
        span = slider.maximum() * sm.TICK_DEG
        check(f"{joint} 轨道跨度 = 显示量程", abs(span - (high - low)) < 0.15,
              f"轨道 {span:.1f}° / 量程 {high - low:.1f}°")

    print("\n3. 输入框范围 = 可下发量程")
    for joint, _ in sm.CHANNEL_INFO:
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        spin = w.spins[joint]
        check(f"{joint} 输入框被钳在可下发区间",
              abs(spin.minimum() - cmd_low) < 1e-6 and abs(spin.maximum() - cmd_high) < 1e-6,
              f"{spin.minimum():+.1f}~{spin.maximum():+.1f}")

    print("\n4. 把滑块拖到最右端（进余量区）→ 目标停在边界，滑块被弹回")
    disable_wall(w)
    for joint, _ in sm.CHANNEL_INFO:
        reset_home(w)
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        low, high = sm.RANGES[joint]
        slider = w.sliders[joint]
        slider.setValue(slider.maximum())
        app.processEvents()
        target = w.target[joint]
        check(f"{joint} 目标 ≤ 可下发上限", target <= cmd_high + 1e-6,
              f"目标 {target:+.1f} / 上限 {cmd_high:+.1f}")
        check(f"{joint} 目标确实到达了可下发上限", target >= cmd_high - 0.6,
              f"目标 {target:+.1f} / 上限 {cmd_high:+.1f}")
        knob = low + slider.value() * sm.TICK_DEG
        check(f"{joint} 滑块被弹回到边界附近", knob <= cmd_high + sm.TICK_DEG,
              f"滑块 {knob:+.1f}")
        check(f"{joint} 确实拖进了余量（说明轨道比可下发区间宽）", high > cmd_high + 0.5,
              f"显示上限 {high:+.1f} > 可下发上限 {cmd_high:+.1f}")

    print("\n5. 把滑块拖到最左端 → 同样停在边界")
    for joint, _ in sm.CHANNEL_INFO:
        reset_home(w)
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        low, _ = sm.RANGES[joint]
        slider = w.sliders[joint]
        slider.setValue(0)
        app.processEvents()
        check(f"{joint} 目标 ≥ 可下发下限", w.target[joint] >= cmd_low - 1e-6,
              f"目标 {w.target[joint]:+.1f} / 下限 {cmd_low:+.1f}")
        check(f"{joint} 目标确实到达了可下发下限", w.target[joint] <= cmd_low + 0.6,
              f"目标 {w.target[joint]:+.1f} / 下限 {cmd_low:+.1f}")
        check(f"{joint} 滑块被弹回到边界附近", low + slider.value() * sm.TICK_DEG >= cmd_low - sm.TICK_DEG,
              f"滑块 {low + slider.value() * sm.TICK_DEG:+.1f}")

    print("\n6. 最后一道闸：command 被人为塞进余量，也发不出去")
    w.backend = FakeBackend()
    w.mode_combo.setCurrentIndex(1)          # 真机
    app.processEvents()
    for joint, _ in sm.CHANNEL_INFO:
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        low, high = sm.RANGES[joint]
        w.command[joint] = high              # 直接塞到显示上限（余量里）
    w._push_targets()
    sent = w.backend.sent[-1] if w.backend.sent else {}
    check("确实发出了目标", bool(sent))
    for joint, _ in sm.CHANNEL_INFO:
        cmd_low, cmd_high = sm.CMD_RANGES[joint]
        check(f"{joint} 发出的值被钳在可下发区间",
              cmd_low - 1e-6 <= sent.get(joint, 1e9) <= cmd_high + 1e-6,
              f"发出 {sent.get(joint):+.1f} / 区间 {cmd_low:+.1f}~{cmd_high:+.1f}")

    print("\n7. 记录一个已知后果：J3 的出厂 0° 不在可下发区间里")
    cmd_low, cmd_high = sm.CMD_RANGES["joint3"]
    check("J3 可下发上限 < 0（0° 在机械限位外）", cmd_high < 0.0, f"{cmd_high:+.1f}")
    check("所以「全部归零」只能到 −1.4 附近", abs(max(cmd_low, min(cmd_high, 0.0)) - (-1.4)) < 0.2,
          f"{max(cmd_low, min(cmd_high, 0.0)):+.1f}")

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        return 1
    print("slider_margin OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
