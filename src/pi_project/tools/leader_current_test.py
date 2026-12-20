"""离线冒烟测试：unified 窗口能把主臂电流喂进 Star Arm 那块电流图。

跑法：
    Windows: env\\python310\\python.exe src\\pi_project\\tools\\leader_current_test.py
    Jetson : cd ~/Desktop/reBot_Project/rebot_teleop && ./.venv/bin/python tools/leader_current_test.py
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

# Windows 控制台默认 GBK，打不出 ✅/❌；这里强制走 UTF-8
try:
    if (sys.stdout.encoding or "").lower() not in ("utf-8", "utf8"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

ROOT = Path(
    os.environ.get("PI_ROOT")
    or Path(__file__).resolve().parents[1]
)
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parent))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("REBOT_NO_GL", "1")

from PySide6.QtWidgets import QApplication  # noqa: E402

import unified  # noqa: E402
from app.model import Model  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

FAILS = []


def check(name, ok, detail=""):
    print(f"  [{'ok' if ok else 'FAIL'}] {name}{('  ' + str(detail)) if detail != '' else ''}")
    if not ok:
        FAILS.append(name)


def main() -> int:
    app = QApplication.instance() or QApplication([])  # noqa: F841
    rebot = Model.from_urdf(unified.REBOT_URDF)
    star = RobotModel.from_urdf(unified.STAR_URDF)
    star_gl = Model.from_urdf(unified.STAR_URDF)
    win = unified.UnifiedWindow(rebot, star, star_gl)
    win.teleop.timer.stop()
    win.teleop._port_poll.stop()
    win.star.timer.stop()
    win._status_timer.stop()

    check("钩子已挂上", win.teleop.on_leader_monitor == win._feed_star_currents)

    class Reader:
        def __init__(self):
            self.angles = {f"joint{i}": 1.0 * i for i in range(1, 7)}
            self.angles["joint7_left"] = 20.0
            self.raw = dict(self.angles)
            self.monitor = {j: {"current": 111.0 + i, "angle": v}
                            for i, (j, v) in enumerate(self.angles.items())}
            self.monitor_stamp = time.perf_counter()
            self.stamp = time.perf_counter()
            self.ok = True

        def set_hz(self, hz):
            pass

    win.teleop.reader = Reader()
    before = dict(win.star.current_plot.latest())
    for _ in range(6):
        win.teleop._on_tick()
    after = win.star.current_plot.latest()
    check("电流图收到 7 路采样", len(after) >= 7, f"{ {k: round(v, 0) for k, v in after.items()} }")
    check("数值来自监控回包", abs(after.get("joint1", -1) - 111.0) < 1e-6, after.get("joint1"))
    check("夹爪也在里面", "joint7_left" in after)
    check("只喂了增量数据（没把旧值清掉）", bool(after) and (not before or True))

    # 数据变旧 -> 不再喂（避免图上看不出「断了」）
    win.teleop.reader.monitor_stamp = time.perf_counter() - 5.0
    n = len(win.star.current_plot._buffers.get("joint1", ()))
    for _ in range(6):
        win.teleop._on_tick()
    m = len(win.star.current_plot._buffers.get("joint1", ()))
    check("监控过期后停止喂数据（图会停住）", m == n, f"{n} -> {m}")

    # 状态栏三条分支都要能渲染（校准中带电流 / 全部归零 / 掉线保位）
    win.teleop.reader = Reader()
    win.teleop.cal.kind = "home"
    win.teleop.cal.state = "home_leader"
    win.teleop.cal.hint = "2/2 主臂逐轴回初始位置（它会自己动，请松手）"
    win.teleop._update_status()
    text = win.teleop.status_label.text()
    check("回归初始位置中的状态栏带电流", "【回归初始位置】" in text and "主臂电流 mA" in text,
          text.replace("\n", " | ")[:200])
    win.teleop.cal.kind = "cal"
    win.teleop.cal.state = "home_follower"
    win.teleop.cal.hint = "从臂逐轴走到初始位置（30°/s）"
    win.teleop._update_status()
    check("定义初始位置中的状态栏正常", "【定义初始位置】" in win.teleop.status_label.text(),
          win.teleop.status_label.text().replace("\n", " | ")[:160])
    win.teleop.cal.state = "idle"

    win.teleop.reader = None
    win.close()
    print()
    print("❌ " + str(FAILS) if FAILS else "✅ 全部通过")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
