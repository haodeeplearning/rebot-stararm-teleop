#!/bin/bash
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"
pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 1
rm -f /tmp/rebot_teleop.lock

cat > /tmp/bench_drag.py <<'PY'
import sys
import time

sys.path.insert(0, ".")
from PySide6.QtWidgets import QApplication

from app.model import Model
from main import URDF, MainWindow

app = QApplication(sys.argv)
w = MainWindow(Model.from_urdf(URDF))
w.follower_mode.setCurrentIndex(0)
w.btn_sim.setChecked(True)
w.source_combo.setCurrentIndex(1)

# 模拟拖动：200 次滑块事件 + 200 帧
t0 = time.perf_counter()
for i in range(200):
    w.sliders["joint4"].setValue(i * 2)
    w._on_tick()
t1 = time.perf_counter()
print(f"拖动+帧: {(t1 - t0) / 200 * 1000:.2f} ms/次")
print("J4 cmd =", round(w.follower_cmd["joint4"], 1),
      "| 输入框 =", w.target_spins["joint4"].value())
print("safety:", w._safety_text[:40] or "(无)")
PY

timeout 120 ./.venv/bin/python /tmp/bench_drag.py 2>&1 | tail -4
