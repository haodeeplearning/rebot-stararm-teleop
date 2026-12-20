#!/bin/bash
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"
pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock

cat > /tmp/demo_gripper.py <<'PY'
import sys
import time

sys.path.insert(0, ".")
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from app.model import Model
from main import URDF, MainWindow

app = QApplication(sys.argv)
win = MainWindow(Model.from_urdf(URDF))
win.show()
win.follower_mode.setCurrentIndex(0)
win.btn_sim.setChecked(True)
win.source_combo.setCurrentIndex(1)
win.sliders["joint6"].setValue(450)
win.gripper_slider.setValue(300)


def tick():
    win._on_tick()


timer = QTimer()
timer.timeout.connect(tick)
timer.start(16)


def shot():
    win.grab().save("/tmp/demo_gripper.png")
    print("J6 =", round(win.follower_cmd["joint6"], 1),
          "| 夹爪 =", round(win.gripper_cmd, 1), "mm")
    app.quit()


QTimer.singleShot(6000, shot)
app.exec()
PY

nohup ./.venv/bin/python /tmp/demo_gripper.py > /tmp/demo.log 2>&1 &
sleep 9
cat /tmp/demo.log | tail -3
ls -l /tmp/demo_gripper.png 2>/dev/null | awk '{print "shot", $5}'
