import sys
import time

sys.path.insert(0, r"C:\Users\guan\Desktop\start_arm\pi_project")

from PySide6.QtWidgets import QApplication

from app.leader import JOINTS, LeaderReader
from app.mapper import Mapper
from app.model import Model
from main import URDF, MainWindow


class Sweep:
    """模拟主臂：报告 ±180 归一化后的角度。"""

    def __init__(self):
        self.v = {j: 0.0 for j in JOINTS}

    def read(self):
        out = {}
        for j in JOINTS:
            a = (self.v[j] + 180.0) % 360.0 - 180.0
            out[j] = a
        return out

    def close(self):
        pass


app = QApplication(sys.argv)
win = MainWindow(Model.from_urdf(URDF))
sweep = Sweep()
reader = LeaderReader(sweep, hz=200)
win.reader = reader
win.source_combo.setCurrentIndex(0)
win.mapper.reset()


def tick(seconds):
    end = time.time() + seconds
    while time.time() < end:
        win._on_tick()
        time.sleep(0.01)


tick(0.3)
print("接合:", win.mapper.engaged)

for name, key, path in (
    ("J2", "joint2", [170, 175, 179, 180, 181, 185, 190, 200]),
    ("J3", "joint3", [-170, -175, -179, -180, -181, -185, -190]),
):
    print(f"--- {name} ---")
    for angle in path:
        sweep.v[key] = angle
        time.sleep(0.05)
        tick(0.05)
        print(
            f"  主臂 {angle:+.0f} → 读数 {reader.angles[key]:+.1f}"
            f" | 从臂目标 {win.follower_target[key]:+.1f}"
            f" | cmd {win.follower_cmd[key]:+.1f}"
        )
    sweep.v[key] = 0.0
    tick(0.3)

reader.stop()
