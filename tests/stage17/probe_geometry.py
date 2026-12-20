import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"
ROBOT = Path(r"C:\Users\guan\Desktop\robot")
PI = ROBOT / "src" / "pi_project"
sys.path.insert(0, str(PI))
from PySide6.QtWidgets import QApplication
import main as rebot_main
import unified
from app.model import Model
from starapp.urdf_model import RobotModel

unified.ArmGLView = rebot_main._NullView
app = QApplication([])
u = PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf"
s = ROBOT / "src" / "stararm" / "assets" / "urdf" / "stararm102_fl_description.urdf"
w = unified.UnifiedWindow(Model.from_urdf(u), RobotModel.from_urdf(s), Model.from_urdf(s))
w.resize(1440, 900)
w.show()
for _ in range(20):
    app.processEvents()
print("window", w.width(), w.height())
print("left", w.tabs.parentWidget().width())
print("tabs", w.tabs.width(), "right_stack", w.right_stack.width())
print("star_view", w.star_view.width(), "rebot_view", w.teleop.view.width())
print("page0 minHint", w.tabs.widget(0).sizeHint())
print("page1 minHint", w.tabs.widget(1).sizeHint())
