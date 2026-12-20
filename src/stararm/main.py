"""Star Arm 102-FL 上位机入口。"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from PySide6.QtGui import QFont
from PySide6.QtWidgets import QApplication

from app.main_window import MainWindow
from app.urdf_model import RobotModel

URDF = Path(__file__).resolve().parent / "assets" / "ros2" / "urdf" / "star-arm-102.urdf"


def main() -> int:
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei UI", 10))
    model = RobotModel.from_urdf(URDF)
    window = MainWindow(model)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
