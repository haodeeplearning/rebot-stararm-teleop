"""统一控制台：一个控制区（对象 + 仿真/真机）+ 两台臂的 3D / 监控常驻。

┌──────────────────────────────────────────────────────────────────────────────┐
│ 控制对象 [Star Arm ▾]  模式 [仿真 ▾]        [Star Arm 上使能] [reBot 上使能] │
│ 初始位置 [设置] [恢复] [全部归零]  已记录 · 12-03 20:46                        │
├──────────────────────────────┬────────────────────────┬──────────────────────┤
│ 控制区（按对象切换）           │ Star Arm 3D             │ 主臂电流（mA）        │
│  · Star Arm：七轴滑块          ├────────────────────────┼──────────────────────┤
│  · reBot：六轴 + 夹爪          │ reBot 3D                │ 从臂力矩（Nm）        │
│  · 主臂跟随：主臂/从臂状态      │                         │                      │
│ 接口：Star Arm 串口 / reBot CAN │                         │                      │
│ 状态 / 日志                    │                         │                      │
└──────────────────────────────┴────────────────────────┴──────────────────────┘

三块 3D / 监控永远同时显示；控制区只显示当前选中的对象。
Star Arm 串口只由 Star Arm 面板持有：主臂跟随时由它把角度喂给 reBot 映射
（`leader_provider`），不再让遥操作页自己开串口，避免两边抢设备。

接口只有这一处：Star Arm 串口、reBot CAN 各有自己的「连接 / 断开」。
连接设备和上下使能全部由用户手点，程序不代点；「恢复初始位置 / 全部归零」
只在「已连接 + 已上使能」的臂上跑，缺哪台就只动另一台（并在确认框里写清楚）。
两台共用的姿态文件路径直接显示在按钮右边（悬停看全路径）。
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SRC = ROOT.parent
sys.path.insert(0, str(ROOT))

import main as rebot_main  # noqa: E402
from app import initial_pose as pose_book  # noqa: E402
from app.glview import ArmGLView  # noqa: E402
from app.model import Model  # noqa: E402
from app.rt_client import (  # noqa: E402
    ProxyFollower,
    ProxyLeaderReader,
    ProxyMapper,
    ProxyStarBackend,
    RTClient,
)
from app.rt_shm import RTSetpoint  # noqa: E402
from starapp.main_window import (  # noqa: E402
    LEADER_HZ_CHOICES,
    MainWindow as StarArmWindow,
    leader_hz,
)
from starapp.urdf_model import RobotModel  # noqa: E402

from PySide6.QtCore import Qt, QTimer  # noqa: E402
from PySide6.QtGui import QFont, QSurfaceFormat  # noqa: E402
from PySide6.QtWidgets import (  # noqa: E402
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

REBOT_URDF = ROOT / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf"
# 必须和界面角度约定配套：starapp 的 UI_TO_MODEL 符号、LINK_COLORS、
# backend.CHANNELS 的量程，全部是按 ROS2 这份标定的（见 starapp/main_window.py:167、
# starapp/backend.py:59，单臂版 stararm/main.py 也加载这一份）。
# 早前这里误指向 FL 版：FK 实测 J1/J2/J3/J5/J6 完全一致（0.00°），但
# J4 差 90°（末端偏 265 mm）、夹爪差 120° —— 3D 里这两根是镜像的。
# 对比脚本：tmp/urdf_compare.py
STAR_URDF = SRC / "stararm" / "assets" / "ros2" / "urdf" / "star-arm-102.urdf"

STYLE = """
QPushButton#bigEnable {
    border: none; border-radius: 10px; color: white;
    font-size: 13pt; font-weight: 600; padding: 8px 16px;
    background: #16a34a;
}
QPushButton#bigEnable[state="on"] { background: #dc2626; }
QPushButton#bigEnable[state="sim"] { background: #cbd5e1; color: #5b6472; }
QPushButton#bigEnable:hover { background: #15803d; }
QPushButton#bigEnable[state="on"]:hover { background: #b91c1c; }
QPushButton#bigEnable:disabled { background: #e2e8f0; color: #94a3b8; }
QLabel#banner {
    background: #fff7ed; border: 1px solid #fed7aa; border-radius: 8px;
    padding: 6px 10px; color: #9a3412;
}
QLabel#pageTitle { font-size: 12pt; font-weight: 600; color: #0f172a; }
QLabel#flow {
    background: #eff6ff; border: 1px solid #bfdbfe; border-radius: 8px;
    padding: 6px 10px; color: #1d4ed8; font-weight: 600;
}
QPlainTextEdit#log {
    background: #0f172a; color: #cbd5e1; border-radius: 8px;
    font-family: "Cascadia Mono", "Consolas", monospace; font-size: 9pt;
}
QPushButton {
    background: #ffffff; border: 1px solid #d9dee7; border-radius: 8px;
    padding: 6px 12px; color: #374151;
}
QPushButton:hover { background: #f5f7fa; border-color: #c3cad6; }
QPushButton:disabled { background: #f3f4f7; color: #a3aab5; border-color: #e9ecf1; }
QComboBox {
    background: #ffffff; border: 1px solid #d9dee7; border-radius: 8px;
    padding: 4px 8px;
}
QGroupBox {
    background: #ffffff; border: 1px solid #e3e7ee; border-radius: 12px;
    margin-top: 16px; padding: 10px; font-weight: 600; color: #374151;
}
QGroupBox::title {
    subcontrol-origin: margin; left: 12px; padding: 0 6px;
    color: #64748b; font-size: 9.5pt;
}
QLabel#hint { color: #6b7280; font-size: 9pt; }
"""


def _detach(widget: QWidget) -> QWidget:
    parent = widget.parentWidget()
    if parent is not None and parent.layout() is not None:
        parent.layout().removeWidget(widget)
    widget.setParent(None)
    return widget


def _group_around(widget: QWidget) -> QWidget:
    node = widget
    while node is not None and not isinstance(node, QGroupBox):
        node = node.parentWidget()
    return node if node is not None else widget


def _scroll(widget: QWidget) -> QScrollArea:
    area = QScrollArea()
    area.setWidgetResizable(True)
    area.setFrameShape(QFrame.Shape.NoFrame)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
    area.setWidget(widget)
    return area


class UnifiedWindow(QMainWindow):
    # 上使能前判断「主从姿态是否一致」的容差：2° 基本就是舵机回差
    ALIGN_TOL_DEG = 2.0
    ALIGN_TOL_MM = 3.0

    def __init__(self, rebot_model: Model, star_robot: RobotModel, star_gl_model: Model) -> None:
        super().__init__()
        self.setWindowTitle("reBot 遥操作 + Star Arm（一个控制台，两台臂）")
        self.setStyleSheet(STYLE)

        self.teleop = rebot_main.MainWindow(rebot_model)
        self.star = StarArmWindow(star_robot, with_3d=False)

        self.rt_client: RTClient | None = None
        if os.environ.get("REBOT_RT_PROC", "1").strip() != "0":
            try:
                self.rt_client = RTClient(
                    {
                        "signs_file": str(rebot_main.SIGNS_FILE),
                        "leader_hz": float(getattr(self.star, "_leader_hz", leader_hz())),
                    }
                )
                # 停止进程内 TeleopLoop，把 A/B/C 三线程全部交给 rt_core 独立子进程
                if self.teleop.control is not None:
                    self.teleop.control.stop()
                    try:
                        self.teleop.control.join(timeout=1.0)
                    except RuntimeError:
                        pass
                    self.teleop.control = None
                self.teleop._rt_managed = True
                self.teleop.follower = ProxyFollower(self.rt_client)
                self.teleop.follower.on_torque_sample = self.teleop._on_follower_torque
                self.teleop.mapper = ProxyMapper(self.rt_client, self.teleop.mapper)
                self.teleop._rt_sync_hook = self._sync_rt_process

                self.star._stop_leader_reader()
                self.star.backend = ProxyStarBackend(self.rt_client)
                self.star._leader_reader_factory = (
                    lambda _b, hz: ProxyLeaderReader(self.rt_client, hz)
                )
            except Exception as exc:
                print(f"[rt] 独立实时子进程启动失败，退回单进程模式：{exc}", flush=True)
                self.rt_client = None

        # 接口盒子在这里：仿真模式下也允许「刷新接口 / 连接」（点了会先切到真机）
        self.star.allow_connect_in_sim = True
        self.star._apply_state()        # 面板 __init__ 里那趟还是旧规矩，重刷一次
        self.star_view = ArmGLView(star_gl_model)
        self.star.view3d = self.star_view
        self.star._update_pose()

        self._applying = False
        self._damping = False
        self._flow = ""
        self._pending = None
        self._last_log = ""
        self._count_left = 0
        self._count_then = None
        self._count_label = ""
        self._after_align = False
        self._align_prompted = False      # 姿态不一致的弹窗只弹一次（切页/接合后重置）
        self._countdown_timer = QTimer(self)
        self._countdown_timer.setInterval(1000)
        self._countdown_timer.timeout.connect(self._on_countdown)

        self._build_ui()
        self._wire()

        self.teleop.leader_provider = self._leader_from_panel
        # 力矩图标题里要写清楚这一张是哪个回读档位跑的，否则四张图分不清谁是谁
        self.teleop.leader_rate_source = self._leader_rate_info
        self.teleop.on_pose_saved = self._on_teleop_pose_saved
        self.star.on_pose_saved = self._on_star_pose_saved
        self._refresh_pose_label()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._on_ui_tick)
        self._timer.start(300)
        self._ui_tick = 0

        self._apply_mode(sim=True)
        self._apply_target()

        if os.environ.get("REBOT_UI_GEOM"):
            QTimer.singleShot(2500, self._dump_geom)
        if os.environ.get("REBOT_UI_SHOT"):
            QTimer.singleShot(3500, self._save_shot)

    # ------------------------------------------------------------------ UI
    def _build_ui(self) -> None:
        # ---------------- 从两块面板里取出要用的控件，其余重复项隐藏
        star_control = _detach(self.star.left_box)
        for widget in (
            self.star.mode_combo,
            self.star.label_status,
            self.star.btn_enable,
            self.star.btn_set_initial,
            self.star.btn_goto_initial,
            self.star.btn_factory_zero,
            self.star.label_initial,
            self.star.port_box,
        ):
            widget.hide()

        star_monitor = _detach(_group_around(self.star.current_plot))
        self.port_combo = _detach(self.star.port_combo)
        self.btn_port_refresh = _detach(self.star.btn_refresh)
        self.btn_port_connect = _detach(self.star.btn_connect)
        self.btn_port_disconnect = _detach(self.star.btn_disconnect)

        teleop_central = self.teleop.centralWidget()
        rebot_panel = _detach(teleop_central.layout().itemAt(0).widget())
        rebot_view = _detach(self.teleop.view)
        torque = _detach(self.teleop.torque_plot)
        torque.setMinimumHeight(120)
        torque.setMaximumHeight(16777215)     # 单独窗口里限高 190，这里让它铺满格子
        torque_box = QGroupBox("从臂力矩（Nm，实时）")
        torque_layout = QVBoxLayout(torque_box)
        torque_layout.setContentsMargins(6, 18, 6, 6)
        torque_layout.addWidget(torque)

        self.can_combo = _detach(self.teleop.can_combo)
        # 接口只有这里是唯一入口：连接 / 断开都由用户自己点，程序任何地方都不代点
        self.btn_can_connect = QPushButton("连接")
        self.btn_can_disconnect = QPushButton("断开")
        for button in (self.btn_can_connect, self.btn_can_disconnect):
            button.setMinimumWidth(64)
        follower_box = _group_around(self.teleop.btn_follower)
        follower_box.hide()
        for widget in (
            self.teleop.btn_follower,
            self.teleop.leader_box,
            self.teleop.status_label,
            self.teleop.btn_cal,
            self.teleop.btn_zero,
        ):
            widget.hide()
        for index in (1, 2):                      # 控制源/模式 行、状态胶囊+仿真按钮 行
            row = rebot_panel.layout().itemAt(index).layout()
            if row is not None:
                for i in range(row.count()):
                    item = row.itemAt(i).widget()
                    if item is not None:
                        item.hide()
        self.follow_leader = _detach(self.teleop.leader_text)

        # 面板底部那句「滑块手动 / 主臂跟随」的老提示，换成当前界面的说法
        try:
            hint_item = rebot_panel.layout().itemAt(8).widget()
            if isinstance(hint_item, QLabel):
                hint_item.setText(
                    "reBot：拖滑块或输入目标角，按每轴最大角速度平滑运动；"
                    "「反向」用于两臂方向不一致的轴。"
                )
        except Exception:
            pass

        # ---------------- 顶部：对象 / 模式 / 两个大按钮 / 初始位置
        self.target_combo = QComboBox()
        for key, text in (("star", "Star Arm"), ("rebot", "reBot"), ("follow", "主臂跟随")):
            self.target_combo.addItem(text, key)
        self.target_combo.setMinimumWidth(130)

        self.mode_combo = QComboBox()
        self.mode_combo.addItem("仿真", True)
        self.mode_combo.addItem("真机", False)
        self.mode_combo.setMinimumWidth(100)

        # 主臂回读节拍（docx/28 的实验台）：四档，改完当场生效，不用重连、不用改环境变量
        self.hz_combo = QComboBox()
        for hz in LEADER_HZ_CHOICES:
            self.hz_combo.addItem(f"{hz:.0f} Hz", float(hz))
        index = self.hz_combo.findData(float(getattr(self.star, "_leader_hz", leader_hz())))
        self.hz_combo.setCurrentIndex(index if index >= 0 else self.hz_combo.findData(100.0))
        self.hz_combo.setMinimumWidth(88)
        self.hz_combo.setToolTip(
            "主臂串口回读节拍。越高越跟手，也越吃 USB 和 GIL；"
            "200 Hz 已贴着硬件上限（背靠背实测 208.5 Hz），实际会跑在 170 Hz 上下。"
        )
        # 实测值：只数真正拿到完整帧的轮次（超时/半帧不算），诚实反映这一档跑得动跑不动
        self.label_leader_rate = QLabel("—")
        self.label_leader_rate.setObjectName("hint")
        self.label_leader_rate.setMinimumWidth(76)
        self.label_leader_rate.setToolTip(
            "最近 0.4 秒里真正回读到完整帧的次数，取最近 3 个窗口的中位数（docx/32）"
        )

        self.btn_star_enable = QPushButton("Star Arm 上使能")
        self.btn_star_enable.setObjectName("bigEnable")
        self.btn_star_enable.setMinimumSize(158, 46)
        self.btn_rebot_enable = QPushButton("reBot 上使能")
        self.btn_rebot_enable.setObjectName("bigEnable")
        self.btn_rebot_enable.setMinimumSize(158, 46)

        self.btn_pose_set = QPushButton("设置初始位置")
        self.btn_pose_goto = QPushButton("恢复初始位置")
        self.btn_pose_zero = QPushButton("全部归零")
        for button in (self.btn_pose_set, self.btn_pose_goto, self.btn_pose_zero):
            button.setMinimumHeight(32)
        self.label_pose = QLabel("未设置")
        self.label_pose.setObjectName("hint")
        self.label_pose.setWordWrap(True)
        # 配置文件到底在哪：路径直接挂在界面上，不用再翻文档
        self.label_pose_path = QLabel("")
        self.label_pose_path.setObjectName("hint")
        self.label_pose_path.setToolTip("两台臂共用的初始位置文件")

        row_a = QHBoxLayout()
        row_a.setSpacing(8)
        row_a.addWidget(QLabel("控制对象"))
        row_a.addWidget(self.target_combo)
        row_a.addSpacing(8)
        row_a.addWidget(QLabel("模式"))
        row_a.addWidget(self.mode_combo)
        row_a.addStretch(1)
        row_a.addWidget(self.btn_star_enable)
        row_a.addWidget(self.btn_rebot_enable)

        row_b = QHBoxLayout()
        row_b.setSpacing(8)
        row_b.addWidget(self.btn_pose_set)
        row_b.addWidget(self.btn_pose_goto)
        row_b.addWidget(self.btn_pose_zero)
        row_b.addWidget(self.label_pose, 1)

        header = QWidget()
        header_layout = QVBoxLayout(header)
        header_layout.setContentsMargins(0, 0, 0, 0)
        header_layout.setSpacing(6)
        header_layout.addLayout(row_a)
        header_layout.addLayout(row_b)

        # ---------------- 控制区（按对象切换的页面）
        self.banner = QLabel("")
        self.banner.setObjectName("banner")
        self.banner.setWordWrap(True)
        self.banner.hide()

        # 倒计时 / 正在运动 / 已到位：这些提示不能被状态栏刷掉，单独一行
        self.label_flow = QLabel("")
        self.label_flow.setObjectName("flow")
        self.label_flow.setWordWrap(True)
        self.label_flow.hide()

        follow_page = QWidget()
        follow_layout = QVBoxLayout(follow_page)
        follow_layout.setContentsMargins(4, 4, 4, 4)
        follow_title = QLabel("主臂跟随（Star Arm → reBot）")
        follow_title.setObjectName("pageTitle")
        self.follow_state = QLabel("")
        self.follow_state.setObjectName("hint")
        self.follow_state.setWordWrap(True)
        self.follow_why = QLabel("")
        self.follow_why.setObjectName("hint")
        self.follow_why.setWordWrap(True)
        follow_hint = QLabel(
            "进入「主臂跟随」后，只要两台都就绪就会自动以当前姿态接合，"
            "不需要先「设置初始位置」；接合后手掰 Star Arm，reBot 按每轴最大角速度跟着走。\n"
            "点「reBot 上使能」时会先查两台姿态是否一致：不一致会问你，"
            "选「移动并上使能」才会上使能并在 3 秒后以 30°/s 对齐。\n"
            "想两台一起回到记下的姿态，再点顶部「恢复初始位置」。"
        )
        follow_hint.setObjectName("hint")
        follow_hint.setWordWrap(True)
        follow_layout.addWidget(follow_title)
        follow_layout.addWidget(self.follow_leader)
        follow_layout.addWidget(self.follow_state)
        follow_layout.addWidget(self.follow_why)
        follow_layout.addWidget(follow_hint)
        follow_layout.addStretch(1)

        self.control_stack = QStackedWidget()
        self.control_stack.addWidget(_scroll(star_control))
        self.control_stack.addWidget(_scroll(rebot_panel))
        self.control_stack.addWidget(follow_page)
        # 让两套界面各自的配色跟着控件走（QSS 只对后代生效）
        star_control.setStyleSheet(self.star.styleSheet())
        rebot_panel.setStyleSheet(self.teleop.styleSheet())

        # ---------------- 接口
        iface = QGroupBox("接口")
        iface_layout = QVBoxLayout(iface)
        iface_layout.setContentsMargins(10, 16, 10, 6)
        iface_layout.setSpacing(4)
        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("Star Arm"))
        port_row.addWidget(self.port_combo, 1)
        port_row.addWidget(self.btn_port_refresh)
        port_row.addWidget(self.btn_port_connect)
        port_row.addWidget(self.btn_port_disconnect)
        can_row = QHBoxLayout()
        can_row.addWidget(QLabel("reBot CAN"))
        can_row.addWidget(self.can_combo, 1)
        can_row.addWidget(self.btn_can_connect)
        can_row.addWidget(self.btn_can_disconnect)
        self.label_can_state = QLabel("未连接")
        self.label_can_state.setObjectName("hint")
        can_row.addWidget(self.label_can_state)
        iface_layout.addLayout(port_row)
        iface_layout.addLayout(can_row)
        # 回读节拍：跟串口设置放一起，别去挤标题栏（标题栏那两个大按钮会被压扁）
        rate_row = QHBoxLayout()
        rate_row.addWidget(QLabel("主臂回读"))
        rate_row.addWidget(self.hz_combo)
        rate_row.addWidget(self.label_leader_rate)
        rate_hint = QLabel("节拍越高越跟手，也越吃 USB/CPU")
        rate_hint.setObjectName("hint")
        rate_row.addWidget(rate_hint)
        rate_row.addStretch(1)
        iface_layout.addLayout(rate_row)
        iface_layout.addWidget(self.label_pose_path)

        # ---------------- 状态 / 日志
        log_box = QGroupBox("状态 / 日志")
        log_layout = QVBoxLayout(log_box)
        log_layout.setContentsMargins(8, 16, 8, 6)
        self.log_view = QPlainTextEdit()
        self.log_view.setObjectName("log")
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(400)
        self.log_view.setMinimumHeight(86)
        log_layout.addWidget(self.log_view)
        log_box.setMaximumHeight(170)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(6)
        left_layout.addWidget(header)
        left_layout.addWidget(self.banner)
        left_layout.addWidget(self.label_flow)
        left_layout.addWidget(self.control_stack, 1)
        left_layout.addWidget(iface)
        left_layout.addWidget(log_box, 0)
        left.setMinimumWidth(640)
        left.setMaximumWidth(740)
        # 力矩监控是这次实验的主看板：整列给宽（340~430 → 520~900），高度也多分一点
        star_monitor.setMinimumWidth(520)
        star_monitor.setMaximumWidth(900)
        torque_box.setMinimumWidth(520)
        torque_box.setMaximumWidth(900)

        # ---------------- 右边：3D / 监控 2×2，始终同时显示
        page = QWidget()
        grid = QGridLayout(page)
        grid.setContentsMargins(8, 8, 8, 8)
        grid.setSpacing(8)
        grid.addWidget(left, 0, 0, 2, 1)
        grid.addWidget(self.star_view, 0, 1)
        grid.addWidget(star_monitor, 0, 2)
        grid.addWidget(rebot_view, 1, 1)
        grid.addWidget(torque_box, 1, 2)
        grid.setColumnStretch(0, 0)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 0)
        grid.setColumnMinimumWidth(0, 640)
        grid.setColumnMinimumWidth(2, 520)
        # 力矩那行多给一点高度（原来 1:1），波形才拉得开
        grid.setRowStretch(0, 2)
        grid.setRowStretch(1, 3)
        self.setCentralWidget(page)

    def _wire(self) -> None:
        self.target_combo.currentIndexChanged.connect(self._on_target_combo)
        self.mode_combo.currentIndexChanged.connect(self._on_mode_combo)
        self.hz_combo.currentIndexChanged.connect(self._on_leader_hz)
        self.btn_star_enable.clicked.connect(self._on_big_star)
        self.btn_rebot_enable.clicked.connect(self._on_big_rebot)
        self.btn_pose_set.clicked.connect(self._on_pose_set)
        self.btn_pose_goto.clicked.connect(self._on_pose_goto)
        self.btn_pose_zero.clicked.connect(self._on_pose_zero)
        self.btn_can_connect.clicked.connect(self._on_can_connect)
        self.btn_can_disconnect.clicked.connect(self._on_can_disconnect)

        # 先把面板自带的槽摘掉，再接统一入口。
        # 顺序不能反：disconnect() 不带参数会清掉这个信号上的**所有**槽，
        # 先 connect 再 disconnect 会把刚接上的入口一起删掉 ——
        # 之前「点连接没反应」就是这个原因。
        for button in (self.star.btn_connect, self.teleop.btn_connect):
            try:
                button.clicked.disconnect()
            except Exception:
                pass
        self.btn_port_connect.clicked.connect(self._on_interface_connect)
        self.teleop.btn_connect.clicked.connect(self._on_interface_connect)
        self.teleop.on_leader_monitor = self._feed_star_currents

    # ------------------------------------------------------------------ 模式 / 对象
    def _is_sim(self) -> bool:
        return bool(self.mode_combo.currentData())

    def _target(self) -> str:
        return self.target_combo.currentData() or "star"

    def _hardware_powered(self) -> bool:
        if self.star.backend.enabled:
            return True
        return bool(self.teleop.follower.connected and self.teleop.follower.enabled)

    def _mode_switch_blocked(self) -> str:
        """切仿真/真机前必须先放手：串口还连着也会被断开卸力。"""
        if self.star.backend.enabled:
            return "Star Arm 正在使能"
        if self.star.backend.connected:
            return "Star Arm 串口还连着"
        if self.teleop.follower.connected and self.teleop.follower.enabled:
            return "reBot 正在使能"
        if self.teleop.follower.connected:
            return "reBot 的 CAN 还连着（要断开才能切模式）"
        return ""

    def _on_mode_combo(self) -> None:
        if self._applying:
            return
        reason = self._mode_switch_blocked()
        if reason:
            self._revert_mode()
            QMessageBox.warning(
                self,
                "先断开 / 下使能",
                f"{reason}：切模式会断开设备（Star Arm 会卸力，扶好）。\n"
                "先点右上角「下使能」、或在「接口」里「断开」，再切换仿真 / 真机。",
            )
            return
        self._apply_mode(sim=self._is_sim())

    def _revert_mode(self) -> None:
        self._applying = True
        try:
            self.mode_combo.setCurrentIndex(0 if self.star._mode() == "sim" else 1)
        finally:
            self._applying = False

    def _apply_mode(self, sim: bool) -> None:
        target = 0 if sim else 1
        if self.star.mode_combo.currentIndex() != target:
            self.star.mode_combo.blockSignals(True)
            self.star.mode_combo.setCurrentIndex(target)
            self.star.mode_combo.blockSignals(False)
            self.star._on_mode_changed()
        if self.teleop.follower_mode.currentIndex() != target:
            self.teleop.follower_mode.blockSignals(True)
            self.teleop.follower_mode.setCurrentIndex(target)
            self.teleop.follower_mode.blockSignals(False)
            self.teleop._internal_switch = True
            try:
                self.teleop._on_follower_mode_changed()
            finally:
                self.teleop._internal_switch = False
        # 从臂面板自己那个「主臂 仿真/真机」下拉框（hidden）也要跟着走，
        # 它的状态文本还在用这个值判断，否则连上了也写「主臂：仿真」
        if self.teleop.mode_combo.currentIndex() != target:
            self.teleop.mode_combo.blockSignals(True)
            self.teleop.mode_combo.setCurrentIndex(target)
            self.teleop.mode_combo.blockSignals(False)
            self.teleop._on_mode_changed()
        # 换仿真/真机等于换了一套参考：映射先解开，进跟随时按当前姿态重新接合
        self.teleop.mapper.disengage()
        self.teleop.calibrated = False
        if sim:
            # 仿真没有「使能」这回事：直接让从臂仿真跑起来，速度限制照常
            if not (self.teleop.sim_follower and self.teleop.sim_enabled):
                self.teleop.sim_follower = True
                self.teleop.sim_enabled = True
                self.teleop._update_pill()
                self.teleop._refresh_state()
        self._damping = False
        self._apply_target()

    def _on_target_combo(self) -> None:
        if self._applying:
            return
        if self._target() == "follow" and self.star.backend.enabled:
            self._revert_target()
            QMessageBox.warning(
                self,
                "先给 Star Arm 下使能",
                "主臂跟随时要用手掰 Star Arm，它现在还是位置保持（硬的）。\n"
                "先点右上角「Star Arm 下使能」（会卸力，扶好），再切到主臂跟随。",
            )
            return
        self._apply_target()

    def _revert_target(self) -> None:
        index = self.target_combo.findData("star" if self.star.backend.enabled else "rebot")
        self._applying = True
        try:
            self.target_combo.setCurrentIndex(max(0, index))
        finally:
            self._applying = False

    def _apply_target(self) -> None:
        target = self._target()
        sim = self._is_sim()
        if not self._flow and not self._count_left:
            self._status_line("")
        if target != "follow" and self.teleop.mapper.engaged:
            # 离开跟随：映射作废，下次进来按当时的姿态重新接合（不会拉回老参考）
            self.teleop.mapper.disengage()
            self.teleop.calibrated = False
        if target != "follow":
            self._align_prompted = False
        if target == "star":
            self.control_stack.setCurrentIndex(0)
            self.banner.hide()
            self.teleop._set_source(1)
        elif target == "rebot":
            self.control_stack.setCurrentIndex(1)
            self.banner.hide()
            self.teleop._set_source(1)
        else:
            self.teleop._set_source(0)
            if sim:
                # 仿真里没有真手：用 Star Arm 的滑块当「手」，3D 跟着动，reBot 跟着走
                self.control_stack.setCurrentIndex(0)
                self.banner.setText(
                    "主臂跟随（仿真）：拖动下面的 Star Arm 滑块＝手掰主臂，reBot 会跟着走。"
                )
                self.banner.show()
            else:
                self.control_stack.setCurrentIndex(2)
                self.banner.hide()
        self._update_big_buttons()

    # ------------------------------------------------------------------ 两个大按钮
    def _on_big_star(self) -> None:
        if self._is_sim():
            return
        if self._target() == "follow":
            if not self.star.backend.enabled:
                QMessageBox.information(
                    self,
                    "主臂跟随中",
                    "主臂跟随时 Star Arm 要保持阻尼（能掰、撑得住），不在这里上使能。",
                )
                return
            # 恢复/归零之后主臂是位置保持：这里就是「下使能 → 回阻尼」的入口
            self.star._on_enable_clicked()
            self._damping = False
            self._update_big_buttons()
            self.star.statusBar().showMessage(
                "Star Arm 已下使能：下一拍自动回到阻尼，并按当时的姿态接合映射"
            )
            return
        if not self.star.backend.connected:
            QMessageBox.warning(
                self, "Star Arm 未连接", "先在下面「接口」里选好串口，点「连接」。"
            )
            return
        self.star._on_enable_clicked()
        self._damping = False
        self._update_big_buttons()

    def _on_big_rebot(self) -> None:
        if self._is_sim():
            return
        follower = self.teleop.follower
        if not follower.connected:
            # 以前这里会顺手连 CAN 再使能；现在连接只能用户自己在「接口」里点
            QMessageBox.information(
                self,
                "reBot 还没连接",
                "先在下面「接口」里点 reBot 的「连接」（选 can0），"
                "连上之后再点这个「reBot 上使能」。\n\n"
                "程序不会替你连接设备，也不会替你上使能。",
            )
            return
        if follower.enabled:
            # 直接走「下使能」那条路（不依赖按钮的 checked 状态）
            self.teleop._on_sim_run_toggled(False)
            self._update_big_buttons()
            self._sync_iface()
            return
        if self._target() == "follow":
            self._enable_rebot_for_follow()
            return
        reason = self.teleop.enable_follower_now()
        if reason:
            QMessageBox.warning(self, "reBot 上使能失败", reason)
        self._update_big_buttons()
        self._sync_iface()

    def _pose_diffs(
        self,
        leader: dict[str, float],
        expected: dict[str, float],
        actual: list[float] | None,
        grip_now: float | None,
    ) -> list[str]:
        """主从姿态差：返回超过容差的轴（空列表 = 一致，可以直接上使能跟随）。"""
        diffs: list[str] = []
        if not actual or len(actual) < len(rebot_main.JOINTS):
            diffs.append("从臂暂无新鲜位置反馈（可能未响应或超时），无法校验姿态")
        else:
            for index, joint in enumerate(rebot_main.JOINTS):
                now = float(actual[index])
                delta = now - float(expected.get(joint, 0.0))
                if abs(delta) > self.ALIGN_TOL_DEG:
                    diffs.append(
                        f"{joint.replace('joint', 'J')}　主臂 {float(leader.get(joint, 0.0)):+.1f}°"
                        f"　从臂 {now:+.1f}°　差 {delta:+.1f}°"
                    )
        if grip_now is not None:
            grip_want = float(expected.get("gripper", 0.0))
            if abs(grip_now - grip_want) > self.ALIGN_TOL_MM:
                diffs.append(
                    f"夹爪　主臂 {grip_want:.1f}mm　从臂 {grip_now:.1f}mm"
                    f"　差 {grip_now - grip_want:+.1f}mm"
                )
        return diffs

    def _enable_rebot_for_follow(self) -> None:
        """主臂跟随时上使能：先查主从姿态是否一致，不一致就让用户选「移动/取消」。"""
        teleop = self.teleop
        leader = self._leader_from_panel() if self.star.backend.connected else None
        # 上使能前先作废旧映射：旧参考 + 被挪过的从臂 = 一使能就窜
        teleop.mapper.disengage()
        teleop.calibrated = False

        if not leader:
            answer = QMessageBox.question(
                self,
                "拿不到主臂姿态",
                "Star Arm 未连接或没有回读，无法确认主从姿态是否一致。\n\n"
                "只上使能（原地保持）？这样不会接合映射；等你连上主臂、"
                "切到主臂跟随时，再按当时的姿态接合。",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            )
            if answer == QMessageBox.StandardButton.Yes:
                reason = teleop.enable_follower_now()
                if reason:
                    QMessageBox.warning(self, "reBot 上使能失败", reason)
            self._update_big_buttons()
            self._sync_iface()
            return

        if not teleop._follower_is_sim() and teleop.follower.positions_deg() is None:
            QMessageBox.warning(
                self,
                "拿不到从臂反馈",
                "从臂暂无新鲜位置反馈（可能超时或电机未响应），禁止上使能。",
            )
            self._update_big_buttons()
            self._sync_iface()
            return

        expected = teleop.initial_follower_pose(leader)
        diffs = self._pose_diffs(
            leader,
            expected,
            teleop.follower.positions_deg(),
            teleop.follower.grip_mm(),
        )

        if not diffs:
            reason = teleop.enable_follower_now()
            if reason:
                QMessageBox.warning(self, "reBot 上使能失败", reason)
            else:
                teleop.mapper.engage(leader, teleop.follower_cmd)
                teleop.calibrated = True
                self.star.statusBar().showMessage("主从姿态一致：已上使能并接合，可以手掰主臂")
            self._update_big_buttons()
            self._sync_iface()
            return

        box = QMessageBox(self)
        box.setWindowTitle("主从姿态不一致")
        box.setIcon(QMessageBox.Icon.Warning)
        box.setText("主臂和从臂现在姿态不一致：")
        box.setInformativeText(
            "\n".join(diffs[:8])
            + ("\n…" if len(diffs) > 8 else "")
            + "\n\n是否让从臂以 30°/s 移动到与主臂一致的姿态？\n"
            "确认后先上使能（原地保持），3 秒后开始运动；期间点「reBot 下使能」可中止。"
        )
        move = box.addButton("移动并上使能", QMessageBox.ButtonRole.AcceptRole)
        box.addButton("取消（保持不使能）", QMessageBox.ButtonRole.RejectRole)
        box.exec()
        if box.clickedButton() is not move:
            self.star.statusBar().showMessage(
                "从臂保持未使能：先把两台姿态摆一致（用「设置初始位置」），再上使能跟随"
            )
            self._update_big_buttons()
            self._sync_iface()
            return

        reason = teleop.enable_follower_now()
        if reason:
            QMessageBox.warning(self, "reBot 上使能失败", reason)
            self._update_big_buttons()
            self._sync_iface()
            return
        self._flow = "reBot 对齐主臂姿态"
        self._set_pose_buttons(False)
        self._countdown(3, lambda: self._align_rebot(expected), "对齐主臂姿态")
        self._update_big_buttons()
        self._sync_iface()

    def _align_rebot(self, expected: dict[str, float]) -> None:
        """把从臂以 30°/s 摆成主臂此刻的姿态（不接合，到位后再接合）。"""
        reason = self.teleop.cal.start(
            expected,
            expected.get("gripper"),
            follower_only=True,
            note="已对齐到主臂姿态",
        )
        if reason:
            self._flow = ""
            self._set_pose_buttons(True)
            shown = "；".join(part.strip() for part in str(reason).splitlines() if part.strip())
            QMessageBox.warning(self, "从臂没有开始运动", shown)
            return
        self._after_align = True

    def _on_can_connect(self) -> None:
        if self.teleop.follower.connected:
            return
        if self._is_sim():
            # 连真机必须离开仿真：只切模式，不碰任何设备
            self._applying = True
            try:
                self.mode_combo.setCurrentIndex(1)
            finally:
                self._applying = False
            self._apply_mode(sim=False)
        self.teleop._on_follower_connect()
        self._sync_iface()

    def _on_can_disconnect(self) -> None:
        if not self.teleop.follower.connected:
            return
        if self.teleop.follower.enabled:
            QMessageBox.information(
                self,
                "先下使能",
                "reBot 还在使能状态：先点右上角「reBot 下使能」，再断开 CAN。",
            )
            return
        self.teleop._on_follower_connect()      # 已连接时这个入口就是断开
        self._sync_iface()

    def _sync_iface(self) -> None:
        follower = self.teleop.follower
        connected = follower.connected
        self.btn_can_connect.setEnabled(not connected)
        self.btn_can_disconnect.setEnabled(connected)
        self.label_can_state.setText(
            "已使能" if (connected and follower.enabled) else ("已连接" if connected else "未连接")
        )

    def _on_interface_connect(self) -> None:
        if self.star.backend.connected:
            return
        if self._is_sim():
            self._applying = True
            try:
                self.mode_combo.setCurrentIndex(1)
            finally:
                self._applying = False
            self._apply_mode(sim=False)
        self.star._on_connect_clicked()

    def _update_big_buttons(self) -> None:
        sim = self._is_sim()
        star_on = self.star.backend.enabled
        rebot_on = bool(self.teleop.follower.connected and self.teleop.follower.enabled)

        if sim:
            star_text, star_state, star_enabled = "Star Arm · 仿真", "sim", False
            rebot_text, rebot_state, rebot_enabled = "reBot · 仿真", "sim", False
        elif self._target() == "follow":
            # 恢复/归零后主臂是位置保持：这时按钮要能点，用来「下使能 → 回阻尼」
            if star_on:
                star_text, star_state, star_enabled = "Star Arm 下使能", "on", True
            else:
                star_text, star_state, star_enabled = "Star Arm · 阻尼", "sim", False
            rebot_text = "reBot 下使能" if rebot_on else "reBot 上使能"
            rebot_state, rebot_enabled = ("on" if rebot_on else "off"), True
        else:
            star_text = "Star Arm 下使能" if star_on else "Star Arm 上使能"
            star_state, star_enabled = ("on" if star_on else "off"), True
            rebot_text = "reBot 下使能" if rebot_on else "reBot 上使能"
            rebot_state, rebot_enabled = ("on" if rebot_on else "off"), True

        for button, text, state, enabled in (
            (self.btn_star_enable, star_text, star_state, star_enabled),
            (self.btn_rebot_enable, rebot_text, rebot_state, rebot_enabled),
        ):
            button.setText(text)
            button.setEnabled(enabled)
            if button.property("state") != state:
                button.setProperty("state", state)
                button.style().unpolish(button)
                button.style().polish(button)

    # ------------------------------------------------------------------ 初始位置
    def _refresh_pose_label(self) -> None:
        path = Path(self.teleop.pose_file)
        self.label_pose_path.setText(f"初始位置文件：{path}")
        self.label_pose_path.setToolTip(
            "两台臂共用的姿态文件（Star Arm 出厂刻度 + reBot 同一姿态）\n" + str(path)
        )

        document = pose_book.load(self.teleop.pose_file)
        angles = document.get("angles")
        if not angles:
            self.label_pose.setText("未设置：先把 Star Arm 摆好，再点「设置初始位置」")
            self.label_pose.setToolTip("")
            return
        follower = document.get("follower")
        derived = follower is None
        if derived:
            follower = self.teleop.initial_follower_pose(angles)
        stamp = document.get("time") or ""
        short = stamp[5:16] if len(stamp) >= 16 else (stamp or "已记录")
        suffix = "（reBot 姿态按当前映射换算）" if derived else ""
        self.label_pose.setText(f"已记录 · {short}{suffix}")
        self.label_pose.setToolTip(
            "Star Arm（舵机出厂刻度）：\n"
            + pose_book.summary(angles)
            + "\n\nreBot（同一姿态）：\n"
            + pose_book.follower_text(follower)
        )

    def _star_angles(self) -> tuple[dict[str, float] | None, str]:
        if self.star.backend.connected:
            return dict(self.star.current_angles()), "Star Arm 面板（真机）"
        if self._is_sim():
            return dict(self.star.current_angles()), "仿真（Star Arm 面板）"
        return None, ""

    def _on_star_pose_saved(self) -> None:
        self.teleop.reload_pose()
        self._refresh_pose_label()

    def _on_teleop_pose_saved(self) -> None:
        self.star.reload_initial_pose()
        self._refresh_pose_label()

    def _on_pose_set(self) -> None:
        if self._flow:
            return
        angles, source = self._star_angles()
        if angles is None:
            QMessageBox.warning(
                self,
                "没有 Star Arm 角度",
                "先在「接口」里连接 Star Arm，或者把模式切到仿真、用滑块摆好姿态。",
            )
            return
        angles = {
            joint: round(float(angles.get(joint, 0.0)), 1) for joint in pose_book.STAR_JOINTS
        }
        follower = self.teleop.initial_follower_pose(angles)

        box = QMessageBox(self)
        box.setWindowTitle("设置初始位置")
        box.setIcon(QMessageBox.Icon.Question)
        box.setText("把 Star Arm 现在这组出厂刻度记成两台的初始位置？")
        box.setInformativeText(
            f"数据来源：{source}\n\n"
            f"Star Arm（舵机出厂刻度）：\n{pose_book.summary(angles)}\n\n"
            f"reBot（同一姿态，按限位夹紧）：\n{pose_book.follower_text(follower)}\n\n"
            "写进共用的 initial_pose.json：重启后还在。"
            "「全部归零」不受影响，永远回各自的 0°。"
        )
        only_record = box.addButton("只记录", QMessageBox.ButtonRole.AcceptRole)
        record_move = box.addButton("记录并让 reBot 跟随", QMessageBox.ButtonRole.AcceptRole)
        box.addButton("取消", QMessageBox.ButtonRole.RejectRole)
        box.exec()
        clicked = box.clickedButton()
        if clicked not in (only_record, record_move):
            return

        try:
            self.teleop.save_shared_pose(angles, follower)
        except OSError as exc:
            QMessageBox.critical(self, "保存失败", f"写入 initial_pose.json 失败：{exc}")
            return
        if clicked is only_record:
            return
        self._follow_pose(angles)

    def _follow_pose(self, angles: dict[str, float]) -> None:
        """「记录并让 reBot 跟随」：没使能就先上使能 + 3 秒，再摆成主臂姿态。"""
        teleop = self.teleop
        if teleop._follower_is_sim():
            self._start_follow_pose(angles)
            return
        if not teleop.follower.connected:
            QMessageBox.warning(
                self, "reBot 还没连接",
                "先在「接口」里点 reBot「连接」，再点「记录并让 reBot 跟随」。",
            )
            return
        if not teleop.follower.enabled:
            reason = teleop.enable_follower_now()
            if reason:
                QMessageBox.warning(self, "reBot 上使能失败", reason)
                return
            self._flow = "reBot 跟随初始姿态"
            self._set_pose_buttons(False)
            self._countdown(3, lambda: self._start_follow_pose(angles), "设置初始位置")
            return
        self._start_follow_pose(angles)

    def _start_follow_pose(self, angles: dict[str, float]) -> None:
        reason = self.teleop.start_calibration(angles, auto=True)
        if reason:
            self._flow = ""
            self._set_pose_buttons(True)
            shown = "；".join(part.strip() for part in str(reason).splitlines() if part.strip())
            QMessageBox.warning(self, "reBot 没有开始跟随", shown)
            return
        self._flow = "reBot 跟随初始姿态"
        self._set_pose_buttons(False)

    # ------------------------------------------------------------------ 倒计时
    def _status_line(self, text: str) -> None:
        """倒计时/运动/到位提示：单独一行，不跟状态栏抢（状态栏每 50ms 就被覆盖）。"""
        self.label_flow.setText(text)
        self.label_flow.setVisible(bool(text))

    def _countdown(self, seconds: int, then, label: str) -> None:
        """上使能之后、真正运动之前的安全倒计时（秒）。"""
        self._count_left = int(seconds)
        self._count_then = then
        self._count_label = label
        self._countdown_timer.start(1000)
        if self._is_sim():
            self._status_line(f"{label}：仿真中，{self._count_left} 秒后开始运动…")
        else:
            self._status_line(
                f"{label}：已上使能（原地保持），{self._count_left} 秒后开始运动…"
            )

    def _on_countdown(self) -> None:
        self._count_left -= 1
        if self._count_left > 0:
            self._status_line(
                f"{self._count_label}：{self._count_left} 秒后开始运动…"
            )
            return
        self._countdown_timer.stop()
        callback = self._count_then
        self._count_then = None
        self._status_line(f"{self._count_label}：开始运动（≤30°/s）")
        if callback is not None:
            callback()

    def _pose_plan(self) -> tuple[str, str, list[str]]:
        """两台臂各自的状态：ready（已连接+已使能）/ enable（已连接，要先上使能）/ off（没连接）。

        仿真里两台都是 ready（在软件里跑）。真机下「已连接但没上使能」不再是跳过，
        而是走「弹窗 → 上使能（原地保持）→ 3 秒 → 运动」这条路。
        """
        if self._is_sim():
            return "ready", "ready", []
        star = self.star.backend
        rebot = self.teleop.follower
        skipped: list[str] = []
        if not star.connected:
            star_state = "off"
            skipped.append("Star Arm（串口没连接）")
        else:
            star_state = "ready" if star.enabled else "enable"
        if not rebot.connected:
            rebot_state = "off"
            skipped.append("reBot（CAN 没连接）")
        else:
            rebot_state = "ready" if rebot.enabled else "enable"
        return star_state, rebot_state, skipped

    @staticmethod
    def _plan_text(star_state: str, rebot_state: str, skipped: list[str]) -> str:
        moving = []
        if star_state != "off":
            moving.append("Star Arm")
        if rebot_state != "off":
            moving.append("reBot")
        enabling = []
        if star_state == "enable":
            enabling.append("Star Arm")
        if rebot_state == "enable":
            enabling.append("reBot")
        lines = ["本次会移动：" + ("、".join(moving) if moving else "（没有）")]
        if enabling:
            lines.append("会先上使能（目标=当前角，原地保持、不会跳）：" + "、".join(enabling))
        if skipped:
            lines.append("跳过：" + "、".join(skipped))
        return "\n".join(lines)

    def _on_pose_goto(self) -> None:
        if self._flow or self._count_left:
            return
        document = pose_book.load(self.teleop.pose_file)
        angles = document.get("angles")
        if not angles:
            QMessageBox.information(
                self, "还没有初始位置", "先把 Star Arm 摆到想要的姿态，再点「设置初始位置」。"
            )
            return
        follower = document.get("follower") or self.teleop.initial_follower_pose(angles)
        star_state, rebot_state, skipped = self._pose_plan()
        if star_state == "off" and rebot_state == "off":
            QMessageBox.warning(
                self, "没有可以动的臂",
                self._plan_text(star_state, rebot_state, skipped)
                + "\n\n先在下面「接口」里连接需要动的那台。",
            )
            return
        hint = (
            "两台回到记录的初始位置（每轴 ≤30°/s）：\n\n"
            f"Star Arm：{pose_book.summary(angles)}\n"
            f"reBot  ：{pose_book.follower_text(follower)}\n\n"
            + self._plan_text(star_state, rebot_state, skipped)
            + "\n\n点「开始」后：上使能（原地保持）→ 3 秒倒计时 → 开始运动。\n"
            "先 Star Arm 走回出厂刻度，到位后 reBot 再摆成同一姿态；\n"
            "碰到障碍会跳过该轴并重试。现在开始吗？"
        )
        if QMessageBox.question(
            self, "恢复初始位置", hint,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
        ) != QMessageBox.StandardButton.Yes:
            return
        self._start_restore(angles, follower, "初始位置", star_state, rebot_state)

    def _on_pose_zero(self) -> None:
        if self._flow or self._count_left:
            return
        angles = {joint: 0.0 for joint in pose_book.STAR_JOINTS}
        follower = {joint: 0.0 for joint in pose_book.FOLLOWER_JOINTS}
        follower["gripper"] = 0.0
        star_state, rebot_state, skipped = self._pose_plan()
        if star_state == "off" and rebot_state == "off":
            QMessageBox.warning(
                self, "没有可以动的臂",
                self._plan_text(star_state, rebot_state, skipped)
                + "\n\n先在下面「接口」里连接需要动的那台。",
            )
            return
        hint = (
            "两台都回 0°（每轴 ≤30°/s）：\n"
            "  Star Arm：舵机出厂零点 0°\n"
            "  reBot  ：关节 0°、夹爪 0mm\n\n"
            + self._plan_text(star_state, rebot_state, skipped)
            + "\n\n点「开始」后：上使能（原地保持）→ 3 秒倒计时 → 开始运动。\n"
            "这不会动「自定义初始位置」记下的那组角度。现在开始吗？"
        )
        if QMessageBox.question(
            self, "全部归零", hint,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
        ) != QMessageBox.StandardButton.Yes:
            return
        self._start_restore(angles, follower, "出厂零点", star_state, rebot_state)

    def _start_restore(
        self,
        angles: dict[str, float],
        follower: dict[str, float],
        label: str,
        star_state: str,
        rebot_state: str,
    ) -> None:
        self._flow = f"恢复{label}"
        self._pending = None
        self._set_pose_buttons(False)
        self.teleop.mapper.disengage()
        self.teleop.calibrated = False

        if star_state == "enable" and not self._enable_star():
            self._flow = ""
            self._set_pose_buttons(True)
            return
        if rebot_state == "enable":
            reason = self.teleop.enable_follower_now()
            if reason:
                self._flow = ""
                self._set_pose_buttons(True)
                QMessageBox.warning(self, "reBot 上使能失败", reason)
                return
        self._countdown(
            3,
            lambda: self._restore_motion(angles, follower, label, star_state, rebot_state),
            f"恢复{label}",
        )

    def _enable_star(self) -> bool:
        """给 Star Arm 上使能：目标先钉在当前角，绝不跳。"""
        if not self.star.backend.connected:
            return False
        if self.star.backend.enabled:
            return True
        self.star._on_enable_clicked()
        if not self.star.backend.enabled:
            QMessageBox.warning(
                self, "Star Arm 上使能失败",
                "机械臂没有进入使能状态：检查 12V 电源、UC-01 总线和串口后再试。",
            )
            return False
        return True

    def _restore_motion(
        self,
        angles: dict[str, float],
        follower: dict[str, float],
        label: str,
        star_state: str,
        rebot_state: str,
    ) -> None:
        if not self._flow:
            return
        zero = label == "出厂零点"
        note = "只动从臂：" + ("已全部回到 0°" if zero else "已按初始位置摆好")
        # 恢复完不接合映射：主臂还在位置保持，下使能时重力会沉几度，
        # 接合了从臂会跟着沉。接合交给「下使能 → 阻尼 → 自动接合」那一拍。
        if star_state != "off":
            if not self._move_star(angles, label):
                if rebot_state != "off":
                    QTimer.singleShot(0, lambda: self._move_rebot(follower, label, True, note))
                else:
                    self._flow = ""
                    self._set_pose_buttons(True)
                return
            if rebot_state != "off":
                self._pending = lambda: self._move_rebot(follower, label, True, note)
            return
        if rebot_state != "off":
            QTimer.singleShot(0, lambda: self._move_rebot(follower, label, True, note))
        else:
            self._flow = ""
            self._set_pose_buttons(True)

    def _move_star(self, angles: dict[str, float], label: str) -> bool:
        if self.star._auto_moving:
            return False
        self.star._start_move(
            {joint: float(angles.get(joint, 0.0)) for joint in pose_book.STAR_JOINTS},
            label,
        )
        return True

    def _move_rebot(
        self,
        follower: dict[str, float],
        label: str,
        follower_only: bool,
        note: str = "",
    ) -> None:
        if self.teleop.cal.active:
            return
        reason = self.teleop.cal.start(
            follower,
            follower.get("gripper"),
            follower_only=follower_only,
            note=note,
        )
        if reason:
            self._flow = ""
            self._set_pose_buttons(True)
            shown = "；".join(part.strip() for part in str(reason).splitlines() if part.strip())
            QMessageBox.warning(self, "reBot 没有开始运动", shown)
            return

    def _set_pose_buttons(self, enabled: bool) -> None:
        for button in (self.btn_pose_set, self.btn_pose_goto, self.btn_pose_zero):
            button.setEnabled(enabled)

    def _restore_done_hint(self) -> None:
        """恢复/归零结束后：主臂还硬着，告诉用户怎么回到手掰跟随。"""
        if self._is_sim() or self._target() != "follow":
            self._status_line("")
            return
        if not self.star.backend.enabled:
            self._status_line("")
            return
        self._status_line(
            "已到位：Star Arm 还是位置保持。点右上角「Star Arm 下使能」"
            "→ 自动回阻尼并按当时姿态接合，然后就能继续手掰跟随。"
        )
        QMessageBox.information(
            self,
            "已到位",
            "已到目标位置。\n\n"
            "Star Arm 现在还是位置保持（硬的）。要继续手掰跟随，请点右上角"
            "「Star Arm 下使能」——卸力后它会自动回到阻尼，并按当时的姿态重新接合映射。",
        )

    def _engage_after_align(self) -> None:
        leader = self._leader_from_panel()
        if not leader:
            return
        self.teleop.mapper.engage(leader, self.teleop.follower_cmd)
        self.teleop.calibrated = True
        self.star.statusBar().showMessage("从臂已对齐主臂姿态：现在可以手掰主臂跟随")
        self._status_line("从臂已对齐主臂姿态：现在可以手掰主臂跟随")
        print("[follow] 对齐完成，已接合", flush=True)

    def _on_flow_tick(self) -> None:
        if self._count_left > 0:
            self._set_pose_buttons(False)
            return
        if self._pending is not None and not self.star._auto_moving:
            callback = self._pending
            self._pending = None
            QTimer.singleShot(150, callback)
            return
        if not self._flow:
            return
        busy = bool(self._pending is not None or self.star._auto_moving or self.teleop.cal.active)
        self._set_pose_buttons(not busy)
        if not busy:
            self._flow = ""
            if self._after_align:
                self._after_align = False
                self._engage_after_align()
                return
            self._restore_done_hint()

    # ------------------------------------------------------------------ 跟随
    def _leader_from_panel(self) -> dict[str, float] | None:
        if self.star.backend.connected:
            # 优先用独立回读线程的快照：绕开 GUI 定时器，主从映射不再被界面拖住
            snapshot = self.star.leader_snapshot()
            if snapshot is not None:
                stamp, angles = snapshot
                if time.perf_counter() - stamp > 0.6:
                    return None
                data = {
                    joint: float(angles[joint])
                    for joint in pose_book.STAR_JOINTS
                    if joint in angles
                }
            else:
                # 回读线程还没产出第一帧：退回界面上那帧（语义和以前一样）
                age = time.perf_counter() - getattr(self.star, "_last_fb_t", 0.0)
                if age > 0.6:
                    return None
                data = {
                    joint: float(self.star.command.get(joint, 0.0))
                    for joint in pose_book.STAR_JOINTS
                }
            if not self.star.backend.gripper_online:
                # 夹爪舵机不在线（拆下来检修）：把这一轴摘掉，让上层暂停夹爪映射。
                # 六轴照常跟随 —— 一个夹爪不该拖死整条链路。
                data.pop("joint7_left", None)
            return data
        if self.star._mode() == "sim":
            return {joint: float(self.star.command.get(joint, 0.0)) for joint in pose_book.STAR_JOINTS}
        return None

    def _sync_rt_process(self, gui_drives: bool) -> None:
        """GUI 每拍同步共享内存指令区，并从 rt_core 拉回跟随指令与 20Hz 力矩采样。"""
        client = self.rt_client
        if client is None:
            return
        sp = RTSetpoint()
        sp.gui_heartbeat_ts = time.monotonic()
        if gui_drives:
            sp.control_mode = 2
        elif self._target() == "follow" and self.teleop.follower.connected and self.teleop.follower.enabled:
            sp.control_mode = 1
        else:
            sp.control_mode = 0

        mask = 0
        for i, j in enumerate(rebot_main.JOINTS):
            if j in self.teleop.axis_enabled:
                mask |= 1 << i
            sp.signs[i] = float(self.teleop.mapper.sign.get(j, 1.0))
            sp.offsets[i] = float(self.teleop.mapper.offset.get(j, 0.0))
        sp.axis_enabled_mask = mask
        sp.gripper_enabled = 1 if self.teleop._gripper_enabled else 0
        sp.calibrated = 1 if self.teleop.calibrated else 0
        sp.gtest = 1 if self.teleop._gtest else 0
        sp.leader_hz = float(getattr(self.star, "_leader_hz", leader_hz()))

        follower = self.teleop.follower
        if hasattr(follower, "latest_manual_targets"):
            vals = follower.latest_manual_targets()
            for i in range(min(7, len(vals))):
                sp.manual_targets[i] = float(vals[i])

        client.write_setpoint(sp)

        if sp.control_mode == 1:
            telem = client.read_telemetry()
            for i, j in enumerate(rebot_main.JOINTS):
                self.teleop.follower_cmd[j] = float(telem.follower_cmd[i])
                self.teleop.follower_target[j] = float(telem.follower_cmd[i])
            self.teleop.gripper_cmd = float(telem.follower_cmd[6])
            self.teleop.gripper_target = float(telem.follower_cmd[6])

        if hasattr(follower, "drain_torque_samples"):
            follower.drain_torque_samples()

    def _follow_ready(self) -> bool:
        """从臂这一侧准备好跟随了吗（真机=已连接+已使能；仿真=仿真已使能）。"""
        teleop = self.teleop
        if teleop._follower_is_sim():
            return bool(teleop.sim_follower and teleop.sim_enabled)
        return bool(teleop.follower.connected and teleop.follower.enabled)

    def _ensure_follow_engaged(self) -> None:
        """主臂跟随：两台都就绪、**而且姿态对得上**，才接合。

        绝对式映射下 `engage()` 的目标是 f(主臂)，所以「姿态对得上」是硬前提：
        增量式时随便接合都无所谓（目标 = 当前指令，从臂不动），现在接合就等于
        「命令从臂去 f(主臂)」。这里复用「reBot 上使能」那条路的两道保险：
        ① 先比姿态（容差 ALIGN_TOL_DEG / ALIGN_TOL_MM）；
        ② 不一致就弹一次窗，按 30°/s 对齐再接合（同一个 `_align_rebot`）。
        """
        if self._target() != "follow":
            return
        teleop = self.teleop
        if teleop.cal.active or teleop.mapper.engaged:
            return
        if self._flow or self._count_left or self._after_align:
            return
        if not self._is_sim():
            # 真机：主臂要连着，而且已经离开位置保持（阻尼 / 卸力），否则掰不动
            if not self.star.backend.connected or self.star.backend.enabled:
                return
        if not self._follow_ready():
            return
        leader = self._leader_from_panel()
        if not leader:
            return
        if not teleop._follower_is_sim() and teleop.follower.positions_deg() is None:
            self._status_line("从臂暂无新鲜位置反馈，暂不自动接合")
            return

        expected = teleop.initial_follower_pose(leader)
        diffs = self._pose_diffs(
            leader,
            expected,
            teleop.follower.positions_deg(),
            teleop.follower.grip_mm(),
        )
        if diffs:
            self._prompt_align(diffs, expected)
            return
        teleop.mapper.engage(leader, teleop.follower_cmd)
        teleop.calibrated = True
        self._align_prompted = False
        print(
            "[follow] 已按当前姿态接合：主臂 "
            + "  ".join(f"{j[-1]}:{leader.get(j, 0.0):+.1f}" for j in pose_book.FOLLOWER_JOINTS)
            + "  → 从臂 "
            + "  ".join(
                f"{j[-1]}:{teleop.follower_cmd.get(j, 0.0):+.1f}"
                for j in pose_book.FOLLOWER_JOINTS
            ),
            flush=True,
        )
        self.star.statusBar().showMessage(
            "主臂跟随已接合：从臂按绝对角度跟随主臂，超出行程的部分会被钳住"
        )
        self._status_line("主臂跟随已接合：手掰主臂，从臂按同一姿态跟")

    def _prompt_align(self, diffs: list[str], expected: dict[str, float]) -> None:
        """姿态不一致：只问一次，问要不要按 30°/s 对齐（和「上使能」那条路同一套动作）。"""
        if self._align_prompted:
            return
        self._align_prompted = True
        print("[follow] 姿态不一致，暂不接合：\n  " + "\n  ".join(diffs), flush=True)
        text = "\n".join(diffs[:8]) + ("\n…" if len(diffs) > 8 else "")
        box = QMessageBox(self)
        box.setWindowTitle("主从姿态不一致，还没有接合")
        box.setIcon(QMessageBox.Icon.Warning)
        box.setText("主臂和从臂现在不是同一个姿态：")
        box.setInformativeText(
            text
            + "\n\n绝对式映射要求两台从同一个姿态开始，否则接合那一刻从臂会移动。\n"
            "是否让从臂以 30°/s 走到主臂此刻的姿态，再开始跟随？"
        )
        move = box.addButton("对齐并跟随", QMessageBox.ButtonRole.AcceptRole)
        box.addButton("先不动（保持当前姿态）", QMessageBox.ButtonRole.RejectRole)
        box.exec()
        if box.clickedButton() is not move:
            self._status_line(
                "主从姿态不一致，未接合（从臂不会动）：掰主臂对齐，或点「reBot 上使能」按提示对齐"
            )
            return
        self._flow = "reBot 对齐主臂姿态"
        self._set_pose_buttons(False)
        self._countdown(3, lambda: self._align_rebot(expected), "对齐主臂姿态")

    def _enter_damping(self, force: bool = False) -> None:
        """主臂跟随：把 Star Arm 切到阻尼（能掰、但不掉）。

        只在「用户已经下使能」之后才动手：位置保持还开着的时候绝不替用户下使能，
        等他自己点「下使能」，下一拍再进阻尼。
        """
        if not self.star.backend.connected:
            return
        if self.star.backend.enabled:
            return
        if self._damping and not force:
            return
        try:
            self.star.backend.set_damping(120)
            self._damping = True
            self.star.statusBar().showMessage("主臂跟随：Star Arm 已进入阻尼（能掰、撑得住）")
        except Exception as exc:  # noqa: BLE001
            print(f"[unified] 阻尼模式失败：{exc}", flush=True)

    # ------------------------------------------------------------------ 状态同步
    def _on_ui_tick(self) -> None:
        self._ui_tick += 1
        self._update_big_buttons()
        self._sync_iface()
        self._update_log()
        self._update_leader_rate()

        follow = self._target() == "follow"
        self.star.fast_poll = bool(follow and not self._is_sim())
        if self.star.fast_poll:
            self._enter_damping()
        if follow:
            self._ensure_follow_engaged()
            self._update_follow_state()
        if self._flow or self._count_left:
            self._on_flow_tick()
        if self._ui_tick % 2 == 0:
            self._refresh_pose_label()

    def _update_log(self) -> None:
        try:
            star_message = self.star.statusBar().currentMessage()
        except Exception:
            star_message = ""
        rebot_message = self.teleop.status_label.text()
        text = f"── Star Arm ──\n{star_message}\n── reBot ──\n{rebot_message}"
        if text != self._last_log:
            self._last_log = text
            self.log_view.setPlainText(text)
            bar = self.log_view.verticalScrollBar()
            bar.setValue(bar.maximum())

    def _on_leader_hz(self, _index: int = 0) -> None:
        """切换主臂回读节拍：先记在面板上（重连也沿用），有回读线程就当场改。"""
        hz = float(self.hz_combo.currentData() or 100.0)
        self.star._leader_hz = hz
        reader = getattr(self.star, "_leader_reader", None)
        if reader is None:
            print(f"[leader] 回读节拍 → {hz:.0f} Hz（未连接，连上后按这档走）", flush=True)
            self.label_leader_rate.setText("未连接")
            return
        try:
            reader.set_hz(hz)
        except Exception as exc:
            print(f"[leader] 改节拍失败：{exc}", flush=True)
            return
        # 这里**不能**打 reader.rate_hz：那是上一档最后的数字，会误导读成「没变」
        print(f"[leader] 回读节拍 → {hz:.0f} Hz（0.4 秒后看接口里的实测值）", flush=True)

    def _leader_rate_info(self) -> tuple[float, float]:
        """(目标节拍, 实测节拍)：给力矩存图的标题用，一张图就能看出是哪一档跑出来的。"""
        reader = getattr(self.star, "_leader_reader", None)
        measured = float(getattr(reader, "rate_hz", 0.0)) if reader is not None else 0.0
        return float(getattr(self.star, "_leader_hz", leader_hz())), measured

    def _update_leader_rate(self) -> None:
        """接口里那个「实测 xx Hz」：0.4 秒一个窗、取 3 窗中位数，只数完整帧（docx/32）。"""
        reader = getattr(self.star, "_leader_reader", None)
        if reader is None:
            self.label_leader_rate.setText("未连接")
            return
        try:
            rate = float(reader.rate_hz)
        except Exception:
            return
        self.label_leader_rate.setText("—" if rate <= 0.0 else f"实测 {rate:.0f} Hz")

    def _update_follow_state(self) -> None:
        sim = self._is_sim()
        if sim:
            leader = "仿真（拖 Star Arm 滑块）"
        elif self.star.backend.connected:
            leader = "阻尼中（可以手掰）" if not self.star.backend.enabled else "位置保持（请下使能）"
        else:
            leader = "未连接"
        if sim:
            follower = "仿真"
        elif self.teleop.follower.connected and self.teleop.follower.enabled:
            follower = "已使能"
        elif self.teleop.follower.connected:
            follower = "已连接（未使能）"
        else:
            follower = "未连接"
        mapped = "已接合" if self.teleop.mapper.engaged else "未接合"
        self.follow_state.setText(f"主臂：{leader}    ·    从臂：{follower}    ·    映射：{mapped}")
        if self.teleop.mapper.engaged:
            why = "已接合：以接合那一刻的姿态为参考，手掰主臂，从臂 1:1 跟着走。"
        elif not self._follow_ready():
            why = "从臂还没准备好：先点右上角「reBot 上使能」（真机还要先在「接口」里连接 CAN）。"
        elif not self._is_sim() and not self.star.backend.connected:
            why = "Star Arm 还没连接：先在「接口」里点「连接」。"
        elif not self._is_sim() and self.star.backend.enabled:
            why = (
                "Star Arm 还是位置保持（硬的）：先点「Star Arm 下使能」，"
                "松手落稳后会自动进阻尼并接合。"
            )
        else:
            why = "马上会自动以当前姿态接合（不需要先设置初始位置）。"
        self.follow_why.setText(why)
        self.follow_state.setToolTip(why or "手掰主臂，从臂按每轴最大角速度跟随")

    def _feed_star_currents(self, currents: dict[str, float]) -> None:
        if not currents:
            return
        try:
            self.star.current_plot.add_sample(currents)
        except Exception:
            pass

    # ------------------------------------------------------------------ 调试 / 截图
    def _dump_geom(self) -> None:
        print(
            f"[geom] {self.width()}x{self.height()} left={self.control_stack.width()} "
            f"star={self.star_view.width()} rebot={self.teleop.view.width()}",
            flush=True,
        )
        QTimer.singleShot(50, QApplication.instance().quit)

    def _save_shot(self) -> None:
        target = os.environ["REBOT_UI_SHOT"]
        self.grab().save(target)
        app = QApplication.instance()
        for index, suffix in ((1, "rebot"), (2, "follow")):
            self.target_combo.setCurrentIndex(index)
            app.processEvents()
            self.grab().save(target.rsplit(".", 1)[0] + f"_{suffix}.png")
        self.target_combo.setCurrentIndex(0)
        print(f"[shot] {target} {self.width()}x{self.height()}", flush=True)
        QTimer.singleShot(50, app.quit)

    # ------------------------------------------------------------------ 相机 / 关闭
    def fit_views(self) -> None:
        for view, distance in ((self.teleop.view, 1.3), (self.star_view, 0.85)):
            if view is None:
                continue
            try:
                view._distance = distance
                view.update()
            except Exception:
                pass

    def closeEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        # 子面板从不作为顶层窗口显示，close() 不会给它们发 closeEvent：
        # 工作线程必须在这里显式停掉，否则退出瞬间它们还在摸已经销毁的对象。
        control = getattr(self.teleop, "control", None)
        if control is not None:
            control.stop()
            try:
                control.join(timeout=1.5)
            except RuntimeError:
                pass
            self.teleop.control = None
        try:
            self.star._stop_leader_reader()
        except Exception:
            pass
        for window in (self.teleop, self.star):
            try:
                window.timer.stop()
            except Exception:
                pass
        for window in (self.teleop, self.star):
            try:
                window.close()
            except Exception:
                pass
        if self.rt_client is not None:
            try:
                self.rt_client.close()
            except Exception:
                pass
            self.rt_client = None
        super().closeEvent(event)


def main() -> int:
    # 舵机 SDK 的 monitor_update 是纯 Python 忙等（见 LeaderReader.TIMEOUT_S 的注释），
    # 它占着 GIL 的时间片越长，200Hz 的 CAN 下发线程就越容易被饿住（实测一次 84ms
    # 的串口空档会让 C 掉到 ~70Hz，从臂就「顿」一下）。
    # 把切换间隔从默认 5ms 降到 0.2ms：忙等线程/界面线程每 0.2ms 就必须让出 GIL，
    # 回读线程排队的时间同比缩短。docx/32 的离线对照（3 个 Python 线程竞争、目标 50Hz）：
    #   5ms → 38.5Hz、1ms → 41.7Hz、0.2ms → 47.9Hz、0.05ms → 47.4Hz（再降没收益）。
    # 只影响调度，不碰任何控制逻辑。
    try:
        sys.setswitchinterval(0.0002)
    except (ValueError, AttributeError):
        pass

    fmt = QSurfaceFormat()
    fmt.setRenderableType(QSurfaceFormat.RenderableType.OpenGL)
    fmt.setDepthBufferSize(24)
    fmt.setSwapInterval(1 if os.environ.get("REBOT_VSYNC") else 0)
    QSurfaceFormat.setDefaultFormat(fmt)

    app = QApplication(sys.argv)
    app.setFont(QFont("Noto Sans CJK SC", 10))

    if not STAR_URDF.exists():
        print(f"找不到 Star Arm 的 URDF：{STAR_URDF}", flush=True)
        return 1

    rebot_model = Model.from_urdf(REBOT_URDF)
    star_robot = RobotModel.from_urdf(STAR_URDF)
    star_gl = Model.from_urdf(STAR_URDF)

    window = UnifiedWindow(rebot_model, star_robot, star_gl)
    screen = app.primaryScreen().availableGeometry()
    window.setGeometry(screen)
    window.show()
    QTimer.singleShot(400, window.fit_views)

    # 调试用的 --star-connect 也保留，但它只是替你点了一次「连接」；
    # 连接 / 上使能绝不在没有显式参数时自动做。
    if "--star-connect" in sys.argv:
        QTimer.singleShot(2500, window._on_interface_connect)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
