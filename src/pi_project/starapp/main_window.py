"""Star Arm 102-FL 上位机：六轴 + 夹爪控制 + 3D 仿真 + 碰撞预警。"""

from __future__ import annotations

import math
import os
import statistics
import threading
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSlider,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from . import pose_store
from .backend import CHANNELS, StarArmBackend, StarArmError
from .collision import check_collisions, ground_hits, local_boxes, world_boxes
from .plot import CurrentPlot
from .urdf_model import RobotModel
from .view3d import Arm3DView

try:                      # 探针：PROBE=1 时才有内容，关掉时等于一次 `if`
    import probe
except Exception:         # 探针永远不许影响主程序
    probe = None


# 前端实验台可选的四档回读节拍（docx/28）。200 Hz 已经贴着这台机器的物理上限：
# 背靠背实测 208.5 Hz（每轮 4.36ms），留不出余量，真跑起来大概在 170 Hz 上下。
LEADER_HZ_CHOICES = (25.0, 50.0, 100.0, 200.0)
LEADER_HZ_MIN = 20.0
LEADER_HZ_MAX = 200.0

# 单次串口读的等待预算（秒）。实测一轮 4.36ms（背靠背）/ 5.78ms（Jetson 带界面）。
READ_BUDGET_MAX_S = 0.008
READ_BUDGET_FLOOR_S = 0.006


def read_budget(hz: float) -> float:
    """单次读的等待上限：`min(8ms, 周期×0.8)`，但**不低于 6ms**。

    200 Hz 的周期是 5ms，×0.8 = 4ms，比实测的 4.36~5.78ms 还短 —— 那样每一轮都会
    在收齐 7 个舵机之前超时，`_read_now()` 判定六轴整帧无效返回 None，主臂直接
    「无数据」，从臂保位。所以给一个 6ms 地板：宁可这一拍晚一点，也不要把半帧当数据。
    25/50/100 Hz 下这条地板不生效（周期×0.8 分别是 32/16/8ms，都被 8ms 封顶）。
    """
    return min(READ_BUDGET_MAX_S, max(0.8 / hz, READ_BUDGET_FLOOR_S))


def leader_hz() -> float:
    """主臂回读的节拍（Hz），`REBOT_LEADER_HZ` 可现场改，默认 100。

    50 Hz 是以前随手定的常量，不是硬件上限。实测这台机器
    （ch341 + 1Mbaud + 7 个舵机，`tmp/armrate.py`）：

        背靠背            208.5 Hz   每轮 4.36ms，417/417 轮都是 7/7 帧全收齐
        周期 7ms          143.3 Hz   读耗时仍是 4.36ms
        周期 8ms          125.3 Hz
        周期 10ms         100.0 Hz   （余量 5.7ms）
        周期 20ms          50.0 Hz   （余量 15.6ms，原来的设计值）

    那为什么不直接拉到 200：映射线程 `TeleopLoop.STEP_HZ` 是 100 Hz，
    回读再快也只是把「采样相位」提前一点（最多省半个周期 = 5ms），
    而每一轮都要多占一次 USB 和一次解析。所以默认对齐到 100 Hz ——
    每一拍映射都能拿到一帧新数据；真想要更低延迟，`REBOT_LEADER_HZ=125` 也稳得住。
    """

    try:
        value = float(os.environ.get("REBOT_LEADER_HZ", "100"))
    except ValueError:
        value = 100.0
    return min(LEADER_HZ_MAX, max(LEADER_HZ_MIN, value))


class LeaderReader(threading.Thread):
    """主臂回读线程：串口一问一答，只发布「同一帧的 (时间戳, 角度)」快照。

    以前 `_poll_real()` 在 GUI 线程里同步读串口（CH340 一次往返几十毫秒），把两个
    Qt 定时器和界面重绘一起按住——实测 A/B 都只有 10.5 Hz、端到端延迟 90ms。
    现在串口归这个线程，GUI 只取最新快照，两边不再共享同一个瓶颈。

    线程里只做「读 → 解析 → 换快照」，不画图、不写文件、不 print。
    """

    # 节拍：REBOT_LEADER_HZ 可现场调，默认 100（见 leader_hz() 的注释）。
    # 这三个是**类默认值**；实例上会各自再算一份（见 __init__ / set_hz），
    # 所以前端四档切换不用重连、也不用改环境变量。
    HZ = leader_hz()
    PERIOD_S = 1.0 / HZ
    # 单次读的等待上限。SDK 的 monitor_update 是**纯 Python 忙等**，最坏会把
    # timeout × 舵机数 + timeout 全烧掉；我们走的是阻塞读（backend._read_burst），
    # 等待期间释放 GIL，但预算仍要卡住：一轮最多吃掉「一个周期」的 80%，
    # 否则一次读超时就会把下一拍挤掉。200 Hz 例外，见 read_budget() 的地板。
    TIMEOUT_S = read_budget(HZ)

    # 实测节拍的统计口径：0.4 秒一个窗、取最近 3 个窗的中位数（docx/32）
    RATE_WINDOW_S = 0.4
    RATE_MEDIAN_N = 3

    def __init__(self, backend, hz: float | None = None, on_snapshot_event: threading.Event | None = None) -> None:
        super().__init__(name="stararm-leader", daemon=True)
        self._backend = backend
        self._on_snapshot_event = on_snapshot_event
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._snapshot: tuple[float, dict[str, float]] | None = None
        self._prev: dict[str, float] | None = None
        self._change_t = 0.0
        self.last_error = ""
        # 实例级节拍：set_hz() 改的就是这两个，run() 每轮重新读，下一拍立即生效
        self.hz = float(type(self).HZ if hz is None else hz)
        self.PERIOD_S = 1.0 / self.hz
        self.TIMEOUT_S = read_budget(self.hz)
        # 实测节拍（给实验台的「实测 xx Hz」标签）：最近 RATE_WINDOW_S 秒里真正拿到
        # 完整帧的次数，再取最近 RATE_MEDIAN_N 个窗口的**中位数**。
        # 以前是「1 秒整窗」的两个毛病（docx/32）：① 换档后要等满 1 秒才有数；
        # ② 一个窗口里混进两拍慢的，读数就跳 10 Hz。0.4 秒窗 + 三窗中位数解决这两点。
        self.rate_hz = 0.0
        self._rate_hist: deque[float] = deque(maxlen=self.RATE_MEDIAN_N)
        self._rate_n = 0
        self._rate_t = time.perf_counter()
        # 每 5 秒往 stdout 打一行「目标 vs 实测」：现场改档位时日志就是证据，
        # 不用守着界面看。`REBOT_LEADER_LOG=0` 可关。
        self._log_n = 0
        self._log_on = os.environ.get("REBOT_LEADER_LOG", "1").strip() != "0"

    def set_hz(self, hz: float) -> None:
        """运行时改回读节拍（25 / 50 / 100 / 200）。下一轮读就按新节拍走，不用重连。"""
        hz = min(LEADER_HZ_MAX, max(LEADER_HZ_MIN, float(hz)))
        self.hz = hz
        self.PERIOD_S = 1.0 / hz
        self.TIMEOUT_S = read_budget(hz)
        # 换了节拍就重新起算实测频率，别把两档混在一个窗里；但**不清零读数**——
        # 清零会让界面闪一下「—」，现场会读成「没生效」。0.4 秒后自然换成新档的数。
        self._rate_n = 0
        self._rate_t = time.perf_counter()
        self._rate_hist.clear()
        self._log_n = 0

    # ---------------------------------------------------------------- 快照
    def snapshot(self) -> tuple[float, dict[str, float]] | None:
        """最新一帧：(落地时间, 完整角度)。整体替换，读端不会拿到半更新状态。"""
        with self._lock:
            return self._snapshot

    def stop(self) -> None:
        self._stop_event.set()

    # ---------------------------------------------------------------- 循环
    def run(self) -> None:
        while not self._stop_event.is_set():
            started = time.perf_counter()
            if probe is not None:
                probe.tick("A_poll_real")        # 秒表 A：这个线程的真实回读节拍
            t0 = time.perf_counter()
            positions = None
            try:
                positions = self._backend.read_positions_now(self.TIMEOUT_S)
            except Exception as exc:             # 读失败不致命，下一轮再来
                self.last_error = str(exc)
            t1 = time.perf_counter()
            if probe is not None:
                probe.add("E_serial_read", (t1 - t0) * 1000.0)   # 秒表 E：串口读本身
            if positions:
                with self._lock:
                    self._snapshot = (t1, positions)
                if self._on_snapshot_event is not None:
                    self._on_snapshot_event.set()
                self._note_change(positions, t1)
                self._rate_n += 1
            else:
                self.last_error = self._backend.last_error or self.last_error
            # 实测节拍：只数**真正拿到完整帧**的轮次，超时/半帧不算。
            # 0.4 秒一个窗，取最近 3 个窗的中位数（单拍抖动吃不掉读数，见 docx/32）
            now_rate = time.perf_counter()
            if now_rate - self._rate_t >= self.RATE_WINDOW_S:
                window = now_rate - self._rate_t
                self._rate_hist.append(self._rate_n / window)
                self._rate_n = 0
                self._rate_t = now_rate
                self.rate_hz = statistics.median(self._rate_hist)
                if self._log_on:
                    self._log_n += 1
                    if self._log_n >= 5:          # 约 2 秒一行（0.4s × 5），够看出换档
                        self._log_n = 0
                        print(
                            f"[leader] 目标 {self.hz:.0f} Hz → 实测 {self.rate_hz:.1f} Hz",
                            flush=True,
                        )
            sleep_for = self.PERIOD_S - (time.perf_counter() - started)
            if sleep_for > 0:
                self._stop_event.wait(sleep_for)       # 可被 stop() 立刻唤醒

    def _note_change(self, positions: dict[str, float], when: float) -> None:
        """有效新值率：角度**真的变了**才记一次间隔（区分「轮询频率」和「新数据频率」）。"""
        prev = self._prev
        self._prev = dict(positions)
        if prev is None:
            self._change_t = when
            return
        changed = any(abs(positions[j] - prev.get(j, positions[j])) > 1e-6 for j in positions)
        if not changed:
            return
        if self._change_t and probe is not None:
            probe.add("F_new_value", (when - self._change_t) * 1000.0)
        self._change_t = when

TICK_DEG = 0.1
ALARM_RATIO = 0.97
OVERSHOOT_DEG = 3.0
WALL_MARGIN_DEG = 2.0   # 挡墙提前停住的余量（度）
MAX_TEMP_C = 70.0
STEP_INTERVAL_MS = 20          # 50 Hz 运动插值
HOME_TOL = 0.3                # 自动运动到位的判定容差（度）
MOVE_SPEED_CAP = 30.0         # 「恢复初始位置 / 全部归零」每轴最大角速度
AXIS_TIMEOUT_PAD = 12.0       # 单轴超时 = 理论运动时间 + 该余量（秒）

CHANNEL_INFO = [
    ("joint1", "轴1 (J1)"),
    ("joint2", "轴2 (J2)"),
    ("joint3", "轴3 (J3)"),
    ("joint4", "轴4 (J4)"),
    ("joint5", "轴5 (J5)"),
    ("joint6", "轴6 (J6)"),
    ("joint7_left", "夹爪 (ID6)"),
]
RANGES = {c.joint: (c.min_deg, c.max_deg) for c in CHANNELS}
# 可下发区间（= 实测机械行程）。滑块**轨道**按 RANGES 画，所以能看见量程边缘
# 那一小截余量；但凡是「会变成舵机目标」的数值，一律钳在 CMD_RANGES 里，
# 人拖也好、手输也好，都进不了余量区 —— 进去就是顶牛（docx/25 §9）。
CMD_RANGES = {c.joint: (c.cmd_low, c.cmd_high) for c in CHANNELS}
SPEEDS = {c.joint: c.speed_dps for c in CHANNELS}
LINK_OF = {c.joint: c.joint.replace("joint", "link") for c in CHANNELS}

# 界面角度与 3D 模型角度一致（ROS2 的 star-arm-102.urdf，六轴关节轴一律 -z）。
#
# 这里**不需要**任何取反。原来给 J4 和夹爪留了两处 -1，那是配着 FL 版模型
# （stararm102_fl_description.urdf，J4/夹爪的关节轴是 +z）标定的；统一界面
# 一直在加载 FL 版，所以那两处 -1 刚好抵消。2026-12-08 换成 ROS2 模型后，
# 「关节轴反向」和「界面取反」叠成了反两次 → 3D 里 J4 和夹爪变成镜像
# （实测 J4 姿态差 90°、末端偏 265 mm，见 tmp/urdf_compare.py 与 docx/25）。
#
# 规律：R(+z, θ) = R(-z, -θ)，所以「FL 模型 + 取反」等价于「ROS2 模型 + 不取反」。
UI_TO_MODEL: dict[str, tuple[float, float]] = {}


class Worker(QThread):
    """在工作线程执行可能阻塞的串口操作，避免界面卡死。"""

    result = Signal(bool, str)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self._fn = fn

    def run(self) -> None:
        try:
            self.result.emit(True, str(self._fn() or ""))
        except Exception as exc:  # noqa: BLE001
            self.result.emit(False, str(exc))


class MainWindow(QMainWindow):
    def __init__(self, model: RobotModel, with_3d: bool = True) -> None:
        super().__init__()
        self.model = model
        self._with_3d = with_3d
        # 「刚碰到东西」是很慢的事件：5Hz 判定足够，省下来的 CPU 给控制线程
        self.CONTACT_PERIOD_S = 0.2
        self.backend = StarArmBackend()
        self.boxes = local_boxes(model)

        self.spins: dict[str, QDoubleSpinBox] = {}
        self.sliders: dict[str, QSlider] = {}
        self.speed_spins: dict[str, QDoubleSpinBox] = {}
        self.speeds = dict(SPEEDS)
        self._homing: list[str] = []
        self._homing_skipped: list[str] = []
        self._homing_stuck: dict[str, float] = {}
        self._homing_targets: dict[str, float] = {}
        self._homing_label = "初始位置"
        self._homing_pass = 1
        self._homing_deadline = 0.0
        # 仓库里与单独版共用 src/stararm/config/initial_pose.json；
        # 部署到板子上没有 stararm 目录时，退回 rebot_teleop/config/initial_pose.json
        _src = Path(__file__).resolve().parents[2]
        if (_src / "stararm").is_dir():
            self._initial_pose_file = _src / "stararm" / "config" / "initial_pose.json"
        else:
            self._initial_pose_file = (
                Path(__file__).resolve().parents[1] / "config" / "initial_pose.json"
            )
        self._initial_pose: dict[str, float] | None = None
        self._initial_pose_time = ""
        # 主臂跟随时要 50Hz 回读（平时 3 帧一次，省 CPU）
        self.fast_poll = False
        # 统一界面里「接口」盒子只有一个，仿真下也要能点「刷新接口 / 连接」
        # （点了会先切到真机）。单独运行时保持旧规矩：仿真里不碰串口。
        self.allow_connect_in_sim = False
        # 前端选中的回读节拍（25/50/100/200）：断开重连后要沿用，别悄悄回默认值
        self._leader_hz = leader_hz()
        # unified 用：这边保存了初始位置后，通知主从跟随页刷新（同一个文件）
        self.on_pose_saved = None
        self._last_fb_t = 0.0

        self.target = {joint: 0.0 for joint, _ in CHANNEL_INFO}
        self.command = {joint: 0.0 for joint, _ in CHANNEL_INFO}
        self.display_ranges = dict(RANGES)

        self._syncing = False
        self._busy = False
        self._worker = None
        self._leader_reader: LeaderReader | None = None
        self._leader_reader_factory = None
        self._auto_moving = False
        self._last_tick = time.perf_counter()
        self._poll_count = 0
        self._collision_text = ""
        self._manual = {joint: False for joint, _ in CHANNEL_INFO}
        self._wall_cache: dict = {}
        self._fb_state: dict[str, dict] = {}
        self._blocked: set[str] = set()
        # 电流/卡住保护用的状态
        self._hist: dict[str, deque] = {joint: deque(maxlen=40) for joint, _ in CHANNEL_INFO}
        self._cur_base: dict[str, float] = {}
        self._guard: dict[str, str] = {}
        self._guard_t: dict[str, float] = {}
        self._safe_cmd: dict[str, float] = {}
        self._guard_dir: dict[str, float] = {}
        self._over_count: dict[str, int] = {}
        self._last_display: dict[str, float] = {}
        # 基线接触：初始姿态本来就贴着的连杆对，不算碰撞；运动中新出现的接触才算
        self._base_pairs: set[tuple[str, str]] = set()
        self._base_ground: set[str] = set()

        self.setWindowTitle("Star Arm 102-FL 关节控制 + 3D 仿真")
        self.resize(1180, 720)
        self._build_ui()
        self._initial_pose = self._load_initial_pose()
        self._update_initial_label()
        self._refresh_ports()
        self._update_pose()
        self._prev_pairs, self._prev_ground = self._current_contacts()
        self._contacts_t = time.perf_counter()
        self._apply_state()

        self.timer = QTimer(self)
        self.timer.setInterval(STEP_INTERVAL_MS)
        self.timer.timeout.connect(self._on_tick)
        self.timer.start()

    # ------------------------------------------------------------------ 界面
    def _build_ui(self) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(14, 12, 14, 8)
        root.setSpacing(10)

        header = QHBoxLayout()
        title = QLabel("Star Arm 102-FL 关节控制")
        title.setObjectName("title")
        header.addWidget(title)
        header.addStretch(1)

        self.mode_combo = QComboBox()
        self.mode_combo.addItems(["仿真模式", "真机模式"])
        self.mode_combo.setMinimumWidth(120)
        header.addWidget(self.mode_combo)

        self.label_status = QLabel("未连接")
        self.label_status.setObjectName("statusPill")
        self.label_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.label_status.setMinimumSize(120, 30)
        header.addWidget(self.label_status)

        self.btn_enable = QPushButton("上使能")
        self.btn_enable.setObjectName("enableBtn")
        self.btn_enable.setCheckable(True)
        self.btn_enable.setMinimumSize(150, 48)
        header.addWidget(self.btn_enable)
        root.addLayout(header)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        root.addWidget(splitter, 1)

        left = QGroupBox("关节控制（角度=舵机出厂刻度，单位：度，带最大角速度限制）")
        grid = QGridLayout(left)
        grid.setContentsMargins(12, 18, 12, 12)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)

        for row, (joint, label_text) in enumerate(CHANNEL_INFO, start=1):
            label = QLabel(label_text)
            label.setMinimumWidth(90)
            low, high = RANGES[joint]

            spin = QDoubleSpinBox()
            spin.setDecimals(2)
            spin.setSingleStep(0.5)
            # 输入框只能填「能下发的角度」；轨道仍然按显示量程画，余量看得见但进不去
            spin.setRange(*CMD_RANGES[joint])
            spin.setValue(0.0)
            spin.setKeyboardTracking(False)
            spin.setMinimumWidth(92)

            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(0, int(round((high - low) / TICK_DEG)))
            slider.setValue(int(round((0.0 - low) / TICK_DEG)))
            slider.setMinimumHeight(24)

            speed = QDoubleSpinBox()
            speed.setRange(5.0, 200.0)
            speed.setSingleStep(5.0)
            speed.setDecimals(0)
            speed.setSuffix(" °/s")
            speed.setValue(SPEEDS[joint])
            speed.setMinimumWidth(82)
            speed.setToolTip("该轴最大角速度")

            grid.addWidget(label, row, 0)
            grid.addWidget(spin, row, 1)
            grid.addWidget(slider, row, 2)
            grid.addWidget(speed, row, 3)
            grid.setColumnStretch(2, 1)

            self.spins[joint] = spin
            self.sliders[joint] = slider
            self.speed_spins[joint] = speed
            spin.valueChanged.connect(lambda value, j=joint: self._on_spin(j, value))
            slider.valueChanged.connect(lambda value, j=joint: self._on_slider(j, value))
            speed.valueChanged.connect(
                lambda value, j=joint: self.speeds.__setitem__(j, float(value))
            )

        hint = QLabel(
            "拖动滑块设定目标，机械臂按每轴最大角速度平滑运动，数值随运动变化；"
            "连杆包围盒发生碰撞或接近限位时会变红并停止。"
        )
        hint.setWordWrap(True)
        hint.setObjectName("hint")
        grid.addWidget(hint, len(CHANNEL_INFO) + 1, 0, 1, 4)

        pose_row = QHBoxLayout()
        pose_row.setSpacing(8)

        self.btn_set_initial = QPushButton("设置初始位置")
        self.btn_set_initial.setToolTip(
            "把当前七轴角度（舵机出厂刻度 ±180°）记下来；不修改舵机零点，也不给角度加偏移"
        )
        self.btn_goto_initial = QPushButton("恢复初始位置")
        self.btn_goto_initial.setToolTip(
            "逐轴运动到上次记录的姿态（第一次用之前要先「设置初始位置」）"
        )
        self.btn_factory_zero = QPushButton("全部归零")
        self.btn_factory_zero.setToolTip(
            "逐轴回到出厂零点（舵机 0°），与自定义初始位置互不影响"
        )
        for button in (self.btn_set_initial, self.btn_goto_initial, self.btn_factory_zero):
            button.setMinimumHeight(34)
            pose_row.addWidget(button)

        self.label_initial = QLabel("未设置")
        self.label_initial.setObjectName("hint")
        pose_row.addWidget(self.label_initial, 1)
        # 三个按钮放在最上面：统一界面里 Star Arm 那格是滚动区，
        # 放底部会被折叠到可视区外，看起来像“没变化”
        grid.addLayout(pose_row, 0, 0, 1, 4)

        self.left_box = left
        left.setMinimumWidth(600)
        splitter.addWidget(left)

        if self._with_3d:
            right = QGroupBox("3D 仿真（左键旋转，滚轮缩放）")
            right_layout = QVBoxLayout(right)
            right_layout.setContentsMargins(6, 18, 6, 6)
            self.view3d = Arm3DView(self.model)
            right_layout.addWidget(self.view3d)
            splitter.addWidget(right)
            splitter.setStretchFactor(0, 0)
            splitter.setStretchFactor(1, 1)
        else:
            # 统一界面里 3D 由外部提供（复用 reBot 的 OpenGL 渲染，观感一致）
            self.view3d = None

        port_box = QGroupBox("接口（真机模式）")
        port_layout = QHBoxLayout(port_box)
        port_layout.setContentsMargins(12, 18, 12, 10)

        self.port_combo = QComboBox()
        self.port_combo.setMinimumWidth(220)
        port_layout.addWidget(self.port_combo, 1)

        self.btn_refresh = QPushButton("刷新接口")
        self.btn_connect = QPushButton("连接")
        self.btn_disconnect = QPushButton("断开")
        for button in (self.btn_refresh, self.btn_connect, self.btn_disconnect):
            button.setMinimumWidth(88)
            port_layout.addWidget(button)

        self.port_box = port_box
        root.addWidget(port_box)

        plot_box = QGroupBox("电流监控（mA，实时）")
        plot_layout = QVBoxLayout(plot_box)
        self.current_plot = CurrentPlot()
        plot_layout.addWidget(self.current_plot)

        plot_controls = QHBoxLayout()
        self.btn_plot_pause = QPushButton("暂停")
        self.btn_plot_pause.setCheckable(True)
        self.btn_plot_clear = QPushButton("清空")
        self.plot_joint_combo = QComboBox()
        self.plot_joint_combo.addItem("全部轴", "all")
        for joint, _ in CHANNEL_INFO:
            self.plot_joint_combo.addItem(joint.replace("joint", "J").replace("_left", ""), joint)
        plot_controls.addWidget(QLabel("显示："))
        plot_controls.addWidget(self.plot_joint_combo)
        plot_controls.addStretch(1)
        plot_controls.addWidget(self.btn_plot_pause)
        plot_controls.addWidget(self.btn_plot_clear)
        plot_layout.addLayout(plot_controls)
        root.addWidget(plot_box)

        self.statusBar().showMessage("仿真模式：拖动滑块查看 3D 姿态、限位与碰撞提示")
        self.statusBar().setSizeGripEnabled(False)

        self.btn_plot_pause.toggled.connect(self._on_plot_pause)
        self.btn_plot_clear.clicked.connect(self.current_plot.clear)
        self.plot_joint_combo.currentIndexChanged.connect(self._on_plot_joint_changed)

        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        self.btn_enable.clicked.connect(self._on_enable_clicked)
        self.btn_refresh.clicked.connect(self._refresh_ports)
        self.btn_connect.clicked.connect(self._on_connect_clicked)
        self.btn_disconnect.clicked.connect(self._disconnect)
        self.btn_set_initial.clicked.connect(self._on_set_initial_clicked)
        self.btn_goto_initial.clicked.connect(self._on_goto_initial_clicked)
        self.btn_factory_zero.clicked.connect(self._on_factory_zero_clicked)
        self._apply_style()

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget { background: #f4f6f9; color: #1f2329;
                font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif; font-size: 10pt; }
            QLabel#title { font-size: 16pt; font-weight: 600; color: #0f172a; }
            QLabel#statusPill { border-radius: 15px; padding: 4px 10px; font-weight: 600;
                background: #e8ebef; color: #5b6472; }
            QLabel#statusPill[state="ready"] { background: #e0edff; color: #1d4ed8; }
            QLabel#statusPill[state="on"] { background: #dcfce7; color: #15803d; }
            QLabel#statusPill[state="warn"] { background: #fef3c7; color: #b45309; }
            QLabel#hint { color: #6b7280; font-size: 9pt; padding-top: 4px; }
            QPushButton#enableBtn { border: none; border-radius: 10px; color: white;
                font-size: 12pt; font-weight: 600; background: #16a34a; }
            QPushButton#enableBtn:hover { background: #15803d; }
            QPushButton#enableBtn[state="on"] { background: #dc2626; }
            QPushButton#enableBtn[state="on"]:hover { background: #b91c1c; }
            QPushButton#enableBtn[state="sim"] { background: #2563eb; }
            QPushButton#enableBtn[state="sim"]:hover { background: #1d4ed8; }
            QPushButton#enableBtn:disabled { background: #d7dbe1; color: #8a93a0; }
            QGroupBox { background: #ffffff; border: 1px solid #e3e7ee; border-radius: 12px;
                margin-top: 16px; padding: 12px; font-weight: 600; color: #374151; }
            QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 0 6px;
                color: #64748b; font-size: 9.5pt; }
            QDoubleSpinBox { background: #f8fafc; border: 1px solid #d9dee7; border-radius: 7px;
                padding: 3px 6px; }
            QDoubleSpinBox:focus { border: 1px solid #2563eb; background: #ffffff; }
            QDoubleSpinBox::up-button, QDoubleSpinBox::down-button { width: 0; border: none; }
            QSlider::groove:horizontal { height: 6px; background: #e6e9ef; border-radius: 3px; }
            QSlider::sub-page:horizontal { background: #3b82f6; border-radius: 3px; }
            QSlider::handle:horizontal { width: 16px; height: 16px; margin: -6px 0;
                border-radius: 9px; background: #ffffff; border: 2px solid #3b82f6; }
            QSlider::handle:horizontal:disabled { border-color: #ccd2da; background: #f6f7f9; }
            QSlider::sub-page:horizontal:disabled { background: #c9d6f5; }
            QPushButton { background: #ffffff; border: 1px solid #d9dee7; border-radius: 8px;
                padding: 6px 12px; color: #374151; }
            QPushButton:hover { background: #f5f7fa; border-color: #c3cad6; }
            QPushButton:disabled { background: #f3f4f7; color: #a3aab5; border-color: #e9ecf1; }
            QComboBox { background: #ffffff; border: 1px solid #d9dee7; border-radius: 8px;
                padding: 5px 8px; }
            QStatusBar { background: #ffffff; border-top: 1px solid #e6e9ef; color: #556070; }
            """
        )

    # ------------------------------------------------------------------ 状态
    def _mode(self) -> str:
        return "real" if self.mode_combo.currentIndex() == 1 else "sim"

    def _can_move(self) -> bool:
        return self._mode() == "sim" or self.backend.enabled

    def _apply_state(self) -> None:
        sim = self._mode() == "sim"
        connected = self.backend.connected
        enabled = self.backend.enabled
        busy = self._auto_moving
        ready = sim or connected

        self.btn_enable.setEnabled(ready and not busy)
        self.btn_enable.setChecked(enabled if not sim else True)
        if busy:
            self.btn_enable.setText("运动中")
            self._restyle(self.btn_enable, "off")
        elif sim:
            self.btn_enable.setText("仿真运行")
            self._restyle(self.btn_enable, "sim")
        else:
            self.btn_enable.setText("下使能" if enabled else "上使能")
            self._restyle(self.btn_enable, "on" if enabled else "off")

        self.mode_combo.setEnabled(not busy)

        can_move = self._can_move() and not busy
        for joint in self.spins:
            self.spins[joint].setEnabled(can_move)
            self.sliders[joint].setEnabled(can_move)
            self.speed_spins[joint].setEnabled(can_move)

        # 三个初始位置按钮：仿真里也能用（只动 3D）；真机要求已连接。
        # 「恢复初始位置 / 全部归零」会自动上使能，所以不要求先使能。
        self.btn_set_initial.setEnabled(ready and not busy)
        self.btn_goto_initial.setEnabled(ready and not busy)
        self.btn_factory_zero.setEnabled(ready and not busy)

        gate = (not sim and not connected) or (sim and self.allow_connect_in_sim)
        for widget in (self.port_combo, self.btn_refresh):
            widget.setEnabled(gate)
        self.btn_connect.setEnabled(gate)
        self.btn_disconnect.setEnabled(not sim and connected)

        if sim:
            self._set_pill("仿真模式", "ready")
        elif not connected:
            self._set_pill("未连接", "off")
        elif busy:
            self._set_pill("运动中", "warn")
        elif enabled:
            self._set_pill("已使能", "on")
        else:
            self._set_pill("已连接", "ready")

    def _set_pill(self, text: str, state: str) -> None:
        self.label_status.setText(text)
        self._restyle(self.label_status, state)

    @staticmethod
    def _restyle(widget, state: str) -> None:
        widget.setProperty("state", state)
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    # ------------------------------------------------------------------ 输入
    def _on_slider(self, joint: str, value: int) -> None:
        if self._syncing or self._auto_moving:
            return
        self._homing = []
        self._homing_skipped = []
        low, high = self.display_ranges[joint]
        knob = low + value * TICK_DEG
        requested = max(low, min(high, knob))
        # 轨道上有余量，但目标只能到实测行程为止：拖进余量会被立刻弹回边界
        cmd_low, cmd_high = CMD_RANGES[joint]
        requested = max(cmd_low, min(cmd_high, requested))
        target = self._clamp_to_wall(joint, requested)
        if abs(target - knob) > TICK_DEG / 2.0:
            self._sync_slider(joint, target)
        self.target[joint] = target
        self._manual[joint] = True
        self._sync_spin(joint, self.target[joint])
        self._push_targets()

    def _on_spin(self, joint: str, value: float) -> None:
        if self._syncing or self._auto_moving:
            return
        self._homing = []
        self._homing_skipped = []
        low, high = self.display_ranges[joint]
        requested = max(low, min(high, value))
        # 输入框的 range 已经按可下发区间设过，这里再钳一次（防止 setRange 之外的路径）
        cmd_low, cmd_high = CMD_RANGES[joint]
        requested = max(cmd_low, min(cmd_high, requested))
        target = self._clamp_to_wall(joint, requested)
        if abs(target - value) > 1e-6:
            self._sync_spin(joint, target)
        self.target[joint] = target
        self._manual[joint] = True
        self._sync_slider(joint, self.target[joint])

    def _sync_spin(self, joint: str, value: float) -> None:
        spin = self.spins[joint]
        if abs(spin.value() - value) < 1e-6:
            return
        self._syncing = True
        try:
            spin.setValue(value)
        finally:
            self._syncing = False

    def _sync_slider(self, joint: str, value: float) -> None:
        low, high = self.display_ranges[joint]
        slider = self.sliders[joint]
        raw = int(round((max(low, min(high, value)) - low) / TICK_DEG))
        if slider.value() == raw:
            return
        self._syncing = True
        try:
            slider.setValue(raw)
        finally:
            self._syncing = False

    def _interacting(self, joint: str) -> bool:
        return self.sliders[joint].isSliderDown() or self.spins[joint].hasFocus()

    # ------------------------------------------------------------------ 运动
    def _on_tick(self) -> None:
        now = time.perf_counter()
        dt = min(now - self._last_tick, 0.25)
        self._last_tick = now

        self._poll_count += 1
        divisor = 1 if self.fast_poll else 3
        if (
            self._mode() == "real"
            and self.backend.connected
            and self._poll_count % divisor == 0
        ):
            self._poll_real()

        if not self._can_move():
            if self._auto_moving:
                self._homing = []
                self._auto_moving = False
                self._apply_state()
                self.statusBar().showMessage("自动运动已中止：机械臂不在使能状态")
            return

        if self._mode() == "real" and self.backend.enabled:
            self._check_stall()

        if self._homing:
            joint = self._homing[0]
            goal = self._homing_targets.get(joint, self.command[joint])
            for j, _ in CHANNEL_INFO:
                self.target[j] = goal if j == joint else self.command[j]
            if abs(self.command[joint] - goal) < HOME_TOL:
                self._pop_home_axis()
                return
            if time.perf_counter() > self._homing_deadline:
                self._homing_skipped.append(joint)
                self._homing_stuck[joint] = self.command[joint]
                for j, _ in CHANNEL_INFO:
                    self.target[j] = self.command[j]
                    self._manual[j] = False
                self._pop_home_axis(
                    announce=f"{joint} 超时，停在 {self.command[joint]:+.1f}°，继续下一轴"
                )
                return

        previous = dict(self.command)
        moved = False
        for joint, _ in CHANNEL_INFO:
            diff = self.target[joint] - self.command[joint]
            if abs(diff) < 1e-4:
                continue
            speed = self.speeds[joint]
            if self._auto_moving:
                speed = min(speed, MOVE_SPEED_CAP)
            step = speed * dt
            self.command[joint] += max(-step, min(step, diff))
            moved = True

        if not moved:
            return

        # 碰撞检查：只把"这一步新出现"的接触当作碰撞，初始姿态本身就贴着的忽略
        transforms = self.model.forward_kinematics(self._fk_radians(self.command))
        pairs = {tuple(sorted(pair)) for pair in check_collisions(self.model, transforms, self.boxes)}
        ground = set(ground_hits(world_boxes(self.model, transforms, self.boxes)))
        new_pairs = pairs - self._prev_pairs
        new_ground = ground - self._prev_ground

        if new_pairs or new_ground:
            self.command = previous
            parts = [f"{a} 与 {b}" for a, b in sorted(new_pairs)]
            parts += [f"{name} 触地" for name in sorted(new_ground)]
            self._collision_text = "、".join(parts)
            alarm = {name for pair in new_pairs for name in pair} | new_ground

            if self._homing:
                blocked = self._homing[0]
                self._homing_skipped.append(blocked)
                self._homing_stuck[blocked] = self.command[blocked]
                for j, _ in CHANNEL_INFO:
                    self.target[j] = self.command[j]
                    self._manual[j] = False
                self._update_pose(alarm_links=alarm)
                self._pop_home_axis(
                    announce=f"{blocked} 被挡住（{self._collision_text}），已跳过"
                )
                return

            # 卡住：目标回退到当前角度，滑块停在极限处，不能继续拖
            for joint, _ in CHANNEL_INFO:
                self.target[joint] = previous[joint]
                self._manual[joint] = False
            self._update_pose(alarm_links=alarm)
            self.statusBar().showMessage(f"检测到碰撞：{self._collision_text}，已停在极限处")
            return

        self._prev_pairs = pairs
        self._prev_ground = ground
        self._collision_text = ""
        for joint, _ in CHANNEL_INFO:
            if self._manual[joint] and abs(self.target[joint] - self.command[joint]) < 1e-3:
                self._manual[joint] = False
        self._update_pose(alarm_links={LINK_OF[joint] for joint in self._blocked})
        self._push_targets()

    def _arm_axis_timeout(self) -> None:
        """按当前轴的行程给一个超时，避免某一轴卡住把整套动作拖死。"""
        if not self._homing:
            return
        joint = self._homing[0]
        goal = self._homing_targets.get(joint, self.command[joint])
        speed = max(1.0, min(self.speeds[joint], MOVE_SPEED_CAP))
        travel = abs(goal - self.command[joint])
        self._homing_deadline = time.perf_counter() + travel / speed + AXIS_TIMEOUT_PAD

    def _pop_home_axis(self, announce: str = "") -> None:
        if self._homing:
            self._homing.pop(0)
        if self._homing:
            self._arm_axis_timeout()
            self.statusBar().showMessage(
                announce or f"{self._homing_label}：接下来 {self._homing[0]}"
            )
            return
        self._finish_homing()

    def _finish_homing(self) -> None:
        skipped = self._homing_skipped
        self._homing_skipped = []

        # 第一轮被挡/超时的关节，等其它轴都到位后再给一次机会
        if skipped and self._homing_pass == 1:
            self._homing_pass = 2
            self._homing = list(skipped)
            self._arm_axis_timeout()
            self.statusBar().showMessage(f"第二轮：重试被挡住的 {'、'.join(skipped)}")
            return

        self._homing_pass = 1
        stuck = dict(self._homing_stuck)
        self._homing_stuck = {}
        label = self._homing_label
        self._auto_moving = False
        self._apply_state()

        if skipped:
            detail = "\n".join(
                f"  • {joint}：停在 {stuck.get(joint, 0.0):+.1f}°" for joint in skipped
            )
            self.statusBar().showMessage(f"恢复{label}未完成：{'、'.join(skipped)} 被挡住")
            QMessageBox.warning(
                self,
                f"恢复{label}未完成",
                f"以下关节没能到达目标（已重试过一轮）：\n{detail}\n\n"
                "建议先把挡住它的关节挪开，再点一次。",
            )
        else:
            self.statusBar().showMessage(f"已到达{label}")

    def _on_plot_pause(self, checked: bool) -> None:
        self.current_plot.set_paused(checked)
        self.btn_plot_pause.setText("继续" if checked else "暂停")

    def _on_plot_joint_changed(self, index: int) -> None:
        joint = self.plot_joint_combo.itemData(index)
        if joint == "all":
            self.current_plot.set_visible_joints({name for name, _ in CHANNEL_INFO})
        elif joint:
            self.current_plot.set_visible_joints({joint})

    def _apply_ranges(self) -> None:
        """滑块轨道用显示量程，输入框用可下发量程。"""
        for joint, (low, high) in self.display_ranges.items():
            spin = self.spins[joint]
            cmd_low, cmd_high = CMD_RANGES[joint]
            spin.blockSignals(True)
            spin.setRange(cmd_low, cmd_high)
            spin.blockSignals(False)

            slider = self.sliders[joint]
            slider.blockSignals(True)
            slider.setRange(0, int(round((high - low) / TICK_DEG)))
            slider.blockSignals(False)

    def _start_leader_reader(self) -> None:
        """连上串口后拉起回读线程（断线/关闭时一定要 stop，别留僵尸线程）。"""
        self._stop_leader_reader()
        factory = self._leader_reader_factory
        if factory is not None:
            reader = factory(self.backend, self._leader_hz)
        else:
            reader = LeaderReader(self.backend, hz=self._leader_hz)
        reader.start()
        self._leader_reader = reader

    def _stop_leader_reader(self) -> None:
        reader = self._leader_reader
        self._leader_reader = None
        if reader is None:
            return
        reader.stop()
        try:
            reader.join(timeout=1.5)
        except RuntimeError:                     # 还没 start 过
            pass

    def leader_snapshot(self) -> tuple[float, dict[str, float]] | None:
        """最新一帧主臂数据 (时间戳, 角度)。遥操作页直接读这个，绕开 GUI 节奏。"""
        reader = self._leader_reader
        return reader.snapshot() if reader is not None else None

    def _poll_real(self) -> None:
        """真机回读：角度从独立读取线程的最新快照取，本函数**不碰串口**。

        * 未使能（阻尼示教 / 主臂跟随）：读快照，约 50 Hz，和 GUI 的节奏脱钩；
        * 已使能：串口归发送线程独占，仍读后端缓存（和改动前一样，约 25 Hz）。
        """
        if self.backend.enabled:
            positions = self.backend.read_positions_deg(from_cache=True)
            stamp = time.perf_counter()
        else:
            snapshot = self.leader_snapshot()
            if snapshot is None:
                return
            stamp, positions = snapshot
        if positions is None:
            return
        self._last_fb_t = stamp
        if probe is not None:
            probe.mark_leader()                  # 这一帧主臂数据的落地时刻（秒表 D 的起点）

        monitor = self.backend.read_monitor()
        if monitor:
            self.current_plot.add_sample(
                {joint: info["current"] for joint, info in monitor.items()}
            )
        # 夹爪舵机不在线时（比如拆下来检修），只跳过它，六轴照常显示/跟随
        display = {}
        for joint, _ in CHANNEL_INFO:
            value = positions.get(joint)
            if value is None:
                continue
            display[joint] = self._shift_wrap(joint, self._unwrap(joint, value))

        if not self.backend.enabled:
            # 随动（拖动示教）：手掰到哪里，界面和 3D 就跟到哪里
            for joint, value in display.items():
                low, high = self.display_ranges[joint]
                value = max(low, min(high, value))
                self.command[joint] = value
                self.target[joint] = value
                self._manual[joint] = False
                self._sync_spin(joint, value)
                self._sync_slider(joint, value)
            self._update_pose()
            # 碰撞接触只用来判断「刚碰上」这一个边沿事件，没必要每个回读周期都算：
            # 一次是正运动学 + 全量 OBB 检测，Jetson 上要几十毫秒，算在 50Hz 上
            # 就是在和主从控制线程抢 GIL（实测控制节拍被拖到 7Hz）。
            now = time.perf_counter()
            if now - self._contacts_t >= self.CONTACT_PERIOD_S:
                self._contacts_t = now
                self._prev_pairs, self._prev_ground = self._current_contacts()
            self.statusBar().showMessage("随动中：用手掰机械臂，界面/3D 同步")
            return

        # 超出限位保护：1° 容差、连续 3 次才动作；冻结在安全位并保持力矩，不直接下使能
        over = [
            (joint, value)
            for joint, value in display.items()
            if value < self.display_ranges[joint][0] - 1.0
            or value > self.display_ranges[joint][1] + 1.0
        ]
        if over:
            for joint, _ in CHANNEL_INFO:
                if joint not in {name for name, _ in over}:
                    self._over_count[joint] = 0
            for joint, _ in over:
                self._over_count[joint] = self._over_count.get(joint, 0) + 1

            confirmed = [item for item in over if self._over_count.get(item[0], 0) >= 3]
            if confirmed:
                names = []
                for joint, value in confirmed:
                    low, high = self.display_ranges[joint]
                    safe = max(low, min(high, value))
                    self.command[joint] = safe
                    self.target[joint] = safe
                    self._sync_spin(joint, safe)
                    self._sync_slider(joint, safe)
                    self._guard[joint] = "locked"
                    self._blocked.add(joint)
                    names.append(joint)
                self._update_pose(alarm_links={LINK_OF[j] for j in names})
                self.statusBar().showMessage(
                    f"超出限位：{'、'.join(names)}，已停在安全位置并保持力矩（未下使能）"
                )
                return

        temps = self.backend.read_temperatures()
        hot = {sid: value for sid, value in temps.items() if value >= MAX_TEMP_C}
        if hot:
            self.backend.disable()
            self._apply_state()
            detail = "、".join(f"ID{sid}={value:.0f}℃" for sid, value in hot.items())
            QMessageBox.critical(
                self, "安全保护：已自动下使能", f"舵机温度过高：{detail}"
            )
            return

        text = "  ".join(
            f"{joint[-1] if joint[-1].isdigit() else 'G'}:{value:+.1f}"
            for joint, value in display.items()
        )
        temp_text = (
            "  |  " + " ".join(f"{value:.0f}℃" for value in temps.values())
            if temps
            else ""
        )
        self.statusBar().showMessage(f"回读  {text}{temp_text}")

    # ------------------------------------------------------------------ 电流/卡住保护
    def _unwrap(self, joint: str, value: float) -> float:
        """把归一化到 (-180,180] 的读数接成连续角度，避免 ±180 跳变骗过保护。"""
        prev = self._last_display.get(joint)
        if prev is not None:
            while value - prev > 180.0:
                value -= 360.0
            while value - prev < -180.0:
                value += 360.0
        self._last_display[joint] = value
        return value

    @staticmethod
    def _shift_wrap(joint: str, value: float) -> float:
        """±180° 折返点修正：读数 -180 而关节量程在正侧（如 J2 0~180）时，换回 +180。

        只处理“差一整圈就能落进量程”的情况；真正超程的值原样返回，交给超限保护。
        """
        low, high = RANGES[joint]
        if low <= value <= high:
            return value
        for shifted in (value + 360.0, value - 360.0):
            if low <= shifted <= high:
                return shifted
        return value

    def _check_stall(self) -> None:
        """电流 + 跟随误差双判据；有异常先回退几步，复查通过才放行，否则锁在安全位。"""
        monitor = self.backend.read_monitor()
        if not monitor:
            return
        now = time.perf_counter()
        for joint, _ in CHANNEL_INFO:
            info = monitor.get(joint)
            if info is None:
                continue
            actual = self._unwrap(joint, info["angle"])
            command = self.command[joint]
            error = actual - command
            current = info["current"]
            base = self._cur_base.get(joint)
            if base is None:
                # 首次采样：电流已经很大就按保守基线算，别把堵转值当成正常值
                base = 300.0 if current > 700.0 else current
                self._cur_base[joint] = base
            state = self._guard.get(joint, "free")

            if state == "free" and abs(error) < 1.5:
                self._cur_base[joint] = base * 0.95 + current * 0.05
                base = self._cur_base[joint]

            hot = current > max(700.0, base * 1.6)

            if state == "free":
                self._hist[joint].append(command)
                if hot and abs(error) > 1.0:
                    self._guard[joint] = "suspect"
                    self._guard_t[joint] = now
            elif state == "suspect":
                if not hot:
                    self._guard[joint] = "free"
                elif now - self._guard_t[joint] > 0.08:
                    self._retreat(joint, current)
            elif state == "retreat":
                if abs(error) < 1.0 and now - self._guard_t[joint] > 0.25:
                    if hot:
                        self._lock_safe(joint, actual, current)
                    else:
                        self._guard[joint] = "free"
                elif hot and now - self._guard_t[joint] > 0.6:
                    self._lock_safe(joint, actual, current)
            elif state == "locked":
                away = (self.target[joint] - self._safe_cmd.get(joint, command)) * self._guard_dir.get(
                    joint, 1.0
                )
                if not hot and away < -2.0:
                    self._guard[joint] = "free"
                    self._blocked.discard(joint)

    def _retreat(self, joint: str, current: float) -> None:
        """电流过大：退回几步之前的位置，然后复查。"""
        history = list(self._hist[joint])
        safe = history[-6] if len(history) >= 6 else (history[0] if history else self.command[joint])
        self._safe_cmd[joint] = safe
        self.target[joint] = safe
        self._manual[joint] = True
        self._guard[joint] = "retreat"
        self._guard_t[joint] = time.perf_counter()
        self.statusBar().showMessage(
            f"{joint} 电流 {current:.0f}mA 偏大，已回退到 {safe:+.1f}° 复查"
        )

    def _lock_safe(self, joint: str, actual: float, current: float) -> None:
        """复查仍不合格：判定为限位/阻塞，停在安全位并保持力矩。"""
        self._guard[joint] = "locked"
        self._blocked.add(joint)
        self._homing = []
        self._homing_skipped = []
        safe = self._safe_cmd.get(joint, actual)
        # 记住“往哪个方向是障碍”，锁定时不允许再往那个方向拖
        moving = self.command[joint] - actual
        self._guard_dir[joint] = math.copysign(1.0, moving) if abs(moving) > 1e-6 else 0.0
        self.command[joint] = safe
        self.target[joint] = safe
        self._sync_spin(joint, safe)
        self._sync_slider(joint, safe)
        self.statusBar().showMessage(
            f"判定为限位/阻塞：{joint} 电流 {current:.0f}mA，已停在 {safe:+.1f}°（保持力矩）"
        )

    def _fk_radians(self, angles: dict[str, float]) -> dict[str, float]:
        """把界面角度（ROS2 约定）换算成 3D 模型（FL URDF）的关节角。"""
        result = {}
        for joint, value in angles.items():
            offset, sign = UI_TO_MODEL.get(joint, (0.0, 1.0))
            result[joint] = math.radians(offset + sign * value)
        return result

    def _update_pose(self, alarm_links: set[str] | None = None) -> None:
        transforms = self.model.forward_kinematics(self._fk_radians(self.command))
        if self.view3d is not None:
            self.view3d.update_pose(transforms)

        alarmed: set[str] = set(alarm_links or set())
        for joint, _ in CHANNEL_INFO:
            low, high = self.display_ranges[joint]
            span = high - low
            value = self.command[joint]
            if span <= 0:
                continue
            # 0° 是舵机出厂零点（J2/J3/夹爪的 0 就在量程边界上），0° 附近不算贴近限位
            if abs(value) < 1.0:
                continue
            near = span * (1.0 - ALARM_RATIO)
            if value <= low + near or value >= high - near:
                alarmed.add(LINK_OF[joint])
                if joint == "joint7_left":
                    alarmed.add("link7_right")
        if self.view3d is not None:
            self.view3d.set_alarm(alarmed)

        if not alarm_links and alarmed:
            self.statusBar().showMessage("接近限位：" + "、".join(sorted(alarmed)))
        elif not alarmed and self.view3d is not None and self.view3d._alarm:
            self.statusBar().showMessage("已离开限位区")

        # 数值跟着运动走（正在拖的轴 / 刚手动改过的轴不抢）
        for joint, _ in CHANNEL_INFO:
            if self._interacting(joint) or self._manual[joint]:
                continue
            value = self.command[joint]
            self._sync_spin(joint, value)
            self._sync_slider(joint, value)

    def _push_targets(self) -> None:
        if self._mode() != "real" or not self.backend.enabled:
            return
        # 最后一道闸：出厂的只有「实测行程内」的角度。轨道上的余量、老文件里的
        # 越界值、读数抖动，一个都不许变成舵机目标（顶牛 = 电流发热 + fault 锁死）
        raw = {}
        for joint, _ in CHANNEL_INFO:
            cmd_low, cmd_high = CMD_RANGES[joint]
            raw[joint] = max(cmd_low, min(cmd_high, self.command[joint]))
        try:
            self.backend.set_targets_deg(raw)
        except Exception as exc:
            self.statusBar().showMessage(f"下发失败：{exc}")

    # ------------------------------------------------------------------ 使能
    def _on_enable_clicked(self) -> None:
        if self._mode() == "sim":
            self.btn_enable.setChecked(True)
            return

        if not self.backend.connected:
            self.btn_enable.setChecked(False)
            QMessageBox.warning(self, "提示", "请先连接串口。")
            return

        if self.backend.enabled:
            self.backend.disable()
            self.statusBar().showMessage("已下使能，舵机已卸力")
            self._apply_state()
            return

        raw = {joint: self.command[joint] for joint, _ in CHANNEL_INFO}
        try:
            # 先设目标再使能：避免发送线程第一帧推旧目标
            self.backend.set_targets_deg(raw)
            self.backend.enable()
        except StarArmError as exc:
            QMessageBox.critical(self, "上使能失败", str(exc))
            self.btn_enable.setChecked(False)
            self._apply_state()
            return
        self.statusBar().showMessage("已使能：机械臂保持当前姿态，可设定目标角度")
        self._apply_state()

    def _has_collision(self) -> bool:
        transforms = self.model.forward_kinematics(self._fk_radians(self.command))
        return bool(check_collisions(self.model, transforms, self.boxes))

    def _current_contacts(self) -> tuple[set[tuple[str, str]], set[str]]:
        transforms = self.model.forward_kinematics(self._fk_radians(self.command))
        pairs = {tuple(sorted(pair)) for pair in check_collisions(self.model, transforms, self.boxes)}
        return pairs, set(ground_hits(world_boxes(self.model, transforms, self.boxes)))

    # ------------------------------------------------------------------ 碰撞边界
    def _contacts_at(self, joint: str, value: float):
        commands = dict(self.command)
        commands[joint] = value
        transforms = self.model.forward_kinematics(self._fk_radians(commands))
        pairs = {tuple(sorted(p)) for p in check_collisions(self.model, transforms, self.boxes)}
        ground = set(ground_hits(world_boxes(self.model, transforms, self.boxes)))
        return pairs, ground

    def _wall_limit(self, joint: str, direction: float):
        """沿 direction 拖这根轴时，碰撞（含触地）之前能到的最远角度；第二个值表示是否被挡。"""
        low, high = self.display_ranges[joint]
        current = self.command[joint]
        others = tuple(round(self.command[j], 1) for j, _ in CHANNEL_INFO if j != joint)
        key = (joint, 1 if direction > 0 else -1, round(current, 1), others)
        cached = self._wall_cache.get(key)
        if cached is not None:
            return cached

        base_pairs, base_ground = self._contacts_at(joint, current)
        far = high if direction > 0 else low

        def is_free(value: float) -> bool:
            pairs, ground = self._contacts_at(joint, value)
            return pairs <= base_pairs and ground <= base_ground

        if is_free(far):
            result, limited = far, False
        else:
            good, bad = current, far
            for _ in range(7):
                mid = (good + bad) / 2.0
                if is_free(mid):
                    good = mid
                else:
                    bad = mid
            result, limited = good, True

        if len(self._wall_cache) > 400:
            self._wall_cache.clear()
        self._wall_cache[key] = (result, limited)
        return result, limited

    def _clamp_to_wall(self, joint: str, value: float) -> float:
        low, high = self.display_ranges[joint]
        value = max(low, min(high, value))
        # 已判定限位/阻塞：不允许再往障碍方向拖
        direction = self._guard_dir.get(joint, 0.0)
        if joint in self._blocked and direction:
            if (value - self.command[joint]) * direction > 0:
                self.statusBar().showMessage(
                    f"{joint} 已锁定（疑似限位），请先往反方向拖"
                )
                return self.command[joint]
        direction = 1.0 if value >= self.command[joint] else -1.0
        wall, limited = self._wall_limit(joint, direction)
        if limited:
            # 停在碰撞点前 2°，别贴着边缘
            wall -= direction * WALL_MARGIN_DEG
            wall = max(low, min(high, wall))
        if (value - wall) * direction > 1e-6:
            self.statusBar().showMessage(
                f"{joint} 已到碰撞边界（提前 {WALL_MARGIN_DEG:.0f}° 停住）"
            )
            return wall
        return value

    # ------------------------------------------------------------------ 串口
    @staticmethod
    def _is_usb_serial(device: str) -> bool:
        """UC-01 是 CH340：Linux 下 ttyUSB*/ttyACM*，Windows 下 COM*。

        ttyTHS*/ttyS* 是 Jetson 的板载串口（调试口/扩展口），不是机械臂。
        """
        name = str(device).rsplit("/", 1)[-1].upper()
        return name.startswith("COM") or name.startswith("TTYUSB") or name.startswith("TTYACM")

    def _refresh_ports(self) -> None:
        self.port_combo.clear()
        usb: list[tuple[str, str]] = []
        other: list[tuple[str, str]] = []
        try:
            import sys as _sys

            from PySide6.QtSerialPort import QSerialPortInfo

            for info in QSerialPortInfo.availablePorts():
                name = info.portName()
                label = name
                if info.description():
                    label += f"  ({info.description()})"
                # Linux 下 serial 需要完整设备路径，QSerialPortInfo 只给 ttyUSB0
                device = name if _sys.platform.startswith("win") else f"/dev/{name}"
                (usb if self._is_usb_serial(device) else other).append((label, device))
        except Exception:
            pass

        if not usb:
            # 没有 USB 串口时不要再默认选中板载串口：那会让人以为"连上了但读不到舵机"
            self.port_combo.addItem("未发现 USB 串口（UC-01 没插好 / 换根数据线）", "")
        for label, device in usb:
            self.port_combo.addItem(label, device)
        for label, device in other:
            self.port_combo.addItem(f"{label}  ［板载串口，不是 UC-01］", device)
        if usb:
            self.port_combo.setCurrentIndex(0)

        if usb:
            self.statusBar().showMessage(
                f"已刷新串口：USB {len(usb)} 个，板载 {len(other)} 个"
            )
        else:
            self.statusBar().showMessage(
                f"没发现 USB 串口（板载 {len(other)} 个）：检查 UC-01 的 USB 线/接口"
                "（直接插 Jetson，别经过 HUB），插好后点「刷新接口」"
            )

    def _on_connect_clicked(self) -> None:
        if self._busy or self.backend.connected:
            return
        # 点连接就是要连真机：先切到真机模式，否则按钮/限位状态都不对
        if self._mode() != "real":
            self.mode_combo.setCurrentIndex(1)
        port = self.port_combo.currentData()
        if not port:
            QMessageBox.warning(
                self,
                "没有 USB 串口",
                "没发现 UC-01 的 USB 串口。\n\n"
                "  1. USB 线直接插在 Jetson 本体上（别经过 HUB），换一根能传数据的线\n"
                "  2. 插好后点「刷新接口」，列表里应该出现 ttyUSB0（Windows 是 COM*）\n"
                "  3. 选它，再点「连接」\n\n"
                "查系统有没有认到：lsusb 里应有 QinHeng CH340（1a86:7523）。",
            )
            return
        if not self._is_usb_serial(port):
            QMessageBox.warning(
                self,
                "选的是板载串口",
                f"{port} 是 Jetson 的板载串口，不是 UC-01 的 USB 串口。\n"
                "请插好 UC-01、点「刷新接口」，选 ttyUSB*（Windows 下是 COM*）。",
            )
            return

        self._busy = True
        self.btn_connect.setEnabled(False)
        self.statusBar().showMessage(f"正在连接 {port} ...（选错蓝牙串口可能会卡住）")
        worker = Worker(lambda: self.backend.connect(port), self)
        self._worker = worker
        worker.result.connect(lambda ok, msg: self._on_connect_done(ok, msg, port))
        worker.start()

    def _disconnect(self) -> None:
        """断开串口：先停回读线程，再下使能 + 卸力，界面退回未连接状态。"""
        self._busy = True
        self._stop_leader_reader()
        try:
            self.backend.disconnect()
        except Exception as exc:  # noqa: BLE001
            self.statusBar().showMessage(f"断开时出错：{exc}")
        finally:
            self._busy = False
        self._homing = []
        self._auto_moving = False
        self._last_display.clear()
        self._wall_cache.clear()
        self._blocked.clear()
        self._guard.clear()
        self._guard_dir.clear()
        for hist in self._hist.values():
            hist.clear()
        self.display_ranges = dict(RANGES)
        self._apply_ranges()
        self.command = {joint: 0.0 for joint, _ in CHANNEL_INFO}
        self.target = dict(self.command)
        for joint, _ in CHANNEL_INFO:
            self._sync_spin(joint, 0.0)
            self._sync_slider(joint, 0.0)
        self._apply_state()
        self._update_pose()
        self.statusBar().showMessage("已断开串口（机械臂已卸力）")

    def _on_connect_done(self, ok: bool, message: str, port: str) -> None:
        self._busy = False
        self._worker = None
        self.btn_connect.setEnabled(True)
        if not ok:
            self.statusBar().showMessage("连接失败")
            QMessageBox.critical(self, "连接失败", message)
            self._apply_state()
            return
        self._auto_moving = False
        self._last_display.clear()
        self._wall_cache.clear()
        self._blocked.clear()
        self._fb_state.clear()
        self._guard.clear()
        self._guard_dir.clear()
        self._over_count.clear()
        for hist in self._hist.values():
            hist.clear()

        current = self.backend.read_positions_deg()
        if current is None:
            self.statusBar().showMessage(f"已连接 {port}，但读不到角度")
            self._apply_state()
            return
        self._start_leader_reader()              # 串口交给独立线程，GUI 只读快照

        # 重新读一次自定义初始位置（文件可能被别的进程改过）
        self._initial_pose = self._load_initial_pose()
        self._update_initial_label()

        # 界面直接显示舵机出厂刻度：不做 offset、不把“当前姿态”当 0°
        # 夹爪舵机不在线时 current 里没有它，跳过（界面保留上一个值）
        display = {}
        for joint, _ in CHANNEL_INFO:
            if joint not in current:
                continue
            low, high = self.display_ranges[joint]
            value = self._shift_wrap(joint, current[joint])
            display[joint] = max(low, min(high, value))
            self._last_display[joint] = value
        self.command.update(display)
        self.target.update(display)
        for joint, _ in CHANNEL_INFO:
            self._manual[joint] = False
            if joint in display:
                self._sync_spin(joint, display[joint])
                self._sync_slider(joint, display[joint])
        self._update_pose()
        self._prev_pairs, self._prev_ground = self._current_contacts()

        extra = "；已记住上次的自定义初始位置" if self._initial_pose is not None else ""
        self.statusBar().showMessage(
            f"已连接 {port}：界面是舵机出厂刻度（没有软件偏移）{extra}"
        )
        self._apply_state()

    # ------------------------------------------------------------------ 初始位置
    def _start_move(self, targets: dict[str, float], label: str) -> None:
        """逐轴把机械臂运动到 targets（舵机原始角度，度）。"""
        if self._auto_moving:
            return

        goal = {}
        for joint, _ in CHANNEL_INFO:
            # 初始位置可能是老文件里存的越界值：按**可下发**区间钳，别顶死点
            cmd_low, cmd_high = CMD_RANGES[joint]
            goal[joint] = max(cmd_low, min(cmd_high, float(targets[joint])))

        if self._mode() == "real":
            if not self.backend.connected:
                QMessageBox.warning(self, "提示", "请先连接串口。")
                return
            # 已使能时先用缓存把目标钉在当前角，避免读反馈的几十毫秒里
            # 发送线程还在推上一个旧目标
            if self.backend.enabled:
                cached = self.backend.read_positions_deg(from_cache=True)
                if cached is not None:
                    cached = {
                        joint: self._shift_wrap(joint, float(cached[joint]))
                        for joint, _ in CHANNEL_INFO
                    }
                    self.backend.set_targets_deg(cached)

            current = self.backend.read_positions_deg()
            if current is None:
                QMessageBox.critical(
                    self, "读取失败", "读不到舵机反馈，检查电源与总线后再试。"
                )
                return
            # 先把 ±180 折返点修掉，再拿它当目标；否则 J2 读到 -180 会被当成 0
            # 夹爪不在线时它不在 current 里，跳过（这一轴本来也动不了）
            current = {
                joint: self._shift_wrap(joint, float(current[joint]))
                for joint, _ in CHANNEL_INFO
                if joint in current
            }
            if not self.backend.enabled:
                try:
                    # 先把目标设成当前角，再启动发送线程：线程第一帧就是“原地保持”
                    self.backend.set_targets_deg(current)
                    self.backend.enable()
                except StarArmError as exc:
                    QMessageBox.critical(self, "上使能失败", str(exc))
                    return
        else:
            current = dict(self.command)

        # 用 update 而不是整体替换：夹爪不在线时 current 里没有它，
        # 整体替换会把 self.command 的键也删掉，后面到处 self.command[joint] 就炸了
        self.command.update(
            {
                joint: self._shift_wrap(joint, float(current[joint]))
                for joint, _ in CHANNEL_INFO
                if joint in current
            }
        )
        self.target = dict(self.command)
        self._last_display = dict(self.command)
        self._wall_cache.clear()
        self._blocked.clear()
        self._guard.clear()
        self._guard_dir.clear()
        self._homing_targets = goal
        self._homing_label = label
        # 先腕部再肩部，一次只动一根轴，避免中途相撞
        self._homing = [
            "joint7_left", "joint6", "joint5", "joint4", "joint3", "joint2", "joint1",
        ]
        self._homing_skipped = []
        self._homing_stuck = {}
        self._homing_pass = 1
        self._auto_moving = True
        self._arm_axis_timeout()

        for joint, _ in CHANNEL_INFO:
            self._manual[joint] = False
            self._sync_spin(joint, self.command[joint])
            self._sync_slider(joint, self.command[joint])
        self._update_pose()
        self._prev_pairs, self._prev_ground = self._current_contacts()

        if self._mode() == "real":
            # 开始移动的瞬间先用当前角顶住，绝不跳向旧目标
            try:
                self.backend.set_targets_deg(self.command)
            except Exception:
                pass

        self.statusBar().showMessage(
            f"正在恢复到{label}：逐轴运动（每轴 ≤{MOVE_SPEED_CAP:.0f}°/s），"
            "碰到阻挡会跳过该轴"
        )
        self._apply_state()

    # ------------------------------------------------------------------ 初始位置持久化
    def current_angles(self) -> dict[str, float]:
        """此刻界面上的七轴角度（舵机出厂刻度，度）。"""
        return {joint: float(self.command.get(joint, 0.0)) for joint, _ in CHANNEL_INFO}

    def reload_initial_pose(self) -> None:
        """共用文件被主从跟随页改了：重读一遍，标签跟着变。"""
        self._initial_pose = self._load_initial_pose()
        self._update_initial_label()
        self._apply_state()

    def _update_initial_label(self) -> None:
        if self._initial_pose is None:
            self.label_initial.setText("未设置（摆好姿态后点「设置初始位置」）")
            self.label_initial.setToolTip("「全部归零」始终回出厂 0°")
            return
        parts = "  ".join(
            f"{joint.replace('joint', 'J').replace('_left', '')}：{self._initial_pose[joint]:+.1f}°"
            for joint, _ in CHANNEL_INFO
        )
        self.label_initial.setToolTip(f"自定义初始位置：\n{parts}")
        stamp = self._initial_pose_time
        short = stamp[5:16] if len(stamp) >= 16 else (stamp or "已记录")
        self.label_initial.setText(f"已记录 7 轴 · {short}")

    def _load_initial_pose(self) -> dict[str, float] | None:
        loaded = pose_store.load(self._initial_pose_file)
        if loaded is None:
            self._initial_pose_time = ""
            return None
        values, stamp = loaded
        self._initial_pose_time = stamp
        return values

    def _save_initial_pose(self, raw: dict[str, float]) -> None:
        payload = pose_store.save(self._initial_pose_file, raw)
        self._initial_pose_time = str(payload.get("time", ""))

    def _on_set_initial_clicked(self) -> None:
        """把当前姿态记录成「自定义初始位置」：只存角度，不改零点、不加偏移。"""
        if self._auto_moving:
            return
        if self._mode() == "sim":
            raw = dict(self.command)
        else:
            if not self.backend.connected:
                QMessageBox.warning(self, "提示", "请先连接串口。")
                return
            raw = self.backend.read_positions_deg()
            if raw is None:
                QMessageBox.critical(
                    self, "读取失败", "读不到舵机反馈，检查电源与总线后再试。"
                )
                return

        values = {
            joint: round(self._shift_wrap(joint, float(raw[joint])), 1)
            for joint, _ in CHANNEL_INFO
        }
        try:
            self._save_initial_pose(values)
        except OSError as exc:
            QMessageBox.critical(self, "保存失败", f"写入 initial_pose.json 失败：{exc}")
            return

        self._initial_pose = values
        self._update_initial_label()
        self._apply_state()
        if self.on_pose_saved is not None:
            try:
                self.on_pose_saved()
            except Exception:
                pass

        outside = [
            joint
            for joint, _ in CHANNEL_INFO
            if not (RANGES[joint][0] <= values[joint] <= RANGES[joint][1])
        ]
        message = "已记录自定义初始位置（舵机出厂刻度，未改零点、未做软件偏移）"
        if outside:
            message += f"；注意 {'、'.join(outside)} 超出软件范围，恢复时会夹到边界"
        self.statusBar().showMessage(message)

    def _on_goto_initial_clicked(self) -> None:
        if self._initial_pose is None:
            QMessageBox.information(
                self, "还没有初始位置", "先把机械臂摆到想要的姿态，再点「设置初始位置」。"
            )
            return
        self._start_move(self._initial_pose, "自定义初始位置")

    def _on_factory_zero_clicked(self) -> None:
        """全部归零 = 回到舵机出厂零点（0°），与自定义初始位置无关。"""
        self._start_move({joint: 0.0 for joint, _ in CHANNEL_INFO}, "出厂零点（0°）")

    # ------------------------------------------------------------------ 模式
    def _on_mode_changed(self) -> None:
        self._homing = []
        self._auto_moving = False
        self._last_display.clear()
        self.display_ranges = dict(RANGES)
        self._apply_ranges()
        if self._mode() == "sim":
            if self.backend.connected:
                self.backend.disconnect()
            self.statusBar().showMessage("已切到仿真模式：只驱动 3D 模型，不碰硬件")
        else:
            self.statusBar().showMessage(
                "真机模式：连接串口后，用「设置初始位置 / 恢复初始位置 / 全部归零」操作"
            )
        self._apply_state()

    def closeEvent(self, event) -> None:  # noqa: N802
        try:
            self._stop_leader_reader()
            self.backend.disconnect()
        finally:
            super().closeEvent(event)
