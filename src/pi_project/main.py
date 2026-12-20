"""reBot 遥操作上位机（Star Arm 主臂 / 界面滑块 → reBot，含仿真模式）。"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from pathlib import Path

from PySide6.QtCore import QLockFile, Qt, QTimer
from PySide6.QtGui import QFont, QSurfaceFormat
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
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
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from app.calibrate import CAL_SPEED, FAIL_TOL, PASSES, Calibrator
from app.follower import LIMITS as FOLLOWER_LIMITS
from app.follower import ReBotFollower
from app.collision import GROUND_Z, collision_state, local_boxes, world_boxes
from app.glview import ArmGLView
from app import initial_pose as pose_book
from app.leader import LeaderReader, SimLeader, StarArmLeader
from app.mapper import JOINTS, LEADER_RANGE, Mapper, fit_into, safe_range
from app.model import Model
from app.plot import CurrentPlot
from app.torque_session import TorqueSession, default_dir as torque_dir, make_name

ROOT = Path(__file__).resolve().parent
URDF = ROOT / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf"
SIGNS_FILE = ROOT / "config" / "signs.json"
# 老版本的「初始位置」文件：新文件不存在时从这里迁移一次
LEGACY_POSE_FILE = ROOT / "config" / "leader_zero.json"

LABELS = {
    "joint1": "轴1 (J1)",
    "joint2": "轴2 (J2)",
    "joint3": "轴3 (J3)",
    "joint4": "轴4 (J4)",
    "joint5": "轴5 (J5)",
    "joint6": "轴6 (J6)",
}
SHORT = {
    "joint1": "J1",
    "joint2": "J2",
    "joint3": "J3",
    "joint4": "J4",
    "joint5": "J5",
    "joint6": "J6",
    "joint7_left": "夹爪",
}

# 「初始位置」涉及七根轴，顺序和 Calibrator 里一致：夹爪 → J6 … J1
LEADER_ZERO_ORDER = ["joint7_left", "joint6", "joint5", "joint4", "joint3", "joint2", "joint1"]
# 点「定义初始位置」到点「确定」这段时间里，主臂自己动了这么多，就当成没扶稳，让他重采
MOVE_DRIFT_TOL = 3.0

# 使能后从「当前实际姿态」走到「3D 里摆好的姿态」的固定速度。
# 这段时间忽略界面上每轴的 °/s 设置：慢、可预测、不会因为某个轴设了 90°/s 而甩起来。
SYNC_SPEED_DPS = 30.0
SYNC_GRIPPER_MMPS = 30.0
SYNC_TOL_DEG = 0.3
SYNC_TOL_MM = 0.3

# 主臂数据超过这么久没更新，就认定「主臂掉线/断续」。
# 处理方式只有一种：从臂冻结在最后一条指令上（保持姿势），**绝不下使能**。
# 48V 的从臂一下使能就是整条手臂砸下来，只能由用户主动「下使能/断开从臂」触发。
LEADER_TIMEOUT_S = 0.35


def detect_serial_ports() -> list[str]:
    """列出可用的串口。

    Windows 走 QSerialPortInfo（COM3 这类名字）。
    Linux 只认 /dev/ttyUSB* 这类 USB 串口：板载的 ttyTHS*/ttyAMA0 不是主臂，
    列进来只会让下拉框看着热闹、点连接必然失败（也因此「一个都没有」这个判断才有意义）。
    """
    if sys.platform.startswith("win"):
        ports: list[str] = []
        try:
            from PySide6.QtSerialPort import QSerialPortInfo

            for info in QSerialPortInfo.availablePorts():
                name = info.portName()
                if name and name not in ports:
                    ports.append(name)
        except Exception:
            pass
        return ports

    import glob

    ports = []
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyCH343USB*"):
        ports.extend(path for path in sorted(glob.glob(pattern)) if path not in ports)
    return ports


def count_ch34x_on_bus() -> int:
    """USB 总线上有几颗 CH340/CH343（不用绑定驱动就能从 idVendor 看到）。"""
    import glob

    hits = 0
    for path in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        try:
            if Path(path).read_text(encoding="utf-8").strip() == "1a86":
                hits += 1
        except OSError:
            continue
    return hits


class _NullView(QWidget):
    """REBOT_NO_GL=1 时顶替 3D 视图（无显卡/远程调试用，接口和 ArmGLView 对齐）。"""

    def __init__(self, *args, **kwargs) -> None:  # noqa: ANN002, ANN003
        super().__init__()
        self._distance = 1.0
        self._alarm: set[str] = set()

    def set_boxes(self, boxes) -> None:  # noqa: ANN001, ARG002
        pass

    def set_show_boxes(self, show: bool) -> None:  # noqa: ARG002
        pass

    def update_pose(self, transforms) -> None:  # noqa: ANN001, ARG002
        pass

    def set_alarm(self, links) -> None:  # noqa: ANN001
        self._alarm = set(links or set())


class SafeComboBox(QComboBox):
    """滚轮不再改变选择。

    Qt 的 QComboBox 默认 focusPolicy 是 WheelFocus：鼠标滚轮扫过去就会换选项，
    连点都不用点。「单轴调整」这种一换就会把其它轴全部禁用的下拉框，
    误滚一下就会变成"从臂不跟随"，而且界面上不显眼、很难想到。
    """

    def __init__(self, *args, **kwargs) -> None:  # noqa: ANN002, ANN003
        super().__init__(*args, **kwargs)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event) -> None:  # noqa: N802, ANN001
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()


def serial_diagnosis() -> str:
    """一个串口都没有时，说清楚到底卡在哪一层。"""
    if detect_serial_ports():
        return ""
    if count_ch34x_on_bus():
        return (
            "USB 总线上能看到 CH340，但没有生成 /dev/ttyUSB*：\n"
            "  • ch341 驱动没绑上：dmesg | tail -20 看 ch341 的报错\n"
            "  • 拔插一次 UC-01，或 sudo modprobe ch341 后点「刷新」"
        )
    return (
        "USB 总线上没有 CH340（1a86:7523），系统里一个串口都没有：\n"
        "  • UC-01 的 USB 线没插好 / 线断了（换根线、换个 USB 口试试）\n"
        "  • UC-01 的 12V 电源没上电 —— 总线舵机的适配器没电时，\n"
        "    板上的 CH340 也可能不工作，电脑这边就完全看不到设备\n"
        "  • 插好后点「刷新」；还是一样就 dmesg | tail -20 看有没有 ch341 出现"
    )


def detect_can_channels() -> list[str]:
    import glob
    import os

    channels = sorted(os.path.basename(path) for path in glob.glob("/sys/class/net/can*"))
    return channels or ["can0"]


def preferred_can_channel(channels: list[str]) -> str:
    """优先选 USB-CAN（PEAK 的 pcan 驱动），其次才是板载 mttcan。"""
    import os
    from pathlib import Path

    # PEAK 的 /proc/pcan 里会列出它创建的网卡名（例如 can1）
    try:
        tokens = set(Path("/proc/pcan").read_text(encoding="utf-8", errors="ignore").split())
        for name in channels:
            if name in tokens:
                return name
    except OSError:
        pass

    # 其它 USB-CAN：sysfs 里能看到 device/driver，且不是 mttcan
    for name in channels:
        try:
            driver = os.path.basename(os.readlink(f"/sys/class/net/{name}/device/driver"))
        except OSError:
            continue
        if "mttcan" not in driver and "flexcan" not in driver:
            return name
    return channels[0]


class TeleopLoop(threading.Thread):
    """主从映射 + 目标下发：独立控制线程，不再挤在 GUI 的 16ms 定时器里。

    改之前：`mapper.step()` 跑在 GUI 线程里，界面一忙（3D 重绘、碰撞检测、串口监控）
    映射就掉到 7~11Hz，间隔还极不均匀（实测最大 235ms）。从臂只能「一格一格」追着走，
    手一快就是拖拉机。改之后这条链路自己按 STEP_HZ 跑，GUI 只负责显示，两边互不拖累。

    线程里只做：读主臂快照 → mapper.step → 写共享目标 → follower.set_targets_deg。
    不 print、不写文件、不碰任何 QWidget；要进日志的话塞给 note()，由 GUI 线程打印。
    """

    STEP_HZ = 100.0
    # 单拍 dt 的上下限：卡顿/挂起恢复时绝不能用异常 dt 去算限速（那是冲车的根源）
    MIN_DT = 1e-3
    MAX_DT = 0.05

    def __init__(self, window) -> None:
        super().__init__(name="teleop-loop", daemon=True)
        self._win = window
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._lines: list[str] = []
        self._last_error = ""
        self._last_note = ""
        self._last = time.perf_counter()
        self.rate_hz = 0.0          # 最近一秒的真实映射频率（排查用）
        self._rate_n = 0
        self._rate_t = self._last

    # ---------------------------------------------------------------- 对外
    def note(self, text: str) -> None:
        """线程里要给用户看的话先攒着，由 GUI 线程 print（控制线程不做 IO）。"""
        with self._lock:
            self._lines.append(text)
            if len(self._lines) > 50:
                del self._lines[: len(self._lines) - 50]

    def drain(self) -> list[str]:
        with self._lock:
            lines, self._lines = self._lines, []
        return lines

    def stop(self) -> None:
        self._stop_event.set()

    @property
    def last_error(self) -> str:
        return self._last_error

    # ---------------------------------------------------------------- 循环
    def run(self) -> None:
        period = 1.0 / self.STEP_HZ
        next_tick = time.perf_counter()
        self._last = next_tick
        while not self._stop_event.is_set():
            next_tick += period
            now = time.perf_counter()
            dt = self._last_dt(now)
            try:
                self._step(dt)
            except Exception as exc:      # 控制线程绝不能因为一次异常就停
                self._last_error = f"{type(exc).__name__}: {exc}"
            self._rate_n += 1
            if now - self._rate_t >= 1.0:
                self.rate_hz = self._rate_n / (now - self._rate_t)
                self._rate_n = 0
                self._rate_t = now
            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                self._stop_event.wait(sleep_for)   # 可被 stop() 立刻唤醒
            else:
                next_tick = time.perf_counter()    # 追不上了就从现在重新对齐

    def _last_dt(self, now: float) -> float:
        dt = now - self._last
        self._last = now
        return min(max(dt, self.MIN_DT), self.MAX_DT)

    # ---------------------------------------------------------------- 一拍
    def _step(self, dt: float) -> None:
        w = self._win
        if getattr(w, "_rt_managed", False):
            return
        if w._gui_drives_control():
            return        # 滑块手动 / 标定：那条老路归 GUI，这里绝不插手

        leader = w._leader_angles()
        now = time.perf_counter()
        if w._gtest:
            # 诊断用：主臂夹爪换成 1Hz 正弦，单独观察软件链路（和 GUI 那条一致）
            leader["joint7_left"] = 45.0 + 45.0 * math.sin(2.0 * math.pi * (now % 1.0))

        leader_fresh = w._leader_fresh()
        if w.reader is not None or w.leader_provider is not None:
            if not leader_fresh:
                # ── 主臂掉线 / 数据断续 ──────────────────────────────────
                # 唯一安全的处理：冻结在最后一条指令上，让从臂「保位」。
                # 不下使能、不卸力、不归零 —— 48V 的从臂一卸力就是整条砸下来。
                if not w._leader_lost:
                    w._leader_lost = True
                    w._leader_lost_since = now
                    w._leader_lost_count += 1
                    if w.reader is not None:
                        stamp = w.reader.stamp
                        age = (now - stamp) if stamp else 0.0
                        detail = f"{age:.2f}s（> {LEADER_TIMEOUT_S:.2f}s）"
                    else:
                        detail = "（Star Arm 面板没有回读）"
                    self.note(f"[安全] 主臂无数据{detail} → 从臂保持最后姿势（未下使能）")
                w.mapper.disengage()      # 断掉映射，回来时按当前姿态重新对齐
            elif w._leader_lost:
                w._leader_lost = False
                self.note(
                    f"[安全] 主臂数据恢复（断了约 {now - w._leader_lost_since:.1f}s，"
                    f"第 {w._leader_lost_count} 次） → 按当前姿态重新对齐，不会跳"
                )

        if leader_fresh and not w.mapper.engaged and w.calibrated:
            w.mapper.engage(leader, w.follower_cmd)

        if w.mapper.engaged:
            targets = w.mapper.step(leader, dt)
            for joint in JOINTS:
                if joint in w.axis_enabled:
                    w.follower_target[joint] = targets[joint]
                    w.user_target[joint] = targets[joint]
                else:
                    # 被禁用的轴冻结在当前指令角
                    w.follower_target[joint] = w.follower_cmd[joint]
            if w._gripper_enabled:
                w.gripper_target = float(targets.get("gripper", 0.0)) * 1000.0
                w.gripper_user_target = w.gripper_target
        else:
            # 没接合（未定义 / 主臂掉线）时冻结在当前指令，绝不回 0
            w.follower_target = dict(w.follower_cmd)

        # 跟随模式不做二次限速：手掰多快跟多快（台阶由发送线程的插值填平）
        w.follower_cmd = dict(w.follower_target)
        w.gripper_cmd = w.gripper_target

        message = w._apply_targets()
        if message and message != self._last_note:
            self._last_note = message
            self.note(f"下发失败：{message}")


class MainWindow(QMainWindow):
    def __init__(self, model: Model) -> None:
        super().__init__()
        self.setWindowTitle("reBot 遥操作（Star Arm → reBot）")
        self.resize(1240, 780)

        self.model = model
        # 角度范围直接读 reBot 的 URDF（joint1..6 的 <limit>），不再写死
        derived: dict[str, tuple[float, float]] = {}
        for index, name in enumerate(JOINTS, start=1):
            joint = model.joints.get(f"joint{index}")
            if joint is not None and joint.kind != "fixed":
                derived[name] = (math.degrees(joint.lower), math.degrees(joint.upper))
        # 可选覆盖：config/limits.json 里按 reBot 源码给的数值覆盖（度）
        override = ROOT / "config" / "limits.json"
        if override.exists():
            try:
                data = json.loads(override.read_text(encoding="utf-8"))
                for name, pair in data.items():
                    if name in derived and len(pair) == 2:
                        derived[name] = (float(pair[0]), float(pair[1]))
            except Exception as exc:
                print(f"limits.json 读取失败：{exc}", flush=True)
        if len(derived) == len(JOINTS):
            FOLLOWER_LIMITS[:] = [derived[name] for name in JOINTS]
            from app import mapper as _mapper_mod
            for _name, _lim in derived.items():
                _mapper_mod.FOLLOWER_LIMITS[_name] = _lim
        print("关节范围:", {k: (round(v[0], 2), round(v[1], 2)) for k, v in derived.items()}, flush=True)
        # 夹爪：两指 URDF 上限取大者（左 50mm / 右 71.5mm），FK 时各按自己的上限钳制
        _g1 = model.joints.get("gripper_joint1")
        _g2 = model.joints.get("gripper_joint2")
        self.gripper_left_max = _g1.upper if _g1 is not None else 0.05
        self.gripper_right_max = _g2.upper if _g2 is not None else 0.05
        self.gripper_max_mm = max(self.gripper_left_max, self.gripper_right_max) * 1000.0
        # 映射层的限速：300°/s，和 follower 的 RAMP_MAX_DPS 对齐。
        # 以前这里是 800，但发送线程的插值本来就钳在 300（follower.py:91），
        # 800 从来没真正生效过；两个数对齐之后，「最大速度」只有一个答案。
        self.mapper = Mapper(max_speed=300.0)
        self.mapper.load_signs(SIGNS_FILE)
        self.sign_boxes: dict[str, QCheckBox] = {}
        self.enable_boxes: dict[str, QCheckBox] = {}
        self.axis_enabled: set[str] = set(JOINTS)
        self.target_spins: dict[str, QDoubleSpinBox] = {}
        self.speed_spins: dict[str, QSpinBox] = {}
        self.sliders: dict[str, QSlider] = {}
        self.sim = SimLeader()
        self.reader: LeaderReader | None = None
        self.follower = ReBotFollower()
        # 力矩存图取的是「从臂自己 20Hz 反馈排空」那一刻的数据，不是界面节拍：
        # 界面忙起来会掉到 9Hz，用它采样会把毛刺全混叠掉（docx/28 §9）。
        self.follower.on_torque_sample = self._on_follower_torque
        self._torque_lock = threading.Lock()
        self.follower_target = {joint: 0.0 for joint in JOINTS}
        self.user_target = {joint: 0.0 for joint in JOINTS}
        self.follower_cmd = {joint: 0.0 for joint in JOINTS}
        self.follower_actual = {joint: 0.0 for joint in JOINTS}
        # 默认速度参照 Star Arm：J1/J2/J6 = 90，J3 = 45，J4/J5 = 60
        self.speeds = {
            "joint1": 90.0,
            "joint2": 90.0,
            "joint3": 45.0,
            "joint4": 60.0,
            "joint5": 60.0,
            "joint6": 90.0,
        }
        # 夹爪：单指行程 0~50mm
        self.gripper_target = 0.0
        self.gripper_user_target = 0.0
        self.gripper_cmd = 0.0
        self.gripper_speed = 50.0
        # 使能后「同步到 3D 姿态」的固定速度：不受上面这些滑块影响
        self._sync_pose = False
        self._sync_started = 0.0
        self._gripper_over = 0.0
        # 「开始跟随」之后打 5 秒主从追踪（定位 J2 下沉）
        self._cal_trace_until = 0.0
        self._cal_trace_t = 0.0

        self._manual_gripper = False
        self.sim_follower = False
        self.sim_enabled = False
        # 「初始位置」：点「定义初始位置」那一刻两台的姿态，存在 config/leader_zero.json。
        # 主臂存舵机空间角（±180）；从臂存同一姿态的关节角（gripper 是 mm）。
        # 第一次没有文件 = 两臂都全 0。
        # 「初始位置」和单臂控制（Star Arm）共用同一个文件：谁设置都同步。
        # 新文件还没有、但老 leader_zero.json 在时，自动把老姿态迁移过来。
        self.leader_zero_file = pose_book.default_path()
        self.pose_file = self.leader_zero_file
        pose_book.migrate_if_needed(self.leader_zero_file, LEGACY_POSE_FILE)
        # unified 用这三个钩子把「单臂控制」页和主从页的初始位置打通：
        #   leader_provider：串口在 Star Arm 面板手里时，从面板拿角度（不额外占串口）
        #   on_pose_saved  ：这边写了共用文件，通知另一边刷新
        self.leader_provider = None
        self.on_pose_saved = None
        self._leader_zero = self._load_leader_zero()
        self._initial_defined = False
        self._follower_zero = self._load_follower_zero(self._leader_zero)
        # 模式互锁：切换模式前必须两台都下使能，所以要记住上一格选择
        self._source_prev: str = "leader"
        self._follower_mode_prev: str = "sim"
        self._internal_switch = False
        self._reverting = False
        # 主臂掉线看门狗：掉线时从臂保持，恢复后按当前姿态重新对齐（不会跳）
        self._leader_lost = False
        self._leader_lost_since = 0.0
        self._leader_lost_count = 0
        # unified 用这个钩子把主臂电流喂给 Star Arm 那块电流图（不需要额外串口流量）
        self.on_leader_monitor = None
        self._leader_mon_divider = 0
        # 状态机：没定义初始位置之前不允许进入跟随
        self.calibrated = False
        self.cal_result = ""
        self._cal_result_seen = ""
        self._cal_result_t = 0.0
        self.cal = Calibrator(self)
        self._syncing = False
        self.boxes = local_boxes(model)
        self.alarm_axes: set[str] = set()
        self._safety_text = ''
        self.follower_error = ''
        self.leader_error = ''
        self._safety_score = (0, 0.0)
        self._cand_cache = (None, True)
        self._safety_divider = 0
        self._status_cache = ''
        self._dbg_ticks = 0
        self._dbg_sum = 0.0
        self._leader_text_cache = ''
        # 控制线程（TeleopLoop）要用的开关，全部快照成纯 Python 值：
        # 线程不许直接读 QWidget（Qt 只保证 GUI 线程能碰控件）。
        self._source_cache = "leader"      # 当前控制源（在 _on_source_changed 里同步）
        self._gripper_enabled = True       # 夹爪轴是否在用（GUI 线程每拍更新）
        self._rt_managed = False
        self._rt_sync_hook = None
        self.control: TeleopLoop | None = None
        # 夹爪链路诊断：REBOT_GRIPPER_LOG=路径 记录主臂/目标/输出；REBOT_GRIPPER_TEST=1 用正弦替代主臂夹爪
        self._gtest = bool(os.environ.get("REBOT_GRIPPER_TEST"))
        self._glog_t = 0.0
        self._glog = None
        _glog_path = os.environ.get("REBOT_GRIPPER_LOG")
        if _glog_path:
            try:
                self._glog = open(_glog_path, "w", encoding="utf-8")
                self._glog.write("t,leader_deg,target_mm,cmd_mm\n")
            except Exception:
                self._glog = None
        self._prev_target = {joint: 0.0 for joint in JOINTS}
        self._manual = {joint: False for joint in JOINTS}
        # 力矩存图（docx/28）：一次「上使能 → 下使能」= 一个周期 = 一张 PNG
        self._torque_session: TorqueSession | None = None
        self._torque_seq = 0
        self._last_torque_seq = -1
        self._torque_dir = torque_dir()
        self._torque_enabled_prev = False
        # 图上要写清楚「这一张是哪个回读档位跑出来的」：unified 会把上游节拍接进来
        # 签名 () -> (目标 Hz, 实测 Hz)
        self.leader_rate_source = None
        self._alarm_hits = 0
        self._alarm_links = set()
        self._display_divider = 0
        self._wall_cache = {}
        # 初始姿态本来就重叠的连杆对（正常装配）不算碰撞
        zero = model.forward_kinematics({})
        # 回到调整前：地面固定为 GROUND_Z（-20mm）
        self.ground_z = GROUND_Z
        base_pairs, base_depth, base_ground, base_gdepth = collision_state(
            model, zero, self.boxes, skip_distance=2, ground_z=self.ground_z
        )
        self._base_pairs = {tuple(sorted(pair)) for pair in base_pairs}
        self._base_ground = set(base_ground)
        # 零位基准分（含装配重叠深度），保证首帧比较一致
        self._safety_score = (0, round(base_depth + base_gdepth, 4))
        self._last_tick = time.perf_counter()
        self._ports_cache: list[str] = []

        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(12, 12, 12, 8)
        root.setSpacing(10)
        root.addWidget(self._build_panel(), 0)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        if os.environ.get("REBOT_NO_GL"):
            self.view = _NullView()
        else:
            self.view = ArmGLView(model)
            self.view.set_boxes(self.boxes)
            self.chk_boxes.toggled.connect(self.view.set_show_boxes)
        right_layout.addWidget(self.view, 1)
        self.torque_plot = CurrentPlot(unit="Nm", min_max=5.0, signed=True)
        self.torque_plot.setMinimumHeight(150)
        self.torque_plot.setMaximumHeight(190)
        right_layout.addWidget(self.torque_plot, 0)
        root.addWidget(right, 1)

        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self._on_tick)
        self.timer.start(16)

        # 串口自动扫描：插上 UC-01 不用重启程序，下拉框自己会更新
        self._port_poll = QTimer(self)
        self._port_poll.timeout.connect(lambda: self._refresh_ports())
        self._port_poll.start(2000)

        self._apply_style()
        self._refresh_state()

        # 主从映射 / 下发交给独立线程：B 不再受 GUI 卡顿影响（以前 7~11Hz、最大 235ms）
        self._source_cache = self._source()
        self.control = TeleopLoop(self)
        self.control.start()
    # ------------------------------------------------------------ UI
    def _build_panel(self) -> QWidget:
        panel = QWidget()
        panel.setMinimumWidth(520)
        panel.setMaximumWidth(16777215)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        title = QLabel("reBot 从臂控制")
        title.setObjectName("title")
        layout.addWidget(title)

        # 顶部：控制源 + 模式
        self.follower_mode = SafeComboBox()
        self.follower_mode.addItem("仿真模式", "sim")
        self.follower_mode.addItem("真机模式", "can")
        self.follower_mode.currentIndexChanged.connect(self._on_follower_mode_changed)

        top_row = QHBoxLayout()
        top_row.addWidget(QLabel("控制源"))
        self.source_combo = SafeComboBox()
        self.source_combo.addItem("主臂跟随", "leader")
        self.source_combo.addItem("滑块手动", "manual")
        self.source_combo.currentIndexChanged.connect(self._on_source_changed)
        top_row.addWidget(self.source_combo, 1)
        top_row.addWidget(QLabel("模式"))
        top_row.addWidget(self.follower_mode, 1)
        layout.addLayout(top_row)

        # 状态胶囊 + 大按钮（仿真运行 / 上使能）
        action_row = QHBoxLayout()
        self.pill = QLabel("仿真模式")
        self.pill.setObjectName("pill")
        self.pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.pill.setMinimumWidth(130)
        action_row.addWidget(self.pill)
        self.btn_sim = QPushButton("仿真运行")
        self.btn_sim.setCheckable(True)
        self.btn_sim.setObjectName("run")
        self.btn_sim.toggled.connect(self._on_sim_run_toggled)
        action_row.addWidget(self.btn_sim, 1)
        layout.addLayout(action_row)

        # 主臂
        self.leader_box = QGroupBox("主臂 Star Arm")
        leader_box = self.leader_box
        leader_layout = QHBoxLayout(leader_box)
        self.mode_combo = SafeComboBox()
        self.mode_combo.addItem("仿真", "sim")
        self.mode_combo.addItem("真机", "real")
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        self.port_combo = SafeComboBox()
        for device in detect_serial_ports():
            self.port_combo.addItem(device)
        if self.port_combo.count() == 0:
            self.port_combo.addItem("（未发现串口，点右侧「刷新」）")
        self.btn_connect = QPushButton("连接主臂")
        self.btn_connect.clicked.connect(self._on_connect_clicked)
        self.btn_port_refresh = QPushButton("刷新")
        self.btn_port_refresh.setToolTip("重新扫描串口（插好 UC-01 后点一下）")
        self.btn_port_refresh.setMinimumWidth(56)
        self.btn_port_refresh.clicked.connect(lambda: self._refresh_ports(verbose=True))
        leader_layout.addWidget(self.mode_combo, 1)
        leader_layout.addWidget(self.port_combo, 1)
        leader_layout.addWidget(self.btn_port_refresh)
        leader_layout.addWidget(self.btn_connect)
        layout.addWidget(leader_box)

        # 从臂 CAN 接口（真机模式）
        follower_box = QGroupBox("从臂接口（真机模式）")
        follower_layout = QHBoxLayout(follower_box)
        self.can_combo = SafeComboBox()
        channels = detect_can_channels()
        self.can_combo.addItems(channels)
        self.can_combo.setCurrentText(preferred_can_channel(channels))
        self.btn_follower = QPushButton("连接从臂")
        self.btn_follower.clicked.connect(self._on_follower_connect)
        self.btn_enable = QPushButton("使能")
        self.btn_enable.setCheckable(True)
        self.btn_enable.clicked.connect(self._on_enable_clicked)
        self.btn_enable.hide()
        follower_layout.addWidget(self.can_combo, 1)
        follower_layout.addWidget(self.btn_follower)
        layout.addWidget(follower_box)

        # 关节表（启用 + 数值框 + 滑块 + °/s + 反向）
        box = QGroupBox("关节控制（单位：度，带最大角速度限制）")
        grid = QGridLayout(box)
        grid.setVerticalSpacing(4)
        grid.setColumnStretch(3, 1)
        headers = ["轴", "启用", "目标(°)", "滑块", "°/s", "反向"]
        for col, text in enumerate(headers):
            label = QLabel(text)
            label.setObjectName("hint")
            grid.addWidget(label, 0, col)

        for row, joint in enumerate(JOINTS, start=1):
            grid.addWidget(QLabel(LABELS[joint]), row, 0)

            index = JOINTS.index(joint)
            lo, hi = FOLLOWER_LIMITS[index]

            enabled = QCheckBox()
            enabled.setChecked(True)
            enabled.setToolTip("取消勾选后该轴被冻结，滑块/输入框都不能改，避免误触")
            enabled.toggled.connect(lambda checked, j=joint: self._on_axis_enabled(j, checked))
            self.enable_boxes[joint] = enabled
            grid.addWidget(enabled, row, 1)

            spin = QDoubleSpinBox()
            spin.setRange(lo, hi)
            spin.setDecimals(1)
            spin.setSingleStep(0.5)
            spin.setSuffix(" °")
            spin.setMinimumWidth(96)
            spin.valueChanged.connect(lambda value, j=joint: self._on_target_spin(j, value))
            self.target_spins[joint] = spin
            grid.addWidget(spin, row, 2)

            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(int(lo * 10), int(hi * 10))
            slider.valueChanged.connect(lambda value, j=joint: self._on_slider(j, value))
            self.sliders[joint] = slider
            grid.addWidget(slider, row, 3)

            speed = QSpinBox()
            speed.setRange(5, 180)
            speed.setSingleStep(5)
            speed.setValue(int(self.speeds[joint]))
            speed.setSuffix(" °/s")
            speed.setMinimumWidth(88)
            speed.valueChanged.connect(lambda value, j=joint: self._on_speed_changed(j, value))
            self.speed_spins[joint] = speed
            grid.addWidget(speed, row, 4)

            chk = QCheckBox()
            chk.setToolTip("勾选后该轴方向取反")
            chk.setChecked(self.mapper.sign.get(joint, 1.0) < 0)
            chk.toggled.connect(lambda checked, j=joint: self._on_sign_toggled(j, checked))
            self.sign_boxes[joint] = chk
            grid.addWidget(chk, row, 5)

        # ---- 夹爪（第 7 轴，prismatic 0~50mm，单指行程）----
        grow = len(JOINTS) + 1
        grid.addWidget(QLabel("夹爪"), grow, 0)

        self.gripper_enable = QCheckBox()
        self.gripper_enable.setChecked(True)
        self.gripper_enable.setToolTip("取消勾选后夹爪被冻结")
        self.gripper_enable.toggled.connect(self._on_gripper_enabled)
        grid.addWidget(self.gripper_enable, grow, 1)

        self.gripper_spin = QDoubleSpinBox()
        self.gripper_spin.setRange(0.0, self.gripper_max_mm)
        self.gripper_spin.setDecimals(1)
        self.gripper_spin.setSingleStep(1.0)
        self.gripper_spin.setSuffix(" mm")
        self.gripper_spin.setMinimumWidth(96)
        self.gripper_spin.setToolTip("夹爪开口指令（0=闭合）；真机有反馈时 3D 画的是实际开口")
        self.gripper_spin.valueChanged.connect(self._on_gripper_spin)
        grid.addWidget(self.gripper_spin, grow, 2)

        self.gripper_slider = QSlider(Qt.Orientation.Horizontal)
        self.gripper_slider.setRange(0, int(round(self.gripper_max_mm * 10)))
        self.gripper_slider.valueChanged.connect(self._on_gripper_slider)
        grid.addWidget(self.gripper_slider, grow, 3)

        self.gripper_speed_spin = QSpinBox()
        self.gripper_speed_spin.setRange(5, 200)
        self.gripper_speed_spin.setSingleStep(5)
        self.gripper_speed_spin.setValue(50)
        self.gripper_speed_spin.setSuffix(" mm/s")
        self.gripper_speed_spin.setMinimumWidth(88)
        self.gripper_speed_spin.setToolTip("只影响「滑块手动」；主臂跟随时夹爪 1:1 跟手，不受这个限速")
        self.gripper_speed_spin.valueChanged.connect(self._on_gripper_speed)
        grid.addWidget(self.gripper_speed_spin, grow, 4)

        # 夹爪方向：和六轴同一列，反了就勾上（表现为 0mm ↔ 全开 对调）
        self.gripper_sign = QCheckBox()
        self.gripper_sign.setToolTip("勾选后夹爪开口方向取反（滑块往右 = 夹紧）")
        self.gripper_sign.setChecked(float(self.follower.gripper_cfg.get("sign", 1.0)) < 0)
        self.gripper_sign.toggled.connect(self._on_gripper_sign)
        grid.addWidget(self.gripper_sign, grow, 5)

        layout.addWidget(box)

        solo_row = QHBoxLayout()
        solo_row.addWidget(QLabel("单轴调整"))
        self.solo_combo = SafeComboBox()
        self.solo_combo.setToolTip(
            "选一根轴后，其余轴会被全部禁用（只调这一根）。\n"
            "调完请选回「选择…」或点「全部启用」，否则从臂只有这一根会跟随。"
        )
        self.solo_combo.addItem("选择…", "")
        for joint in JOINTS:
            self.solo_combo.addItem(LABELS[joint], joint)
        self.solo_combo.addItem("夹爪", "gripper")
        self.solo_combo.currentIndexChanged.connect(self._on_solo_changed)
        solo_row.addWidget(self.solo_combo, 1)
        btn_all = QPushButton("全部启用")
        btn_all.clicked.connect(lambda: self._set_all_enabled(True))
        btn_none = QPushButton("全部禁用")
        btn_none.clicked.connect(lambda: self._set_all_enabled(False))
        solo_row.addWidget(btn_all)
        solo_row.addWidget(btn_none)
        layout.addLayout(solo_row)

        self.chk_boxes = QCheckBox("显示 OBB 包围盒")
        self.chk_boxes.setToolTip("在 3D 里画出每个连杆的有向包围盒线框")
        layout.addWidget(self.chk_boxes)

        hint = QLabel(
            "滑块手动：不需要接主臂，直接用滑块或输入框控制从臂；主臂跟随：只读显示主臂角度。"
        )
        hint.setObjectName("hint")
        hint.setWordWrap(True)
        layout.addWidget(hint)

        zero_row = QHBoxLayout()
        self.leader_text = QLabel("主臂：—")
        self.leader_text.setObjectName("hint")
        zero_row.addWidget(self.leader_text, 1)
        self.btn_cal = QPushButton("设置初始位置")
        self.btn_cal.setToolTip(
            "把主臂【此刻】的姿态记成两台的「初始位置」，并让从臂摆成同样的姿态\n"
            "（六轴按主臂的关节角、按 URDF 限位夹紧；速度固定 30°/s，一次只动一根轴）。\n"
            "被挡住的轴重试 3 轮，还过不去就判失败（从臂保持不动，不会掉）。"
        )
        self.btn_cal.clicked.connect(self._on_calibrate_clicked)
        zero_row.addWidget(self.btn_cal)
        self.btn_zero = QPushButton("恢复初始位置")
        self.btn_zero.setToolTip(
            "两台都回到「设置初始位置」记下的那个姿态：\n"
            "从臂先逐轴回它的初始位置（30°/s），再让主臂自己走回主臂初始位置。\n"
            "切换模式前必须先给两台设备下使能。"
        )
        self.btn_zero.clicked.connect(self._on_home_clicked)
        zero_row.addWidget(self.btn_zero)
        layout.addLayout(zero_row)

        self.status_label = QLabel("")
        self.status_label.setWordWrap(True)
        self.status_label.setMinimumHeight(118)
        self.status_label.setObjectName("status")
        layout.addWidget(self.status_label)
        layout.addStretch(1)
        return panel

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow,
    QMessageBox, QWidget { background: #f4f6f9; color: #1f2329;
                font-family: "Noto Sans CJK SC", "Microsoft YaHei UI", sans-serif; }
            QLabel#title { font-size: 19px; font-weight: 700; }
            QLabel#hint { color: #6b7280; font-size: 12px; }
            QLabel#status { color: #374151; background: #ffffff; border: 1px solid #e5e7eb;
                border-radius: 8px; padding: 7px; font-size: 12px; }
            QLabel#pill { border-radius: 10px; padding: 8px 10px; font-weight: 700;
                background: #e5e7eb; color: #374151; }
            QLabel#pill[state="ok"] { background: #dcfce7; color: #166534; }
            QLabel#pill[state="off"] { background: #fee2e2; color: #991b1b; }
            QPushButton { background: #2563eb; color: white; border: none; padding: 6px 12px;
                border-radius: 8px; }
            QPushButton:checked { background: #16a34a; }
            QPushButton:disabled { background: #cbd5e1; color: #64748b; }
            QPushButton#run { font-size: 15px; font-weight: 700; padding: 8px 18px;
                background: #2563eb; }
            QPushButton#run:checked { background: #16a34a; }
            QGroupBox { background: white; border: 1px solid #e5e7eb; border-radius: 10px;
                margin-top: 8px; padding: 6px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; color: #6b7280; }
            """
        )

    # ------------------------------------------------------------ 状态判断
    def _source(self) -> str:
        return self.source_combo.currentData() or "leader"

    def _follower_is_sim(self) -> bool:
        return self.follower_mode.currentData() == "sim"

    def _active(self) -> bool:
        return (self.follower.connected and self.follower.enabled) or (
            self.sim_follower and self.sim_enabled
        )

    def _gui_drives_control(self) -> bool:
        """这一拍的目标/下发归谁：GUI（滑块手动 / 定义初始位置）还是控制线程（主臂跟随）。

        两边必须严格互斥，否则会各写各的目标。**只读纯 Python 变量**，控制线程也能调。
        """
        return bool(self.cal.active or self._source_cache != "leader")

    # ------------------------------------------------------------ 模式与互锁
    def _mode_now(self) -> str:
        """idle / cal / zero / follow —— 界面上此刻处于哪个模式。"""
        if self.cal.active:
            return self.cal.kind
        if self.calibrated and self.mapper.engaged and self._follower_powered():
            return "follow"
        return "idle"

    def _mode_name(self) -> str:
        return {
            "idle": "空闲",
            "cal": "设置初始位置中",
            "home": "恢复初始位置中",
            "follow": "主臂跟随",
        }.get(self._mode_now(), "空闲")

    def _follower_powered(self) -> bool:
        """从臂有没有力：和下拉框现在选的是仿真还是真机无关，谁使能了就算谁。"""
        if self.follower.connected and self.follower.enabled:
            return True
        return bool(self.sim_follower and self.sim_enabled)

    def _switch_guard(self, action: str) -> str:
        """切换模式前的互锁：两台都必须先下使能，谁都不许带着力切。"""
        if self.cal.active:
            return (
                f"「{self.cal.label}」正在进行中：等它结束"
                "（或再点一次那个按钮中止）再切换"
            )
        if self._mode_now() == "follow":
            return (
                "现在正在跟随：先把两台设备下使能（点大按钮「下使能」，"
                f"主臂同时松手），再切到「{action}」"
            )
        if self._follower_powered():
            return f"从臂还在使能状态：先点大按钮「下使能」，再切到「{action}」"
        if self.cal.leader_holding:
            return f"主臂还在位置保持：先让它松手，再切到「{action}」"
        return ""

    def power_follower_on(self, why: str = "") -> str:
        """定义/回归初始位置要动从臂：这里只**检查**它准备好了没有。

        连接（CAN）和上使能都只能由用户在界面上自己点：48V 的臂不该因为
        点了一个「恢复初始位置」就自己上电握死。返回空串 = 可以开始。
        """
        if self._follower_is_sim():
            self.sim_follower = True
            self.sim_enabled = True
            for joint in JOINTS:
                self.user_target[joint] = self.follower_actual[joint]
            self._update_pill()
            self._refresh_state()
            return ""
        if not self.follower.connected:
            return (
                "reBot 的 CAN 还没连接：先在「接口」里点 reBot「连接」（can0），"
                "再点右上角「reBot 上使能」，然后重来一次。"
            )
        if not self.follower.enabled:
            return (
                "reBot 还没上使能：先点右上角「reBot 上使能」"
                "（它不会自己上电，需要你手动点），再重来一次。"
            )
        pos = self.follower.positions_deg()
        if pos:
            self.follower_cmd = {j: pos[i] for i, j in enumerate(JOINTS)}
            self.follower_target = dict(self.follower_cmd)
            self.user_target = dict(self.follower_cmd)
        self._seed_gripper_from_actual()
        self._update_pill()
        self._refresh_state()
        print(f"从臂检查通过，开始运动（{why or '流程'}）", flush=True)
        return ""

    def on_follow_engaged(self) -> None:
        """定义/回归初始位置接合完映射：开始打印 5 秒主从对照（定位 J2 下沉）。"""
        self._cal_trace_until = time.perf_counter() + 5.0
        self._cal_trace_t = 0.0
        print("[跟随追踪] 开始记录 5 秒（主臂角度 / 从臂指令 / 从臂实际）", flush=True)

    def _set_source(self, index: int) -> None:
        """内部改控制源：不触发互锁（用户手点才拦）。"""
        self._internal_switch = True
        try:
            self.source_combo.setCurrentIndex(index)
        finally:
            self._internal_switch = False

    def _restore_source(self) -> None:
        index = self.source_combo.findData(self._source_prev)
        if index < 0:
            return
        # 只是把下拉框拨回去：不许触发切换流程（否则会把旧模式重新初始化一遍）
        self._reverting = True
        try:
            self.source_combo.setCurrentIndex(index)
        finally:
            self._reverting = False

    # ------------------------------------------------------------ 事件
    def _on_axis_enabled(self, joint: str, checked: bool) -> None:
        if checked:
            self.axis_enabled.add(joint)
        else:
            self.axis_enabled.discard(joint)
            # 冻结在当前指令角，不让它继续动
            self.follower_target[joint] = self.follower_cmd[joint]
            self.user_target[joint] = self.follower_cmd[joint]
            self._syncing = True
            try:
                self.target_spins[joint].setValue(self.follower_cmd[joint])
                self.sliders[joint].setValue(int(round(self.follower_cmd[joint] * 10)))
            finally:
                self._syncing = False
        self._apply_axis_widgets()

    def _set_all_enabled(self, value: bool) -> None:
        self.solo_combo.setCurrentIndex(0)
        for joint in JOINTS:
            self.enable_boxes[joint].setChecked(value)
        # 夹爪和六轴同一套开关：全部启用/禁用要连它一起
        self.gripper_enable.setChecked(value)
        self._apply_axis_widgets()

    def _on_solo_changed(self) -> None:
        joint = self.solo_combo.currentData()
        if not joint:
            return
        if joint == "gripper":
            # 只调夹爪：六轴冻结
            self.axis_enabled = set()
            for name in JOINTS:
                self.enable_boxes[name].blockSignals(True)
                self.enable_boxes[name].setChecked(False)
                self.enable_boxes[name].blockSignals(False)
                self.follower_target[name] = self.follower_cmd[name]
                self.user_target[name] = self.follower_cmd[name]
            self.gripper_enable.setChecked(True)
            self._apply_axis_widgets()
            return
        self.axis_enabled = {joint}
        for name in JOINTS:
            self.enable_boxes[name].blockSignals(True)
            self.enable_boxes[name].setChecked(name == joint)
            self.enable_boxes[name].blockSignals(False)
            if name != joint:
                self.follower_target[name] = self.follower_cmd[name]
                self.user_target[name] = self.follower_cmd[name]
        self._apply_axis_widgets()
    # 锁住时给滑块换一套灰色皮肤：全局样式表把 QWidget 的 color 都写死了，
    # 光 setEnabled(False) 在屏幕上几乎看不出区别，用户会以为「能拖」。
    _LOCKED_SLIDER_QSS = (
        "QSlider::groove:horizontal{background:#e4e8ee;height:6px;border-radius:3px;}"
        "QSlider::handle:horizontal{background:#c7cedb;width:12px;margin:-4px 0;"
        "border-radius:6px;}"
    )
    _LOCKED_SPIN_QSS = "QDoubleSpinBox{background:#eef1f5;color:#a8b1be;}"

    def _style_locked(self, widget, locked: bool) -> None:
        qss = self._LOCKED_SPIN_QSS if "Spin" in type(widget).__name__ else self._LOCKED_SLIDER_QSS
        widget.setStyleSheet(qss if locked else "")

    def _apply_axis_widgets(self) -> None:
        manual = self._source() == "manual"
        # 真机已连接但没使能：指令根本发不出去（set_targets_deg 会直接 return），
        # 这时候让滑块能动只会骗人，直接锁住并在 tooltip / 状态栏说明原因
        dead = (not self._follower_is_sim()) and self.follower.connected and not self.follower.enabled
        # 主臂跟随下也不该手动拖
        editable = manual and not dead
        for joint in JOINTS:
            on = joint in self.axis_enabled
            self.sliders[joint].setEnabled(on and editable)
            self.target_spins[joint].setEnabled(on and editable)
            self.speed_spins[joint].setEnabled(on)
            self._style_locked(self.sliders[joint], not (on and editable))
            self._style_locked(self.target_spins[joint], not (on and editable))
            if dead and on:
                hint = "从臂已连接但未使能：点大按钮「上使能」之后才动得了真机"
            elif not manual:
                hint = "控制源是「主臂跟随」：想手动拖滑块请先切成「滑块手动」"
            else:
                hint = ""
            self.sliders[joint].setToolTip(hint)
            self.target_spins[joint].setToolTip(hint)
        # 夹爪和六轴同一套规则：禁用了就灰掉，跟随模式下也不允许手动拖
        grip_on = self.gripper_enable.isChecked()
        self.gripper_slider.setEnabled(grip_on and editable)
        self.gripper_spin.setEnabled(grip_on and editable)
        self.gripper_speed_spin.setEnabled(grip_on)
        self._style_locked(self.gripper_slider, not (grip_on and editable))
        self._style_locked(self.gripper_spin, not (grip_on and editable))

    def _check_safety(self, transforms: dict) -> None:
        """碰撞 / 触地 / 接近限位：标红并提示；是否放行目标由 _on_tick 判断。"""
        alarm_links: set[str] = set()
        reasons: list[str] = []
        alarm_axes: set[str] = set()

        try:
            pairs, max_depth, ground, ground_depth = collision_state(
                self.model, transforms, self.boxes, skip_distance=2, ground_z=self.ground_z
            )
        except Exception:
            pairs, max_depth, ground, ground_depth = [], 0.0, [], 0.0

        new_pairs = {tuple(sorted(pair)) for pair in pairs} - self._base_pairs
        new_ground = set(ground) - self._base_ground
        for a, b in new_pairs:
            alarm_links.update((a, b))
            reasons.append(f"{a} 与 {b} 碰撞")
        for name in new_ground:
            alarm_links.add(name)
            reasons.append(f"{name} 触地")

        for index, joint in enumerate(JOINTS):
            lo, hi = FOLLOWER_LIMITS[index]
            value = self.follower_cmd[joint]
            # 0° 是初始姿态：J2/J3 的 0 本身就是限位，这一端不检查
            near_low = abs(lo) > 1e-6 and value <= lo + 2.0
            near_high = abs(hi) > 1e-6 and value >= hi - 2.0
            if near_low or near_high:
                alarm_axes.add(joint)
                reasons.append(f"{joint} 接近限位（{value:+.1f}°）")

        for link in list(alarm_links):
            if link.startswith("link") and link[4:].isdigit():
                idx = int(link[4:]) - 1
                if 0 <= idx < len(JOINTS):
                    alarm_axes.add(JOINTS[idx])

        self._safety_score = (
            len(new_pairs) + len(new_ground),
            round(max_depth + ground_depth, 4),
        )

        changed = alarm_axes != self.alarm_axes or alarm_links != getattr(self, "_alarm_links", set())
        # 迟滞：连续 2 次检测到才报警，连续 3 次干净才解除，避免边界处红/停反复抖
        hot = bool(alarm_links or alarm_axes)
        self._alarm_hits = min(self._alarm_hits + 1, 8) if hot else max(self._alarm_hits - 1, 0)
        active = self._alarm_hits >= 2
        if not active and self._alarm_hits == 0 and (self.alarm_axes or self._alarm_links):
            changed = True
        if not active:
            alarm_axes = set()
            alarm_links = set()
        self._alarm_links = alarm_links
        self.alarm_axes = alarm_axes
        if changed:
            self.view.set_alarm(alarm_links)
            self._safety_text = "；".join(dict.fromkeys(reasons))[:120]
            # 触发保护的轴：滑块/输入框回到最后一帧
            for joint in alarm_axes:
                self._snap_controls(joint)

    def _advance_target(
        self, proposed: dict[str, float]
    ) -> tuple[dict[str, float], bool]:
        """把目标沿"当前→请求"方向截断到最大安全位置（二分）。"""
        if self._candidate_ok(proposed):
            return proposed, True
        lo, hi = 0.0, 1.0
        best = 0.0
        for _ in range(5):
            mid = (lo + hi) / 2.0
            trial = {
                joint: self.follower_cmd[joint]
                + mid * (proposed[joint] - self.follower_cmd[joint])
                for joint in JOINTS
            }
            if self._candidate_ok(trial):
                best = mid
                lo = mid
            else:
                hi = mid
        target = {
            joint: self.follower_cmd[joint]
            + best * (proposed[joint] - self.follower_cmd[joint])
            for joint in JOINTS
        }
        return target, best >= 0.999
    # ------------------------------------------------------------ 挡墙（碰撞边界）
    def _contacts(self, values: dict[str, float]):
        pose = {joint: math.radians(values[joint]) for joint in JOINTS}
        pose["gripper_joint1"] = 0.02
        pose["gripper_joint2"] = 0.02
        try:
            transforms = self.model.forward_kinematics(pose)
            pairs, _, ground, _ = collision_state(self.model, transforms, self.boxes, 2, ground_z=self.ground_z)
        except Exception:
            return set(), set()
        return {tuple(sorted(pair)) for pair in pairs}, set(ground)

    def _wall_limit(self, joint: str, direction: float):
        """沿 direction 拖这根轴时，碰撞前能到的最远角度（带缓存）。"""
        low, high = FOLLOWER_LIMITS[JOINTS.index(joint)]
        current = self.follower_cmd[joint]
        others = tuple(round(self.follower_cmd[j], 1) for j in JOINTS if j != joint)
        key = (joint, 1 if direction > 0 else -1, round(current / 3.0) * 3.0, others)
        cached = self._wall_cache.get(key)
        if cached is not None:
            return cached

        base_pairs, base_ground = self._contacts(self.follower_cmd)
        far = high if direction > 0 else low

        def is_free(value: float) -> bool:
            trial = dict(self.follower_cmd)
            trial[joint] = value
            pairs, ground = self._contacts(trial)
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

    def _wall_target(self, joint: str, goal: float) -> float:
        """把目标截断到挡墙位置（提前 2° 停住）。"""
        low, high = FOLLOWER_LIMITS[JOINTS.index(joint)]
        goal = max(low, min(high, goal))
        current = self.follower_cmd[joint]
        if abs(goal - current) < 1e-6:
            return goal
        direction = 1.0 if goal > current else -1.0
        wall, limited = self._wall_limit(joint, direction)
        if limited:
            wall -= direction * 2.0
            wall = max(low, min(high, wall))
        return goal if (goal - wall) * direction <= 0 else wall

    def _candidate_ok(self, targets: dict[str, float]) -> bool:
        """候选目标姿态是否不比当前更危险（允许往回退）。"""
        key = (tuple(round(targets[joint], 1) for joint in JOINTS), self._safety_score)
        if self._cand_cache[0] == key:
            return self._cand_cache[1]
        pose = {joint: math.radians(targets[joint]) for joint in JOINTS}
        pose["gripper_joint1"] = 0.02
        pose["gripper_joint2"] = 0.02
        try:
            transforms = self.model.forward_kinematics(pose)
            pairs, depth, ground, ground_depth = collision_state(
                self.model, transforms, self.boxes, skip_distance=2, ground_z=self.ground_z
            )
        except Exception:
            self._cand_cache = (key, True)
            return True
        new_pairs = {tuple(sorted(pair)) for pair in pairs} - self._base_pairs
        new_ground = set(ground) - self._base_ground
        score = (len(new_pairs) + len(new_ground), round(depth + ground_depth, 4))
        ok = score <= self._safety_score
        self._cand_cache = (key, ok)
        return ok
    # ------------------------------------------------------------ 事件（模式 / 连接）
    def _on_source_changed(self) -> None:
        # 先同步给控制线程（哪怕下面因为互锁把下拉框拨回去，也要先让它看到新值）
        self._source_cache = self._source()
        if self._reverting:
            return
        manual = self._source() == "manual"
        if not self._internal_switch and manual != (self._source_prev == "manual"):
            reason = self._switch_guard("滑块手动" if manual else "主臂跟随")
            if reason:
                self._restore_source()
                QMessageBox.warning(self, "不能切换控制源", reason)
                return
        self._source_prev = self._source()
        if not manual:
            self._sync_pose = False
        if manual:
            # 切到手动时，以当前角度为起点，避免一进来就跳
            for joint in JOINTS:
                self.user_target[joint] = self.follower_actual[joint]
                self._syncing = True
                try:
                    self.target_spins[joint].setValue(self.follower_actual[joint])
                    self.sliders[joint].setValue(int(round(self.follower_actual[joint] * 10)))
                finally:
                    self._syncing = False
        # 滑块手动时主臂用不到，直接收起
        self.leader_box.setVisible(not manual)
        self.leader_box.setToolTip(
            "滑块手动模式下不需要主臂；要跟随主臂请把控制源切回「主臂跟随」"
        )
        self._apply_axis_widgets()
        self._refresh_state()

    def _on_mode_changed(self) -> None:
        real = self.mode_combo.currentData() == "real"
        self.btn_connect.setEnabled(True)
        self.port_combo.setEnabled(real and self.reader is None)
        self._refresh_state()

    def _refresh_ports(self, verbose: bool = False) -> list[str]:
        """重新扫描串口。已连上主臂时不动下拉框，避免把用户选中的端口刷掉。"""
        ports = detect_serial_ports()
        if self.reader is not None:
            return ports
        if ports != self._ports_cache:
            self._ports_cache = list(ports)
            current = self.port_combo.currentText()
            self.port_combo.blockSignals(True)
            self.port_combo.clear()
            for device in ports:
                self.port_combo.addItem(device)
            if not ports:
                self.port_combo.addItem("（未发现串口，点右侧「刷新」）")
            elif current in ports:
                self.port_combo.setCurrentText(current)
            self.port_combo.blockSignals(False)
        if verbose:
            if ports:
                self.status_label.setText(f"串口：找到 {len(ports)} 个 → {', '.join(ports)}")
            else:
                self.status_label.setText("串口：一个都没找到\n" + serial_diagnosis())
        return ports

    def _on_connect_clicked(self, silent: bool = False) -> None:
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
            self.mapper.reset()
            self.calibrated = False
            self.leader_error = ""
            self._leader_lost = False
            self.btn_connect.setText("连接主臂")
            self._refresh_state()
            return

        # 点“连接主臂”就默认要连真机，模式自动切过去
        if self.mode_combo.currentData() == "sim":
            self.mode_combo.setCurrentIndex(1)
        # 先看系统里到底有没有串口设备：没有就别去 open 一个不存在的节点
        ports = self._refresh_ports()
        if not ports:
            self.leader_error = serial_diagnosis()
            print(f"主臂连接失败：{self.leader_error}", flush=True)
            self._refresh_state()
            if not silent:
                QMessageBox.warning(self, "没找到主臂的串口", self.leader_error)
            return
        port = self.port_combo.currentText().strip()
        if port not in ports:
            port = ports[0]
        error = ""
        # 端口可能已重新枚举（ttyUSB1 → ttyUSB0），先刷新再试
        if port and not Path(port).exists():
            ports = self._refresh_ports()
            if ports:
                port = ports[0]
        for attempt in range(2):
            try:
                leader = StarArmLeader(port)
            except Exception as exc:
                error = str(exc)
                ports = self._refresh_ports()
                if attempt == 0 and ports and ports[0] != port:
                    port = ports[0]
                    continue
                break
            self.reader = LeaderReader(leader, hz=80.0)
            self.leader_error = ""
            self.btn_connect.setText("断开主臂")
            self.mapper.reset()
            self.calibrated = False
            self._refresh_state()
            return

        self.leader_error = error or "未知错误"
        print(f"主臂连接失败：{self.leader_error}", flush=True)
        if silent:
            self._refresh_state()
            return
        QMessageBox.warning(
            self,
            "主臂连接失败",
            f"无法打开 {port}：\n{self.leader_error}\n\n"
            + (
                self._port_error_hint(error)
                or "请检查：\n"
                "  • UC-01 是否插好、12V 电源是否上电\n"
                "  • 点一下「刷新」，选最新的 /dev/ttyUSB*\n"
                "  • 其它程序是否占用了串口"
            ),
        )
        self._refresh_state()

    @staticmethod
    def _port_error_hint(error: str) -> str:
        low = error.lower()
        if "busy" in low or "errno 16" in low or "cannot lock" in low:
            return (
                "串口被别的程序占着（Errno 16 设备忙）：\n"
                "  • 关掉单独那个 Star Arm 窗口（它连上后会一直握着串口）\n"
                "  • 本页面里只有一块能握串口：上排 Star Arm 块和这里的「连接主臂」\n"
                "    是同一个口，点其中一处会先把另一处断开\n"
                "  • 查谁占着：fuser -v /dev/ttyUSB0"
            )
        if "permission" in low or "errno 13" in low:
            return (
                "没有串口权限（Errno 13）：\n"
                "  • sudo usermod -aG dialout $USER 后重新登录\n"
                "  • 确认 /etc/udev/rules.d/99-stararm-serial.rules 里 ttyUSB* 是 0666"
            )
        return ""

    def _pill_text(self) -> str:
        if self._follower_is_sim():
            return "仿真中" if (self.sim_follower and self.sim_enabled) else "仿真模式"
        if self.follower.connected:
            return "已使能" if self.follower.enabled else "已连接"
        return "未连接"

    def _update_pill(self) -> None:
        text = self._pill_text()
        self.pill.setText(text)
        state = "ok" if text in ("仿真中", "已使能") else ("idle" if text == "仿真模式" else "off")
        self.pill.setProperty("state", state)
        self.pill.style().unpolish(self.pill)
        self.pill.style().polish(self.pill)

        self.btn_sim.blockSignals(True)
        if self._follower_is_sim():
            running = self.sim_follower and self.sim_enabled
            self.btn_sim.setChecked(running)
            self.btn_sim.setText("停止仿真" if running else "仿真运行")
        else:
            enabled = self.follower.connected and self.follower.enabled
            self.btn_sim.setChecked(enabled)
            if enabled:
                self.btn_sim.setText("下使能")
            elif self.follower.connected:
                self.btn_sim.setText("上使能")
            else:
                self.btn_sim.setText("上使能（先连接）")
        self.btn_sim.blockSignals(False)

    def _restore_follower_mode(self) -> None:
        index = self.follower_mode.findData(self._follower_mode_prev)
        if index < 0:
            return
        # 只是把下拉框拨回去：不许触发切换流程（否则会顺手 close 从臂/清仿真状态）
        self._reverting = True
        try:
            self.follower_mode.setCurrentIndex(index)
        finally:
            self._reverting = False

    def _on_follower_mode_changed(self) -> None:
        if self._reverting:
            return
        if not self._internal_switch:
            wanted = self.follower_mode.currentData()
            if wanted != self._follower_mode_prev:
                reason = self._switch_guard("仿真模式" if wanted == "sim" else "真机模式")
                if reason:
                    self._restore_follower_mode()
                    QMessageBox.warning(self, "不能切换从臂模式", reason)
                    return
        self._follower_mode_prev = self.follower_mode.currentData()
        if self.follower.connected:
            self.follower.close()
        self._sync_pose = False
        self.sim_follower = False
        self.sim_enabled = False
        self.calibrated = False
        self.follower_error = ''
        self.btn_follower.setText("连接从臂")
        self.btn_enable.setChecked(False)
        self._update_pill()
        self._refresh_state()

    def _on_follower_connect(self) -> None:
        if self.follower.connected:
            self.follower.close()
            self.btn_follower.setText("连接从臂")
            self.btn_enable.setChecked(False)
            self.follower_error = ''
            self._update_pill()
            self._refresh_state()
            return
        try:
            self.follower.connect(self.can_combo.currentText())
        except Exception as exc:
            self._fail_follower(exc)
            self._update_pill()
            return
        self.follower_error = ''
        self.btn_follower.setText("断开从臂")
        self.calibrated = False
        self._update_pill()
        self._refresh_state()

    def _fail_follower(self, exc: Exception) -> None:
        message = str(exc)
        self.follower_error = message
        print(f"从臂连接失败：{message}", flush=True)
        QMessageBox.warning(self, "从臂连接失败", message)

    def _on_sim_run_toggled(self, checked: bool) -> None:
        """大按钮：仿真模式=仿真运行；真机模式=连接/上使能/下使能。"""
        self.calibrated = False
        if self._follower_is_sim():
            if checked:
                self.sim_follower = True
                self.sim_enabled = True
                if not self.leader_ready():
                    # 主臂不可用才自动切滑块手动；能拿到角度就保持跟随
                    self._set_source(1)
                for joint in JOINTS:
                    self.user_target[joint] = self.follower_actual[joint]
            else:
                self.sim_enabled = False
            self._update_pill()
            self._refresh_state()
            return

        if checked:
            if not self.follower.connected:
                # 连接只能由用户自己点「接口」里的「连接」，这里不代劳
                self.btn_sim.blockSignals(True)
                self.btn_sim.setChecked(False)
                self.btn_sim.blockSignals(False)
                QMessageBox.warning(
                    self,
                    "从臂未连接",
                    "先在「接口」里点 reBot「连接」（can0），再上使能。\n"
                    "程序不会替你连接设备，也不会替你上使能。",
                )
                self._update_pill()
                self._refresh_state()
                return
            reason = self.enable_follower_now()
            if reason:
                print(f"使能失败：{reason}", flush=True)
            else:
                if not self.leader_ready():
                    self._set_source(1)
                self._begin_sync_to_pose()
        else:
            self._sync_pose = False
            try:
                self.follower.disable()
            except Exception as exc:
                self.follower_error = str(exc)
        self._update_pill()
        self._refresh_state()

    def enable_follower_now(self) -> str:
        """上使能，并且**原地保持**：目标先钉在当前实际角，不会一使能就往老目标窜。

        返回空串 = 成功；否则是给用户看的原因。
        这里只负责使能，不连接、不接合映射 —— 接合由调用方决定。
        """
        if self._follower_is_sim():
            self.sim_follower = True
            self.sim_enabled = True
            self._update_pill()
            self._refresh_state()
            return ""
        if not self.follower.connected:
            return "reBot 的 CAN 还没连接"
        try:
            self.follower.enable()
        except Exception as exc:
            self.follower_error = str(exc)
            return f"从臂上使能失败：{exc}"
        pos = self.follower.positions_deg()
        if pos:
            self.follower_cmd = {j: pos[i] for i, j in enumerate(JOINTS)}
            self.follower_target = dict(self.follower_cmd)
            self.user_target = dict(self.follower_cmd)
        self._seed_gripper_from_actual()
        self._update_pill()
        self._refresh_state()
        print("[follower] 已上使能（目标=当前实际角，原地保持）", flush=True)
        return ""

    def _on_enable_clicked(self, checked: bool) -> None:
        self.calibrated = False
        if self._follower_is_sim():
            self.sim_enabled = checked and self.sim_follower
            self.btn_enable.setText("下使能" if self.sim_enabled else "使能")
            self._refresh_state()
            return
        try:
            if checked:
                self.follower.enable()
                pos = self.follower.positions_deg()
                if pos:
                    self.follower_cmd = {j: pos[i] for i, j in enumerate(JOINTS)}
                    self.follower_target = dict(self.follower_cmd)
                self.btn_enable.setText("下使能")
                self._begin_sync_to_pose()
            else:
                self._sync_pose = False
                self.follower.disable()
                self.btn_enable.setText("使能")
        except Exception as exc:
            self.btn_enable.setChecked(False)
            self.follower_error = str(exc)
            print(f"使能失败：{exc}", flush=True)
        self._refresh_state()

    def _seed_gripper_from_actual(self) -> None:
        """使能后把夹爪的「用户目标」对齐当前实际开口，和六轴一个规矩：
        不许一使能就自己往某个方向收/张。"""
        if not (self.follower.connected and self.follower.gripper_responding):
            return
        mm = self.follower.grip_mm()
        if mm is None:
            return
        mm = max(0.0, min(self.gripper_max_mm, mm))
        self.gripper_cmd = mm
        self.gripper_target = mm
        self.gripper_user_target = mm
        self._syncing = True
        try:
            self.gripper_spin.setValue(mm)
            self.gripper_slider.setValue(int(round(mm * 10)))
        finally:
            self._syncing = False

    def _begin_sync_to_pose(self) -> None:
        """使能完成：从现在起以固定 30°/s 从实际姿态走向 3D 里摆好的姿态。

        只有「滑块手动」才有意义——主臂跟随下目标是主臂，不在这里限速。
        """
        self._seed_gripper_from_actual()
        if self._source() != "manual":
            self._sync_pose = False
            return
        pending = max(
            (abs(self.user_target[j] - self.follower_cmd[j]) for j in JOINTS if j in self.axis_enabled),
            default=0.0,
        )
        grip_pending = (
            abs(self.gripper_user_target - self.gripper_cmd)
            if self.gripper_enable.isChecked()
            else 0.0
        )
        if pending < SYNC_TOL_DEG and grip_pending < SYNC_TOL_MM:
            self._sync_pose = False
            return
        self._sync_pose = True
        self._sync_started = time.perf_counter()
        print(f"[sync] 开始同步到 3D 姿态：最大偏差 {pending:.1f}°，固定 {SYNC_SPEED_DPS:.0f}°/s", flush=True)
    def _on_speed_changed(self, joint: str, value: int) -> None:
        self.speeds[joint] = float(value)

    # ---- 夹爪 ----
    def _on_gripper_enabled(self, checked: bool) -> None:
        if not checked:
            self.gripper_target = self.gripper_cmd
        # 和六轴一样统一走 _apply_axis_widgets，禁用时整行变灰
        self._apply_axis_widgets()

    def _on_gripper_spin(self, value: float) -> None:
        if self._syncing or self._source() != "manual":
            return
        value = max(0.0, min(self.gripper_max_mm, value))
        self.gripper_user_target = value
        self.gripper_target = value
        self._manual_gripper = True
        self._syncing = True
        try:
            self.gripper_slider.setValue(int(round(value * 10)))
        finally:
            self._syncing = False

    def _on_gripper_slider(self, value: int) -> None:
        if self._syncing or self._source() != "manual":
            return
        mm = max(0.0, min(self.gripper_max_mm, value / 10.0))
        self.gripper_user_target = mm
        self.gripper_target = mm
        self._manual_gripper = True
        self._syncing = True
        try:
            self.gripper_spin.setValue(mm)
        finally:
            self._syncing = False

    def _on_gripper_speed(self, value: int) -> None:
        self.gripper_speed = float(value)

    def _on_gripper_sign(self, checked: bool) -> None:
        """夹爪方向取反：改内存里的配置并写回 config/gripper.json。"""
        cfg = self.follower.gripper_cfg
        cfg["sign"] = -1.0 if checked else 1.0
        try:
            path = SIGNS_FILE.parent / "gripper.json"
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception as exc:
            print(f"夹爪方向写入失败：{exc}", flush=True)

    def _on_sign_toggled(self, joint: str, checked: bool) -> None:
        self.mapper.set_sign(joint, -1.0 if checked else 1.0)
        self.mapper.save_signs(SIGNS_FILE)
        if self.mapper.engaged:
            self.mapper.engage(self._leader_angles(), self.follower_target)

    def _show_value(self, joint: str, value: float) -> None:
        """只更新界面显示，不改目标。"""
        self._syncing = True
        try:
            self.target_spins[joint].setValue(value)
            self.sliders[joint].setValue(int(round(value * 10)))
        finally:
            self._syncing = False
    def _snap_controls(self, joint: str) -> None:
        """把该轴的滑块/输入框拉回到最后一帧的指令角。"""
        self.user_target[joint] = self.follower_cmd[joint]
        self.follower_target[joint] = self.follower_cmd[joint]
        self._syncing = True
        try:
            self.target_spins[joint].setValue(self.follower_cmd[joint])
            self.sliders[joint].setValue(int(round(self.follower_cmd[joint] * 10)))
        finally:
            self._syncing = False

    def _freeze_slider(self, joint: str, value: float) -> None:
        """到墙后把滑块停在边界并短暂冻结，避免继续拖动来回抽。"""
        slider = self.sliders[joint]
        self._syncing = True
        try:
            slider.setValue(int(round(value * 10)))
        finally:
            self._syncing = False
        slider.setEnabled(False)
        QTimer.singleShot(550, lambda: slider.setEnabled(True))

    def _on_target_spin(self, joint: str, value: float) -> None:
        if self._syncing or self._source() != "manual":
            return
        self._sync_pose = False          # 人工又给了新目标：同步模式让位
        target = self._wall_target(joint, value)
        self.user_target[joint] = target
        self._manual[joint] = True
        if abs(target - value) > 1e-6:
            self._safety_text = f"{joint} 已到碰撞边界，提前 2° 停住"
        self._syncing = True
        try:
            self.target_spins[joint].setValue(target)
            self.sliders[joint].setValue(int(round(target * 10)))
        finally:
            self._syncing = False

    def _on_slider(self, joint: str, value: int) -> None:
        if self._syncing or self._source() != "manual":
            return
        self._sync_pose = False          # 人工又给了新目标：同步模式让位
        raw = value / 10.0
        target = self._wall_target(joint, raw)
        self.user_target[joint] = target
        self._manual[joint] = True
        self._syncing = True
        try:
            self.target_spins[joint].setValue(target)
        finally:
            self._syncing = False
        if abs(target - raw) > 1e-6:
            self._safety_text = f"{joint} 已到碰撞边界，提前 2° 停住"
            self._freeze_slider(joint, target)

    # ------------------------------------------------ 定义 / 回归初始位置
    def _pose_text(self, angles: dict[str, float]) -> str:
        return "  ".join(
            f"{SHORT.get(joint, joint)}:{float(angles.get(joint, 0.0)):+.1f}"
            for joint in LEADER_ZERO_ORDER
        )

    def _follower_pose_text(self, pose: dict[str, float]) -> str:
        axes = "  ".join(
            f"{SHORT.get(joint, joint)}:{float(pose.get(joint, 0.0)):+.1f}" for joint in JOINTS
        )
        return f"{axes}  夹爪:{float(pose.get('gripper', 0.0)):.1f}mm"

    def start_calibration(self, captured: dict[str, float], auto: bool = False) -> str:
        """定义初始位置：captured = 点按钮那一刻的主臂读数，从臂摆成同样的姿态。"""
        if self.cal.active:
            return f"{self.cal.label}正在进行中"
        if not self.leader_ready():
            return "请先连接主臂（Star Arm）"
        after = self._leader_raw_angles()
        if not auto:
            drift = {
                joint: float(after.get(joint, 0.0)) - float(captured.get(joint, 0.0))
                for joint in LEADER_ZERO_ORDER
            }
            moved = [joint for joint, value in drift.items() if abs(value) > MOVE_DRIFT_TOL]
            if moved:
                return (
                    "主臂在你确认的时候自己动了（"
                    + "、".join(f"{SHORT.get(j, j)} {drift[j]:+.1f}°" for j in moved)
                    + f"，超过 {MOVE_DRIFT_TOL:.0f}°）：扶稳它再点一次「设置初始位置」"
                )
        else:
            captured = after if after else captured
        pose = self.initial_follower_pose(captured)
        reason = self.cal.start(pose, pose.get("gripper", 0.0))
        if reason:
            return reason
        # 先让流程真正跑起来（连不上从臂之类会直接返回错误），再落盘：
        # 否则一次根本没开始的流程也会把旧的初始位置覆盖掉
        self._save_leader_zero(captured, pose)
        self.calibrated = False
        return ""

    def _on_calibrate_clicked(self) -> None:
        if self.cal.active:
            self.cal.abort("用户取消")
            self.status_label.setText(f"{self.cal.label}已中止")
            return
        reason = self._switch_guard("设置初始位置")
        if reason:
            QMessageBox.warning(self, "不能设置初始位置", reason)
            return
        if not self.leader_ready():
            QMessageBox.warning(self, "主臂未连接", "请先「连接主臂」，再点上面的「设置初始位置」。")
            return
        if not self._leader_fresh():
            QMessageBox.warning(
                self, "主臂没有数据",
                "主臂串口没有数据或数据已过期。\n"
                "先确认 UC-01 插好、「连接主臂」显示在线，再点上面的「设置初始位置」。",
            )
            return
        raw = self._leader_raw_angles()
        missing = [joint for joint in LEADER_ZERO_ORDER if joint not in raw]
        if missing:
            QMessageBox.warning(
                self, "主臂读数不全",
                "缺：" + "、".join(SHORT.get(j, j) for j in missing),
            )
            return
        near = [joint for joint in LEADER_ZERO_ORDER if abs(abs(float(raw[joint])) - 180.0) < 0.6]
        pose = self.initial_follower_pose(raw)
        hint = (
            "设置初始位置 = 把主臂【现在】的姿态记成两台的初始位置：\n"
            f"  主臂：{self._pose_text(raw)}\n"
            f"  从臂：{self._follower_pose_text(pose)}（同一姿态，按 URDF 限位夹紧）\n\n"
            "确认后会发生这些事：\n"
            "  1. 上面两组角度写进共用的 initial_pose.json（单臂控制页也会同步）\n"
            f"  2. 从臂上使能，逐轴摆成上面的姿态：速度固定 {CAL_SPEED:.0f}°/s，一次只动一根\n"
            f"  3. 被挡住的轴先跳过，整轮走完再重试，最多 {PASSES} 轮\n"
            f"  4. 还有轴偏差超过 {FAIL_TOL:.0f}° → 判失败，"
            "从臂原地保持（不下使能，不会掉）\n"
            "  5. 都到位就接合映射，之后手掰主臂，从臂 1:1 跟\n\n"
            + (
                f"⚠ {'、'.join(SHORT.get(j, j) for j in near)} 的角度挨着 ±180° 折返点，"
                "建议往回摆 2~5° 再采。\n\n"
                if near else ""
            )
            + "确认期间请扶稳主臂（它一动，记下的初始位置就跟着偏）。开始吗？"
        )
        if QMessageBox.question(
            self, "设置初始位置", hint
        ) != QMessageBox.StandardButton.Yes:
            return
        reason = self.start_calibration(raw)
        if reason:
            QMessageBox.warning(self, "无法设置初始位置", reason)
            return
        self.status_label.setText(
            f"开始设置初始位置：从臂正在逐轴摆成初始姿态（{CAL_SPEED:.0f}°/s），主臂别动"
        )

    def _on_home_clicked(self) -> None:
        """恢复初始位置：两台都回到「设置初始位置」记下的姿态。"""
        if self.cal.active:
            self.cal.abort("用户取消")
            self.status_label.setText(f"{self.cal.label}已中止")
            return
        reason = self._switch_guard("恢复初始位置")
        if reason:
            QMessageBox.warning(self, "不能恢复初始位置", reason)
            return
        if self.reader is None:
            QMessageBox.warning(
                self, "主臂未连接", "恢复初始位置要动主臂，请先「连接主臂」。"
            )
            return
        if not self._leader_fresh():
            QMessageBox.warning(
                self, "主臂没有数据",
                "主臂串口没有数据或数据已过期，先确认连线再点上面的「恢复初始位置」。",
            )
            return
        if not self._initial_defined:
            QMessageBox.warning(
                self, "还没设置初始位置",
                "共用的 initial_pose.json 里还没有初始位置。\n"
                "先把主臂摆到想要的位置，点上面的「设置初始位置」，之后才能「恢复初始位置」。",
            )
            return
        leader_text = self._pose_text({j: self.leader_zero(j) for j in LEADER_ZERO_ORDER})
        follower_text = self._follower_pose_text(self._follower_zero)
        hint = (
            "恢复初始位置 = 两台都回到「设置初始位置」记下的姿态：\n"
            f"  主臂：{leader_text}\n"
            f"  从臂：{follower_text}\n\n"
            f"  1. 给从臂上使能，逐轴摆回初始姿态（{CAL_SPEED:.0f}°/s）\n"
            "  2. 从臂到位后，主臂自己逐轴走回主臂初始位置（它会自己动，请松手）\n"
            "  3. 主臂松手落稳后，再按当前姿态接合映射\n\n"
            f"碰到障碍同样跳过并重试，最多 {PASSES} 轮；过不去就报失败，"
            "从臂原地保持（不下使能）。\n\n"
            "现在开始吗？"
        )
        if QMessageBox.question(
            self, "恢复初始位置", hint
        ) != QMessageBox.StandardButton.Yes:
            return
        reason = self.cal.start_home()
        if reason:
            QMessageBox.warning(self, "无法恢复初始位置", reason)
            return
        self.calibrated = False
        self.status_label.setText(
            f"恢复初始位置开始：从臂逐轴摆回初始姿态（{CAL_SPEED:.0f}°/s）"
        )

    # ------------------------------------------------------------ 循环
    def _leader_angles(self) -> dict[str, float]:
        if self.reader is not None:
            return dict(self.reader.angles)
        provided = self._provided_angles()
        if provided:
            return provided
        return dict(self.sim.angles)

    def _provided_angles(self) -> dict[str, float] | None:
        """串口握在 Star Arm 面板手里时，由 unified 注入的角度来源（读缓存，不占串口）。"""
        provider = self.leader_provider
        if provider is None:
            return None
        try:
            values = provider()
        except Exception:
            return None
        return dict(values) if values else None

    def leader_ready(self) -> bool:
        """主臂读数可用吗：本窗口连着 reader，或者能从 Star Arm 面板拿到。"""
        if self.reader is not None:
            return bool(getattr(self.reader, "ok", False))
        return bool(self._provided_angles())

    # ------------------------------------------- 初始位置（主臂 + 从臂）/ 电流 / 掉线
    def _load_leader_zero(self) -> dict[str, float]:
        """读「初始位置」里的主臂部分：点「定义初始位置」那一刻的七轴角。"""
        zero = {joint: 0.0 for joint in JOINTS + ["joint7_left"]}
        try:
            data = json.loads(self.leader_zero_file.read_text(encoding="utf-8"))
            angles = data.get("angles", data)
            for joint in zero:
                if joint in angles:
                    zero[joint] = float(angles[joint])
        except (OSError, ValueError, TypeError):
            pass
        return zero

    def _load_follower_zero(self, angles: dict[str, float] | None = None) -> dict[str, float]:  # noqa: ARG002
        """读「初始位置」里的从臂部分。

        新的共用文件里两段都有；只有主臂那一段（在单臂控制页设置的）时，按同一套
        映射（方向 + 限位 + 夹爪行程）把主臂姿态换算成从臂姿态 —— 两边始终是「同一个姿势」。
        文件都没有 = 还没定义过初始位置，从臂全 0 且 `_initial_defined=False`，
        绝不拿一个旧的姿态去驱动 48V 的臂。
        """
        pose = {joint: 0.0 for joint in JOINTS}
        pose["gripper"] = 0.0
        document = pose_book.load(self.leader_zero_file)
        block = document.get("follower") or {}
        if block:
            self._initial_defined = True
            for joint in pose:
                if joint in block:
                    pose[joint] = float(block[joint])
            return pose
        reference = document.get("angles")
        if reference:
            self._initial_defined = True
            return self.initial_follower_pose(reference)
        self._initial_defined = False
        return pose

    def initial_follower_pose(self, leader_angles: dict[str, float]) -> dict[str, float]:
        """主臂此刻的姿态 → 从臂的「初始位置」：同一个关节角（按 SIGN 对齐方向、按限位夹紧）。

        这就是「把现在主臂的状态发给从臂，让从臂摆成一样的姿态」。

        ⚠ 和 `Mapper` 的绝对映射**必须用同一个公式和同一份限位**，否则「对齐到 179.9」
        与「映射到 177.9」会差 2°：钳位统一走 `safe_range()`（物理极限向内收 2°），
        偏移统一走 `mapper.offset`。
        """
        pose: dict[str, float] = {}
        for index, joint in enumerate(JOINTS):
            sign = float(self.mapper.sign.get(joint, 1.0))
            offset = float(self.mapper.offset.get(joint, 0.0))
            lo, hi = safe_range(joint)
            raw_leader = float(leader_angles.get(joint, 0.0))
            unwrapped = fit_into(raw_leader, *LEADER_RANGE[joint])
            value = sign * unwrapped + offset
            pose[joint] = round(max(lo, min(hi, value)), 2)
        grip = self.mapper._gripper_from_leader(float(leader_angles.get("joint7_left", 0.0)))
        pose["gripper"] = round(min(self.gripper_max_mm, max(0.0, grip * 1000.0)), 1)
        return pose

    def _save_leader_zero(self, angles: dict[str, float],
                          follower: dict[str, float] | None = None) -> None:
        if follower is None:
            follower = self._follower_zero or {}
        try:
            pose_book.save(
                self.leader_zero_file,
                angles,
                follower,
                note="初始位置：angles=Star Arm 七轴（舵机出厂刻度 ±180°）；"
                     "follower=reBot 同一姿态（度，gripper 是 mm）。"
                     "单臂控制页与主从跟随页共用这一份文件。",
            )
        except OSError as exc:
            print(f"[leader] 初始位置保存失败：{exc}", flush=True)
            return
        self._leader_zero = {joint: float(value) for joint, value in angles.items()}
        self._follower_zero = {joint: float(value) for joint, value in follower.items()}
        self._initial_defined = True
        print(
            f"[leader] 初始位置已保存到 {self.leader_zero_file}\n"
            f"        主臂：{self._pose_text(self._leader_zero)}\n"
            f"        从臂：{self._follower_pose_text(self._follower_zero)}",
            flush=True,
        )
        if self.on_pose_saved is not None:
            try:
                self.on_pose_saved()
            except Exception:
                pass

    def save_shared_pose(self, angles: dict[str, float],
                         follower: dict[str, float] | None = None) -> None:
        """把「单臂控制」页设置的那组出厂刻度写进共用文件。

        只给主臂角度时，reBot 的姿态按同一套映射（方向 + 限位 + 夹爪行程）现算，
        保证两个页面看到的是「同一个姿势」。
        """
        pose = dict(follower) if follower else self.initial_follower_pose(angles)
        self._save_leader_zero(angles, pose)

    def reload_pose(self) -> None:
        """共用文件被另一边改了：重新读一遍，别拿着旧姿态去动 48V 的臂。"""
        self._leader_zero = self._load_leader_zero()
        self._follower_zero = self._load_follower_zero(self._leader_zero)

    def leader_zero(self, joint: str) -> float:
        """主臂这根轴「初始位置」在舵机空间的角度（度）。"""
        return float(self._leader_zero.get(joint, 0.0))

    def follower_zero(self, joint: str) -> float:
        """从臂这根轴「初始位置」（度；夹爪是 mm）。"""
        return float(self._follower_zero.get(joint, 0.0))

    def _leader_raw_angles(self) -> dict[str, float]:
        """主臂舵机空间角度（±180）：下发目标、回零、比较都得用这个。"""
        if self.reader is not None:
            return dict(getattr(self.reader, "raw", {}) or {})
        provided = self._provided_angles()
        if provided:
            return provided
        return dict(self.sim.angles)

    def _leader_monitor(self) -> dict[str, dict[str, float]]:
        """最近一帧主臂监控（角度/电流/温度/电压/状态），超过 0.5s 就当没有。"""
        if self.reader is None:
            return {}
        monitor = getattr(self.reader, "monitor", None) or {}
        stamp = getattr(self.reader, "monitor_stamp", 0.0)
        if not monitor or time.perf_counter() - stamp > 0.5:
            return {}
        return monitor

    def _leader_current(self, joint: str) -> float:
        info = self._leader_monitor().get(joint)
        return 0.0 if info is None else float(info.get("current", 0.0))

    def _leader_fresh(self) -> bool:
        if self.reader is None:
            return bool(self._provided_angles())
        if not self.reader.stamp:
            return False
        return (time.perf_counter() - self.reader.stamp) < LEADER_TIMEOUT_S

    def _apply_targets(self) -> str:
        """把 follower_cmd / gripper_cmd 交给发送线程；返回错误文本（空 = 成功）。

        纯数据操作，不碰界面 —— 控制线程就是这么用的。
        """
        if not (self.follower.connected and self.follower.enabled):
            return ""
        try:
            # 夹爪当第 7 个值一起发：和六轴走同一个数组、同一条 200Hz 循环
            grip_deg = self.follower.mm_to_gripper_deg(self.gripper_cmd)
            self.follower.set_targets_deg(
                [self.follower_cmd[j] for j in JOINTS] + [grip_deg]
            )
        except Exception as exc:
            return str(exc)
        return ""

    def _send_follower(self) -> None:
        message = self._apply_targets()
        if message:
            self.status_label.setText(f"下发失败：{message}")

    def _drain_control_log(self) -> None:
        """控制线程攒的日志在这里落地（它自己不做 IO）。"""
        control = self.control
        if control is None:
            return
        for line in control.drain():
            print(line, flush=True)

    def _on_tick(self) -> None:
        start = time.perf_counter()
        now = start
        dt = max(now - self._last_tick, 1e-3)
        self._last_tick = now
        # 控制线程（TeleopLoop）用的开关全部快照成纯 Python 值，它读不到控件
        self._source_cache = self._source()
        self._drain_control_log()

        leader = self._leader_angles()
        # 主臂夹爪那一轴不在线时（比如舵机拆下来检修）就暂停夹爪映射：
        # 目标保持不变 = 从臂夹爪原地保持，六轴照常跟。
        self._gripper_enabled = (
            self.gripper_enable.isChecked() and "joint7_left" in leader
        )
        if self._gtest:
            # 诊断用：主臂夹爪替换成 1Hz 正弦扫掠，用来单独观察软件链路是否平滑
            leader["joint7_left"] = 45.0 + 45.0 * math.sin(2.0 * math.pi * (now % 1.0))
            self._gripper_enabled = self.gripper_enable.isChecked()

        gui_drives = self._gui_drives_control()
        if self.cal.active:
            # 定义/回归初始位置期间由状态机接管目标和主臂动作
            self.cal.tick(dt)
        elif gui_drives:
            proposed = dict(self.user_target)
            if not self._candidate_ok(proposed):
                # 兜底：目标姿态会碰撞/触地时冻结在最后一帧
                proposed = dict(self.follower_cmd)
                for joint in JOINTS:
                    self.user_target[joint] = self.follower_cmd[joint]
                    self._show_value(joint, self.follower_cmd[joint])
                self._safety_text = "已停在最后一帧，该方向会碰撞或触地"
            for joint in JOINTS:
                if joint in self.axis_enabled:
                    self.follower_target[joint] = proposed[joint]
                else:
                    # 被禁用的轴冻结在当前指令角
                    self.follower_target[joint] = self.follower_cmd[joint]
            # 夹爪：手动模式取滑块/输入框
            if self.gripper_enable.isChecked():
                self.gripper_target = self.gripper_user_target
            else:
                self.gripper_target = self.gripper_cmd
        else:
            # 主臂跟随：映射 + 下发都归 TeleopLoop（独立线程），这里只剩提示。
            # 「主臂掉线就冻结、恢复后按当前姿态重新接合」也在那边做——那套逻辑跟着
            # 数据源走，不能因为界面卡一下就断掉判定。
            if not self.calibrated:
                self._safety_text = (
                    "还没有接合：把控制对象切到「主臂跟随」会自动以当前姿态接合"
                    "（也可以先「设置初始位置」）"
                )

        if self._rt_sync_hook is not None:
            self._rt_sync_hook(gui_drives)

        if gui_drives:
            # 滑块手动 / 定义初始位置：GUI 线程自己按 °/s 限速、自己下发。
            # （主臂跟随不做二次限速，手掰多快跟多快，台阶交给发送线程的插值填平）
            # 刚使能：不管界面设了多少，一律 30°/s 走到 3D 姿态，到位后自动解除
            sync = (
                self._sync_pose
                and self._active()
                and self._source() == "manual"
                and not self.cal.active
            )
            if sync:
                remaining = max(
                    (
                        abs(self.user_target[j] - self.follower_cmd[j])
                        for j in JOINTS
                        if j in self.axis_enabled
                    ),
                    default=0.0,
                )
                grip_remaining = (
                    abs(self.gripper_user_target - self.gripper_cmd)
                    if self.gripper_enable.isChecked()
                    else 0.0
                )
                if remaining < SYNC_TOL_DEG and grip_remaining < SYNC_TOL_MM:
                    sync = False
                    self._sync_pose = False
                    print("[sync] 已到达 3D 姿态，恢复各轴各自的 °/s", flush=True)
            if self.cal.active or (self._active() and self._source() == "manual"):
                for joint in JOINTS:
                    # 拖动滑块时放宽到 400°/s，做到跟手；松手后按设定速度
                    # 严格按界面设定的 °/s 走，3D 也按这个速度动
                    step = (SYNC_SPEED_DPS if sync else self.speeds[joint]) * dt
                    delta = self.follower_target[joint] - self.follower_cmd[joint]
                    self.follower_cmd[joint] += max(-step, min(step, delta))
            else:
                self.follower_cmd = dict(self.follower_target)

            self._send_follower()

        actual = self.follower.positions_deg() if self.follower.connected else None
        if actual:
            for i, joint in enumerate(JOINTS):
                self.follower_actual[joint] = actual[i]
        elif self._active():
            # 没有有效反馈时，3D 用“指令角”，保证拖动滑块时模型跟着动
            self.follower_actual = dict(self.follower_cmd)
        else:
            self.follower_actual = dict(self.follower_target)

        # 夹爪：滑块手动 / 定义初始位置 才按 mm/s 平滑；主臂跟随直接跟手（和六轴同一套规则，
        # 那边由控制线程写 gripper_cmd）
        if gui_drives:
            gstep = (SYNC_GRIPPER_MMPS if sync else self.gripper_speed) * dt
            gdelta = self.gripper_target - self.gripper_cmd
            self.gripper_cmd += max(-gstep, min(gstep, gdelta))

        if self._glog is not None and now - self._glog_t >= 0.02:
            self._glog_t = now
            self._glog.write(
                f"{now:.3f},{leader.get('joint7_left', 0.0):.2f},"
                f"{self.gripper_target:.2f},{self.gripper_cmd:.2f}\n"
            )
            self._glog.flush()

        angles = {joint: math.radians(self.follower_actual[joint]) for joint in JOINTS}
        # 夹爪：真机有反馈就画真机的开口（和六轴一个规矩），否则画指令值
        grip_mm = None
        if self.follower.connected and self.follower.gripper_responding:
            grip_mm = self.follower.grip_mm()
        if grip_mm is None:
            grip_mm = self.gripper_cmd
        self.gripper_actual = grip_mm
        grip_m = max(0.0, grip_mm / 1000.0)
        # 两指的 URDF 行程不同（50 / 71.5mm），各按自己的上限钳制
        angles["gripper_joint1"] = min(grip_m, self.gripper_left_max)
        angles["gripper_joint2"] = min(grip_m, self.gripper_right_max)
        transforms = self.model.forward_kinematics(angles)
        self.view.update_pose(transforms)
        # 安全检测 30Hz 足够，省 CPU 让拖动更顺
        self._safety_divider = (self._safety_divider + 1) % 3
        if self._safety_divider == 0:
            self._check_safety(transforms)

        # 显示：正在拖的轴 / 还在路上的轴不抢（Star Arm 做法）；20Hz 刷新，避免整窗重绘抖动
        self._display_divider = (self._display_divider + 1) % 3
        if self._display_divider != 0:
            for joint in JOINTS:
                cmd = self.follower_cmd[joint]
                if abs(self.user_target[joint] - cmd) < 0.05:
                    self._manual[joint] = False
        else:
            for joint in JOINTS:
                cmd = self.follower_cmd[joint]
                if abs(self.user_target[joint] - cmd) < 0.05:
                    self._manual[joint] = False
                if self.sliders[joint].isSliderDown() or self._manual[joint]:
                    continue
                self._syncing = True
                try:
                    spin = self.target_spins[joint]
                    if not spin.hasFocus() and abs(spin.value() - cmd) > 0.05:
                        spin.setValue(cmd)
                    slider = self.sliders[joint]
                    target = int(round(cmd * 10))
                    if slider.value() != target:
                        slider.setValue(target)
                finally:
                    self._syncing = False

        # 夹爪显示：和六轴同一套规则（正在拖 / 还在路上不抢）
        if abs(self.gripper_user_target - self.gripper_cmd) < 0.05:
            self._manual_gripper = False
        if not self.gripper_slider.isSliderDown() and not self._manual_gripper:
            self._syncing = True
            try:
                if not self.gripper_spin.hasFocus() and abs(self.gripper_spin.value() - self.gripper_cmd) > 0.05:
                    self.gripper_spin.setValue(self.gripper_cmd)
                gtarget = int(round(self.gripper_cmd * 10))
                if self.gripper_slider.value() != gtarget:
                    self.gripper_slider.setValue(gtarget)
            finally:
                self._syncing = False

        text = "主臂：" + "  ".join(f"{j[-1]}:{leader.get(j, 0.0):+.1f}" for j in JOINTS)
        text += f"  夹爪:{leader.get('joint7_left', 0.0):+.1f}°"
        if text != self._leader_text_cache:
            self._leader_text_cache = text
            self.leader_text.setText(text)

        torques = self.follower.torques() if self.follower.connected else None
        if torques:
            seq = getattr(self.follower, "feedback_seq", None)
            if seq is None or seq != self._last_torque_seq:
                if seq is not None:
                    self._last_torque_seq = seq
                sample = {joint: torques[i] for i, joint in enumerate(JOINTS)}
                # 第 7 通道：夹爪电机力矩（和六轴一起画，标签叫「夹爪」）
                if len(torques) > len(JOINTS) and self.follower.gripper_responding:
                    sample["gripper"] = torques[len(JOINTS)]
                self.torque_plot.add_sample(sample)
            self._guard_gripper_torque(torques[len(JOINTS)] if len(torques) > len(JOINTS) else None, dt)

        # 存图那一路的采样在从臂线程里（20Hz），这里只管开段/收段
        self._track_torque_session(now)

        # 主臂电流：约 20Hz 喂给 Star Arm 那块「电流监控」图。
        # 主臂自己动的时候（回归初始位置）必须看得见电流，否则顶到东西也没人知道。
        self._leader_mon_divider = (self._leader_mon_divider + 1) % 3
        if self._leader_mon_divider == 0 and self.on_leader_monitor is not None:
            monitor = self._leader_monitor()
            if monitor:
                self.on_leader_monitor(
                    {joint: float(info.get("current", 0.0)) for joint, info in monitor.items()}
                )

        # 跟随开始后的 5 秒打印主从对照，用来定位「J2 下沉」到底是主臂沉还是从臂沉
        if self._cal_trace_until and now > self._cal_trace_until:
            self._cal_trace_until = 0.0
        if self._cal_trace_until and now - self._cal_trace_t >= 0.5:
            self._cal_trace_t = now
            leader_now = self._leader_angles()
            grip_now = self.follower.grip_mm()
            print(
                "[跟随追踪] "
                + "  ".join(
                    f"{j[-1]}:主{leader_now.get(j, 0):+7.2f}/令{self.follower_cmd[j]:+7.2f}"
                    f"/实{self.follower_actual[j]:+7.2f}"
                    for j in JOINTS
                )
                + f"  夹爪:{grip_now if grip_now is None else round(grip_now, 1)}",
                flush=True,
            )
        self._update_status()
        if os.environ.get("REBOT_TICK_DEBUG"):
            self._dbg_ticks += 1
            self._dbg_sum += time.perf_counter() - start
            if self._dbg_ticks % 120 == 0:
                print(f"[tick] avg={self._dbg_sum / 120 * 1000:.2f} ms", flush=True)
                self._dbg_sum = 0.0

    def _track_torque_session(self, now: float, torques: Optional[list[float]] = None) -> None:
        """一次「上使能 → 下使能」= 一个力矩存图周期（docx/28）。

        这里只负责「开一段 / 收一段」；采样走 `_on_follower_torque()` ——
        那个是从臂线程每排空一次反馈（20Hz）调一次，不受界面节拍拖累。
        之前用界面 16ms 节拍采样，实测被拖到 8.6Hz，力矩毛刺全混叠了。

        没连从臂 / 没上使能时什么都不做，不会凭空生成空图。
        """
        enabled = bool(self.follower.connected and self.follower.enabled)
        if enabled and not self._torque_enabled_prev:
            with self._torque_lock:
                self._torque_seq += 1
                self._torque_session = TorqueSession(self._torque_seq, now)
            print(f"[力矩] 第 {self._torque_seq} 次上使能 → 开始记录", flush=True)
        elif not enabled and self._torque_enabled_prev:
            self._finish_torque_session(now)
        self._torque_enabled_prev = enabled

    def _on_follower_torque(
        self, when: float, torques: list[float], grip_ok: bool, grip_torque: Optional[float]
    ) -> None:
        """从臂线程回调（每轮反馈排空一次，真实 20Hz）：只把数据塞进当前那段会话。

        这个函数在 CAN 线程里跑，**不许碰任何 Qt 对象**，也不做 IO。
        """
        with self._torque_lock:
            session = self._torque_session
            if session is None:
                return
            sample = {joint: torques[i] for i, joint in enumerate(JOINTS) if i < len(torques)}
            if grip_ok and grip_torque is not None:
                sample["gripper"] = float(grip_torque)
            session.add(when, sample)

    def _finish_torque_session(self, now: float) -> None:
        with self._torque_lock:
            session = self._torque_session
            self._torque_session = None
        if session is None:
            return
        session.finish(now)
        if len(session.t) < 2:
            print(
                f"[力矩] 第 {session.index} 次使能太短（{len(session.t)} 帧），不存图",
                flush=True,
            )
            return
        # 采样率用首末帧的跨度算，别用 duration：关窗兜底时 duration 可能被钳成 0
        span = max(session.t[-1] - session.t[0], 1e-6)
        rate = (len(session.t) - 1) / span
        note = f"力矩采样 {rate:.1f} Hz"
        source = self.leader_rate_source
        if source is not None:
            try:
                target_hz, measured_hz = source()
                note = (
                    f"主臂回读 {float(target_hz):.0f} Hz（实测 {float(measured_hz):.0f} Hz）"
                    f" · {note}"
                )
            except Exception:
                pass
        session.note = note
        try:
            path = session.save_png(
                self._torque_dir / make_name(session.index, session.wall0, session.duration)
            )
        except Exception as exc:
            print(f"[力矩] 存图失败：{exc}", flush=True)
            return
        peak_joint, peak_value = session.peak_axis()
        print(
            f"[力矩] 第 {session.index} 次使能 {session.duration:.1f}s / {len(session.t)} 帧"
            f"（{rate:.1f} Hz） → {path}（峰值 {peak_joint} {peak_value:+.2f} Nm）",
            flush=True,
        )
        self.status_label.setText(f"力矩已存图：{path.name}")

    def _guard_gripper_torque(self, torque: Optional[float], dt: float) -> None:
        """夹爪顶到东西就别再怼：力矩超限持续一小段时间就冻结在当前开口。

        以前没有这道闸，一次扫行程把力矩顶到 13.7 Nm，电机直接报 fault 16。
        """
        if torque is None or not self.follower.gripper_responding:
            return
        cfg = self.follower.gripper_cfg
        limit = float(cfg.get("torque_limit", 1.5))
        hold = float(cfg.get("torque_hold_s", 0.4))
        if abs(torque) <= limit:
            self._gripper_over = 0.0
            return
        self._gripper_over += dt
        if self._gripper_over < hold:
            return
        self._gripper_over = 0.0
        mm = self.follower.grip_mm()
        if mm is None:
            return
        mm = max(0.0, min(self.gripper_max_mm, mm))
        self.gripper_target = mm
        self.gripper_user_target = mm
        self.gripper_cmd = mm
        self._manual_gripper = True
        self._safety_text = f"夹爪力矩 {torque:+.1f} Nm 超限，已冻结在 {mm:.1f} mm"

    def _update_status(self) -> None:
        lines = []
        busy = self.cal.active
        # 刚出的结果先占 10 秒：确认「成了/失败了」比模式名重要
        if self.cal_result and self.cal_result != self._cal_result_seen:
            self._cal_result_seen = self.cal_result
            self._cal_result_t = time.perf_counter()
        fresh_result = bool(self._cal_result_seen) and (
            time.perf_counter() - self._cal_result_t < 10.0
        )
        self.btn_cal.setText(f"{self.cal.label}（进行中，点一下中止）" if busy else "设置初始位置")
        self.btn_zero.setEnabled(not busy)
        if busy:
            lines.append(f"【{self.cal.label}】{self.cal.hint}")
        elif self._mode_now() == "follow":
            lines.append("模式：主臂跟随（手掰主臂，从臂 1:1 跟）")
            if fresh_result:
                lines.append(self._cal_result_seen)
        elif fresh_result:
            lines.append(self._cal_result_seen)
        elif self._source() == "leader" and not self._initial_defined:
            lines.append(
                "还没有初始位置：先把主臂摆到想要的位置、扶稳，再点上面的「设置初始位置」——"
                "主臂此刻的姿态就会成为两台的初始位置"
            )
        elif self._source() == "leader":
            lines.append(
                "已记录初始位置：点「恢复初始位置」两台一起回去；"
                "重新摆好姿态后点「设置初始位置」可以覆盖"
            )
        if self.reader is not None:
            age = (time.perf_counter() - self.reader.stamp) * 1000 if self.reader.stamp else 9999
            fresh = self.reader.ok and self.reader.stamp and age < 500
            state = "在线" if fresh else "无数据"
            lines.append(f"主臂：{state}，延迟 {age:.0f} ms")
            # 主臂自己动的时候（回归初始位置）把七路电流直接列出来：
            # 曲线在右上角，数字在这里，顶到东西一眼就能看出来是哪根轴
            monitor = self._leader_monitor()
            if monitor and self.cal.active:
                cur = "  ".join(
                    f"{SHORT.get(joint, joint)}:{info.get('current', 0.0):.0f}"
                    for joint, info in monitor.items()
                )
                hot = [
                    SHORT.get(joint, joint)
                    for joint, info in monitor.items()
                    if abs(float(info.get("current", 0.0))) >= 1500.0
                ]
                warn = f"　⚠ 电流偏大：{'、'.join(hot)}" if hot else ""
                lines.append(f"主臂电流 mA：{cur}{warn}")
        elif self.leader_error:
            short = " / ".join(
                part.strip() for part in self.leader_error.splitlines() if part.strip()
            )
            lines.append(f"⚠ 主臂连接失败：{short[:100]}")
        elif self.mode_combo.currentData() == "sim":
            lines.append("主臂：仿真")
        elif self.leader_ready():
            lines.append("主臂：真机在线（角度由 Star Arm 面板提供）")
        else:
            lines.append("主臂：未连接（在下面「接口」里点「连接」）")
        if self.follower.connected:
            state = "已使能" if self.follower.enabled else "已连接"
            lines.append(f"从臂：{state}，应答电机 {self.follower.responding}/6")
            faults = self.follower.faults_nonzero() if hasattr(self.follower, "faults_nonzero") else {}
            if faults:
                desc = "、".join(
                    f"{'夹爪' if ax == 7 else f'J{ax}'}={code}"
                    for ax, code in faults.items()
                )
                lines.append(f"⚠ 电机故障：{desc}（需清错或检查机械/供电后再使能）")
            if self.follower.gripper_responding:
                deg = self.follower.gripper_deg()
                mm = self.follower.grip_mm()
                if deg is None:
                    lines.append("夹爪电机：在线（读不到角度）")
                else:
                    mm_text = f"，开口 {mm:+.1f} mm" if mm is not None else ""
                    lines.append(f"夹爪电机：在线 {deg:+.1f}°{mm_text}")
            else:
                lines.append("夹爪电机：未应答（ID 7）")
        elif self.sim_follower:
            lines.append("从臂：仿真" + ("（已使能）" if self.sim_enabled else "（未使能）"))
        else:
            lines.append("从臂：未连接")
        lines.append(
            "控制源：主臂跟随" if self._source() == "leader" else "控制源：滑块手动（不需要主臂）"
        )
        if self._leader_lost and self._source() == "leader":
            lines.append(
                "⚠ 主臂数据中断：从臂冻结在最后一条指令上保持姿势"
                "（没有下使能，不会掉）。只有你主动点「下使能」或「断开从臂」才会松开。"
            )
        if self.follower.connected and self.follower.enabled and self.follower.holding:
            lines.append(
                f"从臂保持中：{self.follower.holding_for:.1f}s 没有新指令，"
                "按最后的目标角继续出力（未下使能）"
            )
        solo = self.solo_combo.currentData()
        if solo:
            name = "夹爪" if solo == "gripper" else LABELS.get(solo, solo)
            lines.append(
                f"⚠ 单轴调整中：只有「{name}」跟随，其它轴都已被禁用"
                "（这是「单轴调整」下拉框造成的，点「全部启用」恢复全部轴）"
            )
        if self._source() == "leader" and not self.leader_ready():
            lines.append("⚠ 主臂跟随要先连上主臂；想用滑块请把控制源切成「滑块手动」")
        elif (
            self._source() == "manual"
            and not self._follower_is_sim()
            and self.follower.connected
            and not self.follower.enabled
        ):
            lines.append("⚠ 从臂已连接但未使能：滑块被锁住，点大按钮「上使能」再拖")
        if self.alarm_axes:
            lines.append(f"⚠ 安全保护：{self._safety_text}（已停在当前角度，可往回调）")
        if self._sync_pose and self._active() and self._source() == "manual":
            remaining = max(
                (abs(self.user_target[j] - self.follower_cmd[j]) for j in JOINTS if j in self.axis_enabled),
                default=0.0,
            )
            lines.append(
                f"同步中：从当前姿态以固定 {SYNC_SPEED_DPS:.0f}°/s 走向 3D 姿态"
                f"（剩 {remaining:.1f}°，到了自动恢复各轴速度）"
            )
        if self.follower_error:
            short = " / ".join(
                part.strip() for part in self.follower_error.splitlines() if part.strip()
            )
            lines.append(f"⚠ 从臂连接失败：{short[:150]}")
        elif self.follower.last_error:
            lines.append(f"最近错误：{self.follower.last_error[:60]}")
        text = "\n".join(lines)
        if text != self._status_cache:
            self._status_cache = text
            self.status_label.setText(text)
        self.status_label.setToolTip(self.follower_error or "")
        if self.follower_error:
            self.status_label.setStyleSheet(
                "border: 1px solid #fca5a5; background: #fef2f2; color: #991b1b;"
            )
        else:
            self.status_label.setStyleSheet("")

    def _refresh_state(self) -> None:
        real = self.mode_combo.currentData() == "real"
        self.mode_combo.setEnabled(self.reader is None)
        self.port_combo.setEnabled(real and self.reader is None)
        self.btn_connect.setEnabled(True)
        self.btn_enable.setEnabled(self.follower.connected or self.sim_follower)
        sim = self._follower_is_sim()
        self.can_combo.setEnabled(not sim and not self.follower.connected)
        self.btn_follower.setVisible(not sim)
        self.follower_mode.setEnabled(not self.follower.connected)
        self.btn_port_refresh.setEnabled(self.reader is None)
        # 定义/回归初始位置要动机械臂：按钮常亮，按下后由互锁说话
        self.btn_cal.setEnabled(True)
        self.btn_zero.setEnabled(not self.cal.active)
        self._update_pill()
        self._apply_axis_widgets()

    def closeEvent(self, event) -> None:  # noqa: N802
        if self._torque_session is not None:      # 还没下使能就关窗：把这一段落盘再走
            self.follower.on_torque_sample = None  # 先摘掉回调，免得写一半
            self._finish_torque_session(time.perf_counter())
        if self.control is not None:
            self.control.stop()
            try:
                self.control.join(timeout=1.5)
            except RuntimeError:             # 还没 start 过
                pass
            self.control = None
        if self.reader is not None:
            self.reader.stop()
        self.follower.close()
        super().closeEvent(event)


_LOCK = None


def main() -> int:
    global _LOCK
    import tempfile as _tempfile

    _LOCK = QLockFile(str(Path(_tempfile.gettempdir()) / "rebot_teleop.lock"))
    _LOCK.setStaleLockTime(5000)
    if not _LOCK.tryLock(200):
        print("已经有一个 reBot 遥操作窗口在运行了", flush=True)
        return 0

    # 串口 SDK 是纯 Python 忙等，会把 GIL 攥满一个切换间隔才放；0.2ms 更公平，
    # 回读线程排队时间同比缩短、200Hz 的 CAN 下发线程也不会被一次串口空档饿住
    # （docx/32 的对照：5ms→38.5Hz、1ms→41.7Hz、0.2ms→47.9Hz，详见 unified.main）。
    try:
        sys.setswitchinterval(0.0002)
    except (ValueError, AttributeError):
        pass

    fmt = QSurfaceFormat()
    fmt.setRenderableType(QSurfaceFormat.RenderableType.OpenGL)
    fmt.setDepthBufferSize(24)
    # 默认关垂直同步：Jetson 上开 vsync 会白烧一个核，导致拖动卡顿
    fmt.setSwapInterval(1 if os.environ.get("REBOT_VSYNC") else 0)
    QSurfaceFormat.setDefaultFormat(fmt)

    app = QApplication(sys.argv)
    app.setFont(QFont("Noto Sans CJK SC", 10))
    model = Model.from_urdf(URDF)
    window = MainWindow(model)
    window.show()
    screen = app.primaryScreen().availableGeometry()
    width = min(1240, screen.width() - 20)
    height = min(780, screen.height() - 40)
    window.setGeometry(screen.x() + 10, screen.y() + 10, width, height)

    # 启动时如果扫到串口，自动尝试连主臂（失败静默，用户可手动点按钮）
    if "--real" not in sys.argv and detect_serial_ports():
        QTimer.singleShot(800, lambda: window._on_connect_clicked(silent=True))

    if "--real" in sys.argv:
        window.mode_combo.setCurrentIndex(1)
        # 真机启动：从臂也默认停在“真机模式”，等用户点“连接并上使能”
        window.follower_mode.setCurrentIndex(1)
        if "--port" in sys.argv:
            port = sys.argv[sys.argv.index("--port") + 1]
            if window.port_combo.findText(port) < 0:
                window.port_combo.addItem(port)
            window.port_combo.setCurrentText(port)
        window._on_connect_clicked(silent=True)
        if "--engage" in sys.argv:
            window.mapper.engage(window._leader_angles(), window.follower_target)
    if "--can" in sys.argv:
        window.can_combo.setCurrentText(sys.argv[sys.argv.index("--can") + 1])
    if "--sim-follower" in sys.argv or "--demo" in sys.argv:
        window.follower_mode.setCurrentIndex(0)

        def _start_sim() -> None:
            # 等自动连接主臂完成后再启动仿真，避免被切到“滑块手动”
            window._on_follower_mode_changed()
            window.btn_sim.setChecked(True)

        QTimer.singleShot(1800, _start_sim)
    if "--demo-limit" in sys.argv:
        window.follower_mode.setCurrentIndex(0)
        window._on_follower_mode_changed()
        window.btn_sim.setChecked(True)
        window._set_source(1)
        window.target_spins["joint2"].setValue(178.0)
        window.user_target["joint2"] = 178.0
    if "--boxes" in sys.argv:
        window.chk_boxes.setChecked(True)
    if "--demo" in sys.argv:
        window._set_source(1)
        window.target_spins["joint2"].setValue(90.0)
        window.target_spins["joint3"].setValue(60.0)
    if "--follower" in sys.argv:
        # 走真机这条路：先把模式切到真机，再连从臂（否则界面还停在仿真）
        window.follower_mode.setCurrentIndex(1)
        window._on_follower_connect()
        if "--enable" in sys.argv:
            window.btn_enable.setChecked(True)
            window._on_enable_clicked(True)

    if "--calibrate" in sys.argv:
        def _auto_cal() -> None:
            # 无人值守：直接把当前姿态当初始位置，不弹确认框
            reason = window.start_calibration(window._leader_raw_angles(), auto=True)
            print(f"自动设置初始位置：{reason or '已开始'}", flush=True)

        QTimer.singleShot(4000, _auto_cal)
    if "--screenshot" in sys.argv:
        out = Path(sys.argv[sys.argv.index("--screenshot") + 1])

        def _shot() -> None:
            window.grab().save(str(out))
            print("screenshot saved:", out, flush=True)
            app.quit()

        QTimer.singleShot(4000, _shot)

    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
