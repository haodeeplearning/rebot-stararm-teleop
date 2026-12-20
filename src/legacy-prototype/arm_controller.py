"""reBot B601-RS（RobStride 电机 + CAN）六轴控制后端。

两种模式：
  * 真实模式：通过 motorbridge 走 CAN 总线控制 6 个 RS 电机（MIT 模式，200 Hz 下发）。
  * 模拟模式：无硬件时用于调试界面，目标值直接当作当前值。

对外接口（UI 只依赖这些）：
    connect(channel, simulate=False)
    disconnect()
    enable() / disable()
    set_targets_deg(list[float])      # 6 个关节目标角（度）
    get_positions_deg()               # 6 个关节实际角（度）；无反馈时返回 None
    is_connected / is_enabled / is_simulated
"""

from __future__ import annotations

import math
import threading
import time
from typing import List, Optional

DEG_PER_RAD = 180.0 / math.pi

HOST_ID = 0xFD

JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6"]

# 角度限位（度）：来自 Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf 的 <limit>
# J1 ±2.8rad, J2 0~3.14rad, J3 0~3.14rad, J4 ±1.57rad, J5 ±1.57rad, J6 ±3.14rad
LIMITS_DEG = [
    (-160.4, 160.4),
    (0.0, 179.9),
    (0.0, 179.9),
    (-90.0, 90.0),
    (-90.0, 90.0),
    (-179.9, 179.9),
]

# 电机方向系数：如果某个轴的实际转向与界面正方向相反，把对应项改成 -1.0
SIGNS = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]

# 来自 config/rebotarm_rs.yaml：电机 ID / 型号 / MIT 增益
MOTORS = [
    {"motor_id": 0x01, "model": "rs-06", "kp": 50.0, "kd": 3.0},
    {"motor_id": 0x02, "model": "rs-06", "kp": 150.0, "kd": 10.0},
    {"motor_id": 0x03, "model": "rs-06", "kp": 150.0, "kd": 10.0},
    {"motor_id": 0x04, "model": "rs-00", "kp": 50.0, "kd": 5.0},
    {"motor_id": 0x05, "model": "rs-00", "kp": 50.0, "kd": 4.0},
    {"motor_id": 0x06, "model": "rs-00", "kp": 50.0, "kd": 4.0},
]

NUM_JOINTS = len(MOTORS)
SEND_RATE_HZ = 200.0

# CAN 波特率：RobStride 电机出厂默认 1 Mbit/s。
# 注意 rebotarm_rs.yaml 里的 rate: 500 是控制循环频率（Hz），不是总线波特率。
# motorbridge 只认纯数字，写成 "500k" 会报 invalid bitrate。
CAN_BITRATE = "1000000"


def clamp_deg(index: int, value: float) -> float:
    low, high = LIMITS_DEG[index]
    return max(low, min(high, value))


class ArmError(RuntimeError):
    """连接/使能失败等可展示给用户的错误。"""


class ArmController:
    """六轴控制器。线程安全：UI 线程只调用公开方法。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._targets = [0.0] * NUM_JOINTS
        self._positions: Optional[List[float]] = None
        self._temps: Optional[List[float]] = None
        self._enabled = False
        self._connected = False
        self._sim = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._ctrl = None
        self._motors = []
        self._responding = 0
        self._channel = ""
        self._last_error = ""
        self._connect_warning = ""

    # ------------------------------------------------------------------ 属性
    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_enabled(self) -> bool:
        return self._enabled

    @property
    def is_simulated(self) -> bool:
        return self._sim

    @property
    def channel(self) -> str:
        return self._channel

    @property
    def responding_motors(self) -> int:
        """连接时有多少个电机回了反馈帧（0~6）。"""
        return self._responding

    @property
    def connect_warning(self) -> str:
        """连接成功但有异常时需要提示用户的文字（空串表示一切正常）。"""
        return self._connect_warning

    # ------------------------------------------------------------------ 连接
    def connect(self, channel: str, simulate: bool = False) -> None:
        """连接 CAN 通道（或进入模拟模式）。阻塞调用，建议放在工作线程里。"""
        if self._connected:
            return

        channel = (channel or "can0").strip()
        if channel.lower().startswith("can") and "@" not in channel:
            channel = f"{channel}@{CAN_BITRATE}"
        self._channel = channel
        self._sim = simulate

        if not simulate:
            try:
                from motorbridge import Controller  # noqa: WPS433
            except Exception as exc:  # pragma: no cover - 环境相关
                raise ArmError(
                    "未安装 motorbridge，无法连接真实硬件。\n"
                    "请先执行：env\\python.exe -m pip install motorbridge\n"
                    f"（原始错误：{exc}）"
                ) from exc

            try:
                ctrl = Controller(self._channel)
                motors = [
                    ctrl.add_robstride_motor(cfg["motor_id"], HOST_ID, cfg["model"])
                    for cfg in MOTORS
                ]
            except Exception as exc:  # 通道打不开 / 波特率写法错
                try:
                    ctrl.shutdown()  # type: ignore[has-type]
                    ctrl.close()  # type: ignore[has-type]
                except Exception:
                    pass
                raise ArmError(f"打开通道 {self._channel} 失败：{exc}") from exc

            responding = 0
            last_error = ""
            # RobStride 的 run_mode 参数 0x7005（motorbridge 里注册为 i8）：0=MIT，1=POS_VEL，2=VEL
            # 直接写参数，不依赖 ensure_mode 的回读（RS 回读在 motorbridge 下经常拿不到）
            for motor in motors:
                try:
                    motor.robstride_write_param_i8(0x7005, 0)
                except Exception as exc:
                    last_error = str(exc)

            # 反馈要"抢"：RS 电机不是每条查询都回，官方示例也是反复 request + poll。
            # 最多试 ~1.5 s，凑齐 6 个状态就提前结束。
            states = {}
            for _ in range(15):
                for motor in motors:
                    try:
                        motor.request_feedback()
                    except Exception:
                        pass
                try:
                    ctrl.poll_feedback_once()
                except Exception:
                    pass
                for index, motor in enumerate(motors):
                    if index in states:
                        continue
                    try:
                        state = motor.get_state()
                    except Exception:
                        state = None
                    if state is not None:
                        states[index] = state
                if len(states) == len(motors):
                    break
                time.sleep(0.1)

            responding = len(states)
            if responding == len(motors):
                self._positions = [math.degrees(states[i].pos) for i in range(len(motors))]

            self._responding = responding
            if responding < len(motors):
                self._connect_warning = (
                    f"只收到 {responding}/{len(motors)} 个电机的反馈。\n\n"
                    "可能原因：\n"
                    "  • 机械臂没上电（部分电机没供电）\n"
                    "  • CAN_H / CAN_L 接触不良\n"
                    "  • 总线缺 120Ω 终端电阻\n"
                    "  • 电机 ID / 波特率与配置不一致\n\n"
                    f"最后一个错误：{last_error or '无反馈帧'}"
                )
            self._ctrl = ctrl
            self._motors = motors

        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="arm-loop", daemon=True)
        self._thread.start()
        self._connected = True

    def disconnect(self) -> None:
        self._enabled = False
        self._connected = False
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._ctrl is not None and not self._sim:
            for action in (
                lambda: self._ctrl.disable_all(),
                lambda: self._ctrl.shutdown(),
                lambda: self._ctrl.close(),
            ):
                try:
                    action()
                except Exception:
                    pass
        self._ctrl = None
        self._motors = []
        self._positions = None

    # ------------------------------------------------------------------ 使能
    def enable(self) -> None:
        """使能：先把目标对齐到当前实际角（避免跳变），再使能电机。"""
        if not self._connected:
            raise ArmError("尚未连接接口，无法使能。")
        if self._enabled:
            return

        current = self._read_positions_once()
        if current is None:
            # 读不到就用 10 Hz 轮询缓存里最近一次的角度（下使能时界面跟随的就是它）
            current = self.get_positions_deg()
        with self._lock:
            if current is not None:
                self._targets = [clamp_deg(i, v) for i, v in enumerate(current)]
                self._positions = list(self._targets)
            if not self._sim:
                try:
                    self._ctrl.enable_all()
                except Exception as exc:
                    if self._responding == 0:
                        raise ArmError(
                            "上使能失败：电机没有应答。\n\n"
                            "连接时就没收到任何反馈帧，说明总线那头可能没有上电的电机。\n"
                            "请确认机械臂已上电、CAN_H/CAN_L 接好、终端电阻到位，然后重新点「确认接口」。\n\n"
                            f"原始错误：{exc}"
                        ) from exc
                    raise ArmError(f"上使能失败：{exc}") from exc
            self._enabled = True
            if self._sim:
                self._positions = list(self._targets)

    def disable(self) -> None:
        """下使能：彻底断开电机输出，界面随之禁用。"""
        if not self._connected:
            self._enabled = False
            return
        with self._lock:
            self._enabled = False
            if not self._sim and self._ctrl is not None:
                try:
                    self._ctrl.disable_all()
                except Exception as exc:  # 记录但不阻断
                    self._last_error = str(exc)

    def zero_positions(self, per_motor_delay: float = 0.15) -> None:
        """把当前姿态设为电机零点（软件零位），需在未使能状态下做。

        注意：执行前必须把机械臂摆到机械零位，否则后面所有角度都会错。
        """
        if not self._connected:
            raise ArmError("尚未连接接口，无法设置零点。")
        if self._enabled:
            raise ArmError("请先下使能，再设置零点。")
        if self._sim:
            return

        last_error = ""
        for motor in self._motors:
            try:
                motor.set_zero_position()
            except Exception as exc:
                last_error = str(exc)
            time.sleep(per_motor_delay)

        time.sleep(0.2)
        self._positions = self._read_positions_once()
        if last_error:
            raise ArmError(f"设置零点时有错误：{last_error}")

    # ------------------------------------------------------------------ 指令
    def set_targets_deg(self, values: List[float]) -> None:
        if len(values) != NUM_JOINTS:
            raise ValueError(f"需要 {NUM_JOINTS} 个角度")
        with self._lock:
            self._targets = [clamp_deg(i, float(v)) for i, v in enumerate(values)]
            if self._sim:
                self._positions = list(self._targets)

    def get_targets_deg(self) -> List[float]:
        with self._lock:
            return list(self._targets)

    def get_positions_deg(self) -> Optional[List[float]]:
        with self._lock:
            return None if self._positions is None else list(self._positions)

    def get_temperatures(self) -> Optional[List[float]]:
        """MOS 温度（℃，每个关节一个）；读不到时返回 None。"""
        with self._lock:
            return None if self._temps is None else list(self._temps)

    # ------------------------------------------------------------------ 内部
    def _read_positions_once(self) -> Optional[List[float]]:
        if self._sim or self._ctrl is None:
            return None
        result: List[Optional[float]] = [None] * NUM_JOINTS
        temps: List[float] = [0.0] * NUM_JOINTS
        try:
            for motor in self._motors:
                motor.request_feedback()
            self._ctrl.poll_feedback_once()
            for i, motor in enumerate(self._motors):
                state = motor.get_state()
                if state is not None and getattr(state, "status_code", 0) == 0:
                    result[i] = float(state.pos) * DEG_PER_RAD
                    temps[i] = float(getattr(state, "t_mos", 0.0) or 0.0)
        except Exception as exc:
            self._last_error = str(exc)
            return None
        if any(v is None for v in result):
            return None
        with self._lock:
            self._temps = list(temps)
        return [float(v) for v in result]  # type: ignore[arg-type]

    def _loop(self) -> None:
        period = 1.0 / SEND_RATE_HZ
        next_tick = time.perf_counter()
        poll_countdown = 0

        while not self._stop.is_set():
            next_tick += period
            with self._lock:
                enabled = self._enabled
                targets = list(self._targets)
                motors = list(self._motors)
                sim = self._sim

            if enabled:
                if sim:
                    with self._lock:
                        self._positions = [clamp_deg(i, v) for i, v in enumerate(targets)]
                elif motors:
                    try:
                        for i, (motor, cfg) in enumerate(zip(motors, MOTORS)):
                            motor.send_mit(
                                math.radians(targets[i] * SIGNS[i]),
                                0.0,
                                cfg["kp"],
                                cfg["kd"],
                                0.0,
                            )
                    except Exception as exc:
                        self._last_error = str(exc)

            # 只要连着就 10 Hz 回读一次：下使能后徒手摆臂、下次上使能前的对齐都依赖它
            if motors and not sim:
                poll_countdown -= 1
                if poll_countdown <= 0:
                    poll_countdown = int(SEND_RATE_HZ / 10)
                    positions = self._read_positions_once()
                    if positions is not None:
                        with self._lock:
                            self._positions = positions

            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.perf_counter()
