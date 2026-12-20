"""主臂（Star Arm）读取：阻尼模式下高频读取角度，并估算角速度。

这里同时负责「主臂自己的电**流**监控」：
一次 send_sync_servo_monitor 的回包里就带着 角度/电流/温度/电压/状态，
所以把电流显示出来**不需要任何额外的串口开销**——以前只是把它丢掉了。
"""

from __future__ import annotations

import math
import threading
import time

JOINTS = [
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7_left",
]
SERVO_IDS = [0, 1, 2, 3, 4, 5, 6]
BAUDRATE = 1_000_000

# 监控帧里除角度以外的字段（fashionstar SDK 的 UartServo 属性名）
MONITOR_FIELDS = ("current", "temp", "power", "voltage", "status", "turn")


def normalize(angle: float) -> float:
    return (float(angle) + 180.0) % 360.0 - 180.0


def _num(info, name: str) -> float:
    """从 SDK 的 servo 对象上取一个数值字段，取不到就当 0（别让监控字段拖垮读数）。"""
    try:
        value = getattr(info, name, None)
    except Exception:
        return 0.0
    try:
        return 0.0 if value is None else float(value)
    except (TypeError, ValueError):
        return 0.0


class LeaderBase:
    name = "基类"

    def read(self) -> dict[str, float] | None:
        raise NotImplementedError

    def monitor_now(self) -> tuple[dict[str, dict[str, float]], float]:
        """最近一帧监控数据（joint -> 字段字典）和时间戳；没有就返回空。"""
        return {}, 0.0

    def close(self) -> None:
        pass


class SimLeader(LeaderBase):
    """没有硬件时，用界面上的角度模拟主臂。"""

    name = "仿真"

    def __init__(self) -> None:
        self.angles = {joint: 0.0 for joint in JOINTS}

    def read(self) -> dict[str, float]:
        return dict(self.angles)


class StarArmLeader(LeaderBase):
    name = "Star Arm"

    def __init__(self, port: str, damping_power: int = 120) -> None:
        self.port = port
        self._lock = threading.RLock()
        self._damping_power = damping_power
        self.serial = None
        self.manager = None
        self.mode = "damping"
        # 最近一帧监控（joint -> 角度/电流/温度/电压/状态）和「舵机空间」角度：
        # 舵机空间 = ±180 归一化后的原始读数，下发目标/复位都用它（不能用展开角！）
        self._monitor: dict[str, dict[str, float]] = {}
        self._monitor_t = 0.0
        self._raw: dict[str, float] = {}
        self._open(port)
        # 阻尼模式：掰得动，但不会因为重力直接掉下来；不支持则退回卸力
        self.set_damping()

    def _open(self, port: str) -> None:
        import serial
        from fashionstar_uart_sdk import UartServoManager

        self.serial = serial.Serial(
            port=port,
            baudrate=BAUDRATE,
            parity=serial.PARITY_NONE,
            stopbits=1,
            bytesize=8,
            timeout=0,
        )
        self.manager = UartServoManager(self.serial)
        self.port = port

    def reopen(self) -> bool:
        """CH340 长时间跑会偶发 "device disconnected"，重开一次串口继续用。"""
        with self._lock:
            try:
                if self.serial is not None and self.serial.is_open:
                    self.serial.close()
            except Exception:
                pass
            for _ in range(3):
                try:
                    self._open(self.port)
                    # 重开串口后恢复原来的模式，别把正在做校准的主臂变回阻尼
                    if self.mode == "position":
                        self.enable_torque()
                    else:
                        self.set_damping()
                    return True
                except Exception:
                    time.sleep(0.3)
            return False

    # ---------------------------------------------------------------- 模式
    def set_damping(self, power: int | None = None) -> None:
        """阻尼模式：人手可以掰动主臂（跟随示教的默认状态）。

        注意：阻尼是「有速度才有阻尼力」，**不保位**。重力会让重的轴慢慢下沉，
        校准结束刚切过来时最明显（J2 会往下掉一小段）。
        """
        self.mode = "damping"
        value = int(self._damping_power if power is None else power)
        with self._lock:
            for servo_id in SERVO_IDS:
                try:
                    self.manager.set_damping(servo_id, power=value)
                except Exception:
                    try:
                        self.manager.disable_torque(servo_id)
                    except Exception:
                        pass

    @property
    def damping_power(self) -> int:
        return int(self._damping_power)

    def set_damping_power(self, power: int) -> None:
        """改阻尼力度并立即生效（只在阻尼模式下重发）。"""
        self._damping_power = max(0, int(power))
        if self.mode == "damping":
            self.set_damping(self._damping_power)

    def enable_torque(self) -> None:
        """位置控制模式：主臂自己能动（校准回零用）。

        注意顺序：必须先 disable_torque 退出阻尼模式，否则舵机不接受位置指令。
        """
        self.mode = "position"
        with self._lock:
            for servo_id in SERVO_IDS:
                try:
                    self.manager.disable_torque(servo_id)
                except Exception:
                    pass
            time.sleep(0.05)
            self.manager.stop_on_control_mode(0xFF, 0x10, 0x00)
        # 使能后立刻把「当前角度」当成目标下发：不给舵机留一段“有使能、没目标”的空窗，
        # 否则它会保持上一次的目标角，一使能就往那儿走。
        self.hold_current()

    def hold_current(self, speed_dps: float = 60.0) -> bool:
        """位置模式原地保持：目标 = 刚读到的那一帧角度（不主动动）。"""
        raw = dict(self._raw)
        if not raw:
            return False
        self.send_targets(raw, speed_dps=speed_dps)
        return True

    def disable_torque(self) -> None:
        with self._lock:
            for servo_id in SERVO_IDS:
                try:
                    self.manager.disable_torque(servo_id)
                except Exception:
                    pass

    def send_targets(self, angles: dict[str, float], speed_dps: float = 30.0) -> None:
        """下发 7 个舵机目标角（度）。

        用逐舵机的「速度模式」（velocity 单位 °/s），而不是同步帧：
        实测同步多圈帧连续下发时，舵机第二帧起就不再动作；逐舵机速度模式稳定。

        **目标角必须先归一到 (-180,180]**：舵机是单圈模式（is_mturn=False），
        传 -181° 或 361° 会被当成 +179°/1°，结果是「为了到 -181° 转一整圈」。
        之前主臂回零用展开了的角（J2/J3 恰好压在 ±180 折返点上）正是踩了这个坑。
        """
        with self._lock:
            for joint, servo_id in zip(JOINTS, SERVO_IDS):
                if joint not in angles:
                    continue
                try:
                    self.manager.set_servo_angle(
                        servo_id,
                        normalize(float(angles[joint])),
                        is_mturn=False,
                        velocity=max(1.0, float(speed_dps)),
                        t_acc=200,
                        t_dec=200,
                    )
                except Exception:
                    pass

    def read(self) -> dict[str, float] | None:
        """读一帧监控：角度（舵机空间 ±180）+ 电流/温度/电压/状态，一次回包全拿到。"""
        try:
            with self._lock:
                self.manager.send_sync_servo_monitor(SERVO_IDS)
                result: dict[str, float] = {}
                monitor: dict[str, dict[str, float]] = {}
                for joint, servo_id in zip(JOINTS, SERVO_IDS):
                    info = self.manager.servos[servo_id]
                    angle = info.angle_monitor
                    if angle is None:
                        return None
                    value = normalize(angle)
                    result[joint] = value
                    sample = {"angle": value}
                    for name in MONITOR_FIELDS:
                        sample[name] = _num(info, name)
                    monitor[joint] = sample
                self._raw = dict(result)
                self._monitor = monitor
                self._monitor_t = time.perf_counter()
                return result
        except Exception:
            return None

    def monitor_now(self) -> tuple[dict[str, dict[str, float]], float]:
        with self._lock:
            return ({joint: dict(info) for joint, info in self._monitor.items()},
                    self._monitor_t)

    def raw_angles(self) -> dict[str, float]:
        """最近一帧的舵机空间角度（±180），下发目标用这个，不要用展开角。"""
        with self._lock:
            return dict(self._raw)

    def currents(self) -> dict[str, float]:
        with self._lock:
            return {joint: float(info.get("current", 0.0))
                    for joint, info in self._monitor.items()}

    def temperatures(self) -> dict[int, float]:
        temps = {}
        for servo_id in SERVO_IDS:
            try:
                value = self.manager.servos[servo_id].temp
                if value is not None:
                    temps[servo_id] = float(value)
            except Exception:
                pass
        return temps

    def close(self) -> None:
        try:
            for servo_id in SERVO_IDS:
                self.manager.disable_torque(servo_id)
        except Exception:
            pass
        try:
            self.serial.close()
        except Exception:
            pass


class LeaderReader:
    """后台线程：100Hz 读主臂，缓存最新角度和角速度。"""

    def __init__(self, leader: LeaderBase, hz: float = 100.0) -> None:
        self.leader = leader
        self.period = 1.0 / hz
        # angles：做过相位展开的连续角（给映射算增量，不能按 ±180 折返）
        self.angles: dict[str, float] = {joint: 0.0 for joint in JOINTS}
        # raw：舵机空间的原始角（±180），下发目标/复位只能用它
        self.raw: dict[str, float] = {joint: 0.0 for joint in JOINTS}
        self.velocity: dict[str, float] = {joint: 0.0 for joint in JOINTS}
        # 最近一帧监控（电流/温度/电压/状态）——不需要额外串口流量
        self.monitor: dict[str, dict[str, float]] = {}
        self.monitor_stamp = 0.0
        self.stamp = 0.0
        self.ok = True
        self._fails = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="leader", daemon=True)
        self._thread.start()

    def set_hz(self, hz: float) -> None:
        """动态改回读频率：校准/下发时可以降到 25Hz，减轻 CH340 负担。"""
        self.period = 1.0 / max(1.0, float(hz))

    def _run(self) -> None:
        previous = None
        previous_t = time.perf_counter()
        while not self._stop.is_set():
            started = time.perf_counter()
            try:
                values = self.leader.read()
            except Exception:
                values = None
            now = time.perf_counter()
            if values is not None:
                # read() 给的是舵机空间（±180）：先留一份原样，再展开成连续角
                self.raw = dict(values)
                try:
                    monitor, monitor_t = self.leader.monitor_now()
                except Exception:
                    monitor, monitor_t = {}, 0.0
                if monitor:
                    self.monitor = monitor
                    self.monitor_stamp = monitor_t or now
                dt = max(now - previous_t, 1e-3)
                if previous is not None:
                    for joint in JOINTS:
                        delta = values[joint] - previous[joint]
                        # 角度是 ±180 归一化的：跨过 180° 会从 +180 跳回 -180，
                        # 这里做“展开”（加/减 360），保证角度连续不跳变
                        if delta > 180:
                            delta -= 360
                        elif delta < -180:
                            delta += 360
                        values[joint] = previous[joint] + delta
                        raw = delta / dt
                        self.velocity[joint] = 0.6 * self.velocity[joint] + 0.4 * raw
                self.angles = values
                self.stamp = now
                self.ok = True
                self._fails = 0
                previous = values
                previous_t = now
            else:
                self.ok = False
                self._fails += 1
                # CH340 长时间跑会偶发掉线：连续失败到一定次数就重开串口
                if self._fails in (20, 80, 200) and hasattr(self.leader, "reopen"):
                    try:
                        self.leader.reopen()
                    except Exception:
                        pass
            sleep = self.period - (time.perf_counter() - started)
            if sleep > 0:
                time.sleep(sleep)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.leader.close()
