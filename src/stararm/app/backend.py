"""Star Arm 102-FL 真机后端（串口总线舵机）。"""

from __future__ import annotations

import struct
import threading
import time
from dataclasses import dataclass

SERVO_BAUDRATE = 1_000_000


@dataclass(frozen=True)
class Channel:
    joint: str        # URDF 关节名
    servo_id: int     # 舵机总线 ID
    min_deg: float    # 实测下限（舵机原始角度）
    max_deg: float    # 实测上限
    speed_dps: float  # 最大角速度（度/秒）


CHANNELS = (
    # 模型量程来自 3D 实际加载的 ROS2 URDF（assets/ros2/urdf/star-arm-102.urdf），
    # 控制范围按这台实机实测的机械行程收窄（见 README 的实测记录）：
    #   J1 -107~+108   J4 -96~+95   J6 -164~+163   夹爪 -1.2~+116.5（张力到 112.7 为止）
    Channel("joint1", 0, -105.0, 106.0, 60.0),
    Channel("joint2", 1, 0.0, 180.0, 45.0),
    Channel("joint3", 2, -180.0, 0.0, 45.0),
    Channel("joint4", 3, -96.0, 94.0, 60.0),
    Channel("joint5", 4, -60.0, 60.0, 60.0),
    Channel("joint6", 5, -164.0, 163.0, 90.0),
    Channel("joint7_left", 6, 0.0, 112.7, 60.0),   # 夹爪开合（0=闭合，112.7=全开）
)

SERVO_IDS = [c.servo_id for c in CHANNELS]


class StarArmError(RuntimeError):
    pass


def _normalize_deg(angle: float) -> float:
    """把 0~360 / 多圈角度归一到 (-180, 180]，避免 356° 这种读数直接被限位钳掉。"""
    return (float(angle) + 180.0) % 360.0 - 180.0


class StarArmBackend:
    """串口连接、解锁、同步下发角度、回读监控。"""

    def __init__(self) -> None:
        self._serial = None
        self._manager = None
        self._port = ""
        self._enabled = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._targets = {c.joint: 0.0 for c in CHANNELS}
        self._last_error = ""
        # 串口是独占资源：发送线程和界面线程必须串行访问，否则帧会交错、舵机丢指令
        self._io_lock = threading.Lock()
        self._cache: dict[str, float] | None = None
        # 监控缓存：joint -> {angle, current, temp, power, status}
        self._monitor: dict[str, dict[str, float]] = {}

    # ------------------------------------------------------------------ 状态
    @property
    def connected(self) -> bool:
        return self._manager is not None

    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def port(self) -> str:
        return self._port

    @property
    def last_error(self) -> str:
        return self._last_error

    # ------------------------------------------------------------------ 连接
    def connect(self, port: str) -> None:
        if self.connected:
            return
        try:
            import serial
            from fashionstar_uart_sdk import UartServoManager
        except Exception as exc:  # pragma: no cover
            raise StarArmError(
                "缺少 pyserial / fashionstar-uart-sdk。\n"
                "请执行：env\\python.exe -m pip install pyserial==3.5 fashionstar-uart-sdk==1.3.12\n"
                f"原始错误：{exc}"
            ) from exc

        try:
            self._serial = serial.Serial(
                port=port,
                baudrate=SERVO_BAUDRATE,
                parity=serial.PARITY_NONE,
                stopbits=1,
                bytesize=8,
                timeout=0,
            )
            self._manager = UartServoManager(self._serial)
        except Exception as exc:
            self._cleanup_serial()
            raise StarArmError(f"打开串口 {port} 失败：{exc}") from exc

        self._port = port
        # 用一次监控回读判断舵机是否在线（比逐个 ping 更可控，超时上限约 0.7s）
        positions = self.read_positions_deg()
        if positions is None:
            self.disconnect()
            raise StarArmError(
                f"串口 {port} 已打开，但读不到 0~6 号舵机的反馈。\n\n"
                "请检查：\n"
                "  • 机械臂 12V 电源是否上电\n"
                "  • UC-01 板与舵机总线是否插好\n"
                "  • 选的是不是 UC-01 对应的串口（不是蓝牙串口）"
            )

        # 连接后先卸力：方便用手摆姿态，也避免一上来就锁死
        with self._io_lock:
            for channel in CHANNELS:
                try:
                    self._manager.disable_torque(channel.servo_id)
                except Exception:
                    pass

    def _safe_ping(self, servo_id: int) -> bool:
        try:
            return bool(self._manager.ping(servo_id))
        except Exception:
            return False

    def _cleanup_serial(self) -> None:
        try:
            if self._serial is not None and self._serial.is_open:
                self._serial.close()
        except Exception:
            pass
        self._serial = None
        self._manager = None

    def disconnect(self) -> None:
        self.disable()
        self._cleanup_serial()
        self._port = ""

    # ------------------------------------------------------------------ 使能
    def enable(self) -> None:
        if not self.connected:
            raise StarArmError("尚未连接串口。")
        if self._enabled:
            return
        try:
            with self._io_lock:
                # 从阻尼/卸力状态切回位置模式：必须先 disable_torque 退出阻尼，
                # 否则舵机不接受位置指令（主臂跟随时会先进阻尼）
                for servo_id in SERVO_IDS:
                    try:
                        self._manager.disable_torque(servo_id)
                    except Exception:
                        pass
                # 解锁（退出“停止在控制”状态）
                self._manager.stop_on_control_mode(0xFF, 0x10, 0x00)
                # 重置多圈计数，建立当前姿态为参考
                self._manager.reset_multi_turn_angle(0xFF)
        except Exception as exc:
            raise StarArmError(f"解锁舵机失败：{exc}") from exc

        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="stararm-send", daemon=True)
        self._thread.start()
        self._enabled = True

    def set_damping(self, power: int = 120) -> None:
        """阻尼模式：人手掰得动，但不会因为重力直接掉下来（主臂跟随用）。

        和 `disable()`（完全卸力）不一样：卸力后整条臂会塌下来，
        跟随示教时主臂必须保持"能掰、但撑得住"的状态。
        """
        if not self.connected:
            raise StarArmError("尚未连接串口。")
        with self._io_lock:
            for servo_id in SERVO_IDS:
                try:
                    self._manager.set_damping(servo_id, power=int(power))
                except Exception:
                    pass

    def disable(self) -> None:
        self._enabled = False
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self._manager is not None:
            with self._io_lock:
                for servo_id in SERVO_IDS:
                    try:
                        self._manager.disable_torque(servo_id)
                    except Exception:
                        pass

    # ------------------------------------------------------------------ 指令
    def set_targets_deg(self, targets: dict[str, float]) -> None:
        bounds = {c.joint: (c.min_deg, c.max_deg) for c in CHANNELS}
        self._targets = {
            joint: max(bounds[joint][0], min(bounds[joint][1], float(value)))
            for joint, value in targets.items()
            if joint in bounds
        }

    def get_targets_deg(self) -> dict[str, float]:
        return dict(self._targets)

    def read_positions_deg(self, from_cache: bool = False) -> dict[str, float] | None:
        if not self.connected:
            return None
        if from_cache:
            return dict(self._cache) if self._cache is not None else None
        try:
            with self._io_lock:
                # 注意：必须发 send_sync_servo_monitor（它内部会发请求 + 读回包），
                # 只调 monitor_update 是收不到任何数据的
                self._manager.send_sync_servo_monitor(SERVO_IDS)
                result = {}
                monitor = {}
                for channel in CHANNELS:
                    info = self._manager.servos[channel.servo_id]
                    if info.angle_monitor is None:
                        return None
                    result[channel.joint] = _normalize_deg(info.angle_monitor)
                    monitor[channel.joint] = {
                        "angle": _normalize_deg(info.angle_monitor),
                        "current": float(info.current or 0.0),
                        "temp": float(info.temp or 0.0),
                        "power": float(info.power or 0.0),
                        "voltage": float(info.voltage or 0.0),
                        "status": float(info.status or 0.0),
                        "turn": float(info.turn or 0.0),
                    }
                self._monitor = monitor
            self._cache = dict(result)
            return result
        except Exception as exc:
            self._last_error = str(exc)
            return None

    def read_temperatures(self) -> dict[int, float]:
        if not self.connected:
            return {}
        temps = {}
        for channel in CHANNELS:
            try:
                value = self._manager.servos[channel.servo_id].temp
                if value is not None:
                    temps[channel.servo_id] = float(value)
            except Exception:
                pass
        return temps

    def read_monitor(self) -> dict[str, dict[str, float]]:
        """最近一次监控数据（发送线程缓存，不碰串口）。"""
        return {joint: dict(info) for joint, info in self._monitor.items()}

    def zero_all(self) -> None:
        """把当前姿态设为每个舵机的原点（写入舵机）。"""
        if not self.connected:
            raise StarArmError("尚未连接串口。")
        if self._enabled:
            raise StarArmError("请先下使能，再校准零点。")
        for channel in CHANNELS:
            try:
                with self._io_lock:
                    self._manager.set_origin_point(channel.servo_id)
                time.sleep(0.05)
            except Exception as exc:
                raise StarArmError(f"设置 {channel.servo_id} 号舵机零点失败：{exc}") from exc
        try:
            with self._io_lock:
                self._manager.reset_multi_turn_angle(0xFF)
        except Exception:
            pass

    # ------------------------------------------------------------------ 循环
    def _loop(self) -> None:
        period = 1.0 / 50.0
        next_tick = time.perf_counter()
        tick = 0
        while not self._stop.is_set():
            next_tick += period
            targets = dict(self._targets)
            payload = [
                struct.pack(
                    "<BlLHHH",
                    channel.servo_id,
                    int(round(targets.get(channel.joint, 0.0) * 10)),
                    100,     # 运动时间 ms
                    50,      # 加减速 ms
                    50,
                    0,
                )
                for channel in CHANNELS
            ]
            tick += 1
            try:
                with self._io_lock:
                    self._manager.send_sync_multiturnanglebyinterval(14, len(payload), payload)
                    # 每 2 帧（约 25Hz）回读一次监控：供界面显示和“卡住/碰撞”判定
                    if tick % 2 == 0:
                        self._manager.send_sync_servo_monitor(SERVO_IDS)
                        monitor = {}
                        for channel in CHANNELS:
                            info = self._manager.servos[channel.servo_id]
                            if info.angle_monitor is None:
                                continue
                            monitor[channel.joint] = {
                                "angle": _normalize_deg(info.angle_monitor),
                                "current": float(info.current or 0.0),
                                "temp": float(info.temp or 0.0),
                                "power": float(info.power or 0.0),
                                "voltage": float(info.voltage or 0.0),
                                "status": float(info.status or 0.0),
                                "turn": float(info.turn or 0.0),
                            }
                        if monitor:
                            self._monitor = monitor
                            self._cache = {
                                joint: info["angle"] for joint, info in monitor.items()
                            }
            except Exception as exc:
                self._last_error = str(exc)

            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.perf_counter()
