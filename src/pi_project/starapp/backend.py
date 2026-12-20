"""Star Arm 102-FL 真机后端（串口总线舵机）。"""

from __future__ import annotations

import json
import os
import select
import struct
import threading
import time
from dataclasses import dataclass, replace
from pathlib import Path

SERVO_BAUDRATE = 1_000_000

# 是否给 SDK 的忙等套一层 YieldingPort（见下面那个类的注释）。
# **默认关闭**：实测它让 E（一次回读）从 8.4ms 涨到 13.2ms、H 从 3.4ms 涨到 5.2ms、
# C 从 155Hz 掉到 124Hz（docx/22 §3.1 的 A/B 表）。原因是 select 只在「一个字节都没有」时
# 才真的阻塞，缓冲区里有零头时它立刻返回，自旋照旧；而每次等待又多花 1ms。
# 留着这个开关是为了以后在别的板子/别的适配器上复现实验。
USE_YIELDING_PORT = os.environ.get("REBOT_YIELD_PORT", "").strip() == "1"

# ---------------------------------------------------------------------------
# 主臂监控回读：用「阻塞读」替掉 SDK 的纯 Python 忙等
#
# 原路径 `send_sync_servo_monitor()` 内部是
#
#     while True:
#         bytes_waiting = self.uart.in_waiting     # 纯 Python 自旋
#
# 一次回读 6~14ms 里它几乎一直在 Python 里打转：占满一个核，而且一直攥着 GIL
# （只在 setswitchinterval 的 1ms 边界上让一次）。CAN 下发线程每拍要抢 7~8 次
# GIL，排队时间全落在 C/H 的间隔上。
#
# 实测（docx/22 的分堆对比，同一份日志）：
#   这一秒 E_max < 10ms（收得干净）→ C 179.6Hz，C_max 中位 17.3ms，>50ms 的 0 秒
#   这一秒 E_max > 10ms（在烧等待预算）→ C 121.8Hz，C_max 中位 38.3ms，>50ms 的 9 秒
#
# 所以这里自己发请求帧，改用 serial.read() 阻塞等：pyserial 在 select() 里等，
# **等待期间释放 GIL**；收到的原始字节再喂回 SDK 自己的解析器（Packet/PacketBuffer
# 和 response_handle_funcs），协议一行都不自己解。
#
# REBOT_MONITOR=sdk 可以退回老路径（现场 A/B 用）；默认 blocking，出错自动回退。
MONITOR_MODE = os.environ.get("REBOT_MONITOR", "blocking").strip().lower()
FRAME_BYTES = 21                # 05 1c | code | size(=16) | 16 字节参数 | checksum
# 单次读的预算下限。实测一轮收齐 147 字节只要 4.36ms（tmp/armrate.py，背靠背
# 208Hz 都不掉帧），所以 6ms 已经够宽；上限由调用方给（回读线程按周期算）。
MONITOR_MIN_TIMEOUT_S = 0.006

# 「整块等 + 一次收干」：7 个回包是陆续到的，边到边读就是 7 次读 → **7 次抢 GIL**。
# docx/32 量过：这一轮真正要的 Python 时间片只有 0.066ms，却要排 7 次队；旁边有 3 个
# Python 线程时 50 档会从 48 掉到 35。改成发完请求先整块睡 4.8ms（睡的时候彻底放掉
# GIL），醒来一次性把缓冲区收干 —— 正常轮次只抢 1 次。没赶上（或没收齐）自动退回
# 边到边读，行为和改动前完全一样。REBOT_READ_ONESHOT=0 可整体关掉这条快路。
ONE_SHOT = os.environ.get("REBOT_READ_ONESHOT", "1").strip() != "0"
ONE_SHOT_WAIT_S = 0.0045        # 实测 4.36ms 收齐；等 4.5ms 后一次收干，收尾还有 ~2ms 余量
# 200Hz 的预算只有 6ms，整块睡 4.5ms 之后只剩 1.5ms 收尾，实测（tmp/verify_stage36.py）
# 反而比「边到边读」慢 10%（148 vs 167Hz）。所以只在预算 ≥6.5ms（≤100Hz 那三档）时
# 走快路，200Hz 保持原样——那一档本来就贴着硬件上限，不折腾。
ONE_SHOT_MIN_BUDGET_S = 0.0065


@dataclass(frozen=True)
class Channel:
    joint: str        # URDF 关节名
    servo_id: int     # 舵机总线 ID
    min_deg: float    # **显示**量程下限（= 实测行程下限 − 余量）
    max_deg: float    # **显示**量程上限（= 实测行程上限 + 余量）
    speed_dps: float  # 最大角速度（度/秒）
    # **允许下发**的区间（= 实测机械行程本身，不再外放）。
    # 显示量程比它宽一点点（默认 2°），这样滑块轨道上能看见那 2° 的余量，
    # 但人和程序都拖不进去 —— 目标一旦超过机械行程就是「顶牛」：
    # 舵机顶在死点上持续出力 → 电流发热 → 报 fault 锁死（docx/25）。
    # None 表示「和 min/max 一样」（没有实测数据时的退化行为）。
    cmd_min_deg: float | None = None
    cmd_max_deg: float | None = None

    @property
    def cmd_low(self) -> float:
        return self.min_deg if self.cmd_min_deg is None else self.cmd_min_deg

    @property
    def cmd_high(self) -> float:
        return self.max_deg if self.cmd_max_deg is None else self.cmd_max_deg


CHANNELS_DEFAULT = (
    # 出厂/早期写死的量程。**真实量程以 config/leader_limits.json 为准**（实测得来，
    # 见 docx/25）：这台 FL 实机 J3 能走 265°、J2 能走 195°、J5 是 ±68°，
    # 都比这里宽 —— 表写窄了，3D 会把超出量程的那段读数钳掉（看不见），
    # 还会把正常操作误判成「超出限位」并锁死该轴。
    Channel("joint1", 0, -105.0, 106.0, 60.0),
    Channel("joint2", 1, 0.0, 180.0, 45.0),
    Channel("joint3", 2, -180.0, 0.0, 45.0),
    Channel("joint4", 3, -96.0, 94.0, 60.0),
    Channel("joint5", 4, -60.0, 60.0, 60.0),
    Channel("joint6", 5, -164.0, 163.0, 90.0),
    Channel("joint7_left", 6, 0.0, 112.7, 60.0),   # 夹爪开合（0=闭合，112.7=全开）
)

# 实测量程文件（tmp/leader_travel.py 测完生成，或手写同格式）：
#   {"joints": {"joint1": {"min_deg": -106.2, "max_deg": 86.0}, ...}}
LIMITS_FILE = Path(__file__).resolve().parent.parent / "config" / "leader_limits.json"


def load_channels(path: Path | None = None, defaults=CHANNELS_DEFAULT):
    """用实测量程覆盖内置默认值。

    文件不存在 / 读坏了 / 某一轴的数据不合法 → 该轴（或全部）退回默认值，
    **绝不让一个手滑的 JSON 把界面量程搞成空的或反的**（那会让 3D 全红、
    或者把舵机目标钳到 0）。
    """
    path = Path(path) if path is not None else LIMITS_FILE
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except FileNotFoundError:
        return tuple(defaults)
    except Exception as exc:  # noqa: BLE001
        print(f"[stararm] {path.name} 读取失败，用内置量程：{exc}", flush=True)
        return tuple(defaults)

    joints = data.get("joints") if isinstance(data, dict) else None
    if not isinstance(joints, dict):
        print(f"[stararm] {path.name} 里没有 joints 段，用内置量程", flush=True)
        return tuple(defaults)

    result = []
    for channel in defaults:
        item = joints.get(channel.joint)
        if not isinstance(item, dict):
            result.append(channel)
            continue
        try:
            low = float(item["min_deg"])
            high = float(item["max_deg"])
        except (KeyError, TypeError, ValueError):
            print(f"[stararm] {path.name} 里 {channel.joint} 的 min/max 不合法，用默认值", flush=True)
            result.append(channel)
            continue
        # 量程必须是有限、有序、且不比默认值窄得离谱（防手滑把量程写成 0）
        if not (low < high) or abs(low) > 400.0 or abs(high) > 400.0 or high - low < 2.0:
            print(f"[stararm] {path.name} 里 {channel.joint} 量程异常（{low}~{high}），用默认值", flush=True)
            result.append(channel)
            continue
        low, high = round(low, 1), round(high, 1)
        # 可下发区间 = 实测行程（raw_*）。必须落在显示量程里面，否则退回「与显示相同」。
        cmd_low = cmd_high = None
        raw_low = item.get("raw_min_deg")
        raw_high = item.get("raw_max_deg")
        if raw_low is not None and raw_high is not None:
            try:
                rl, rh = float(raw_low), float(raw_high)
            except (TypeError, ValueError):
                rl = rh = None
            if rl is not None and rh is not None and low <= rl < rh <= high:
                cmd_low, cmd_high = round(rl, 1), round(rh, 1)
            elif rl is not None:
                print(f"[stararm] {path.name} 里 {channel.joint} 的实测行程不在显示量程内，"
                      f"可下发区间退回显示量程", flush=True)
        result.append(replace(channel, min_deg=low, max_deg=high,
                              cmd_min_deg=cmd_low, cmd_max_deg=cmd_high))
    return tuple(result)


CHANNELS = load_channels()

SERVO_IDS = [c.servo_id for c in CHANNELS]


class StarArmError(RuntimeError):
    pass


def _normalize_deg(angle: float) -> float:
    """把 0~360 / 多圈角度归一到 (-180, 180]，避免 356° 这种读数直接被限位钳掉。"""
    return (float(angle) + 180.0) % 360.0 - 180.0


class YieldingPort:
    """把 SDK 的「忙等」换成「让出 GIL 的等待」。

    `UartServoManager.monitor_update()` 是

        while True:
            bytes_waiting = self.uart.in_waiting      # 纯 Python 自旋
            ...

    而且它只在攒够 21 字节时才往下读，所以「缓冲区里有零头、不够一帧」的每一拍
    都会原地打转 —— 一次回读 6~10ms 里它几乎一直攥着 GIL。

    代价出现在 CAN 那一侧：每发一帧都是一次 ctypes 调用（C 调用期间释放 GIL、
    返回时要重新抢回来），7 帧就要抢 7 次。实测同一份「7 帧/拍、每 5ms 一拍」的
    节奏，单线程基准只要 0.087ms，放进程序里却要 3.4ms；串口偶发 100ms 空档时，
    CAN 干脆连续 100ms 一帧都发不出去 —— 从臂就是这样「掉帧」的。

    这里只做一件事：**缓冲区里不够一帧时，先 select 等一小会儿再返回**。
    等待期间 GIL 是释放的；只要有新字节到就立刻醒，读到的内容和时序语义不变。
    Windows 的 select 不支持串口句柄，会抛 OSError，吞掉后退回原样，
    所以行为只在 Linux（Jetson）上变化。
    """

    WAIT_S = 0.001       # 等下一批字节的上限（不是超时，有数据立刻返回）
    FRAME_BYTES = 21     # SDK 一帧监控数据的长度

    def __init__(self, port, wait_s: float | None = None) -> None:
        self._port = port
        self._wait = self.WAIT_S if wait_s is None else float(wait_s)
        try:
            self._fd = port.fileno()
        except Exception:
            self._fd = None

    def _yield_gil(self) -> None:
        """等一小会儿（期间释放 GIL）。子类/测试可以替换掉。"""
        if self._fd is None:
            return
        try:
            select.select([self._fd], [], [], self._wait)
        except (OSError, ValueError):         # 非 select 可用的句柄：以后都不再试
            self._fd = None

    @property
    def in_waiting(self) -> int:
        count = self._port.in_waiting
        if self._fd is not None and count < self.FRAME_BYTES:
            # 不够一帧 → 调用方接下来会原地打转，先让一让再重新读一次
            self._yield_gil()
            count = self._port.in_waiting
        return count

    def __getattr__(self, name: str):
        return getattr(self._port, name)

    def __repr__(self) -> str:               # SDK 里 print(self.uart) 时好看一点
        return f"YieldingPort({self._port!r})"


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
        # 这一轮回帧的舵机 ID（判断「某个舵机在不在线」用；夹爪掉线不该拖死六轴）
        self._answered_ids: set[int] = set()
        self._gripper_online = False
        # 监控缓存：joint -> {angle, current, temp, power, status}
        self._monitor: dict[str, dict[str, float]] = {}
        # 「整块等 + 一次收干」是否可用：睡过头一次就永久关掉（见 _read_burst）
        self._oneshot = ONE_SHOT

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
    def gripper_online(self) -> bool:
        """夹爪（6 号舵机）最近一轮有没有回帧。

        夹爪是第 7 个通道，掉线不影响六轴：上层据此把夹爪轴暂停（保持不动）。
        """
        return self._gripper_online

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
            # 默认把真端口直接交给 SDK；REBOT_YIELD_PORT=1 时才套 YieldingPort（见文件头）
            port_obj = YieldingPort(self._serial) if USE_YIELDING_PORT else self._serial
            self._manager = UartServoManager(port_obj)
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

    def read_positions_deg(
        self, from_cache: bool = False, timeout: float | None = None
    ) -> dict[str, float] | None:
        if not self.connected:
            return None
        if from_cache:
            return dict(self._cache) if self._cache is not None else None
        return self._read_now(0.1 if timeout is None else float(timeout))

    def read_positions_now(self, timeout: float = 0.02) -> dict[str, float] | None:
        """一问一答地同步读一帧，给独立读取线程用。

        `timeout` 会塞给 SDK 的 `monitor_update`：它默认 0.1s，而丢了半个包时
        内部的空转上限是 `timeout*舵机数 + timeout`（默认最长 0.8s，还占满 CPU）。
        读取线程只要 20ms 一轮，所以这里给 20ms 上限——读不到就交给下一轮，
        绝不死等，也不会把请求堆起来。
        """
        if not self.connected:
            return None
        return self._read_now(float(timeout))

    def _read_now(self, timeout: float) -> dict[str, float] | None:
        if not self.connected:
            return None
        try:
            with self._io_lock:
                manager = self._manager
                self._fetch_monitor(manager, timeout)
                answered = self._answered_ids
                result = {}
                monitor = {}
                for channel in CHANNELS:
                    info = manager.servos[channel.servo_id]
                    if channel.joint == "joint7_left":
                        # 夹爪是**第 7 个通道**，和六轴互不牵连：
                        # 它不在线（比如螺丝被拧下来检修）时只跳过它，六轴照常返回。
                        # 判据用「这一轮有没有回帧」，不能用 angle_monitor is None ——
                        # 那个值只会在没有历史时才为 None，掉线的舵机会一直留着旧值。
                        self._gripper_online = channel.servo_id in answered
                        if not self._gripper_online:
                            continue
                    elif info.angle_monitor is None:
                        # 六轴少任何一个都当整帧无效（老规矩，不动）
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

    # ------------------------------------------------- 监控回读（阻塞版）
    def _fetch_monitor(self, manager, timeout: float) -> None:
        """发一帧监控请求并收齐回包（不返回数据，数据落在 manager.servos 里）。"""
        if MONITOR_MODE == "sdk":
            # 老路径：SDK 的纯 Python 忙等（现场 A/B 用，别在生产里开）
            original = manager.monitor_update
            manager.monitor_update = lambda ids, _o=original, _t=timeout: _o(
                ids, timeout=_t
            )
            try:
                manager.send_sync_servo_monitor(SERVO_IDS)
            finally:
                manager.monitor_update = original
            return

        # 请求帧和 SDK 的 send_sync_servo_monitor 前半段完全一致：
        #   <同步命令> 代码 25，参数 = 监控代码 22 + 1 + 舵机个数 + 各舵机 ID
        param = struct.pack("<BBB", manager.CODE_QUERY_SERVO_MONITOR, 1, len(SERVO_IDS))
        param += bytes(SERVO_IDS)
        # 上一轮可能在 OS 缓冲里留下半帧；不清掉的话读到的 147 字节会错位
        try:
            self._serial.reset_input_buffer()
        except Exception:
            pass
        manager.send_request(manager.CODE_SYNC_COMMAND, param)
        raw = self._read_burst(len(CHANNELS) * FRAME_BYTES, timeout)
        self._dispatch_monitor(manager, raw)

    def _read_burst(self, need: int, timeout: float) -> bytes:
        """阻塞读 `need` 字节（收齐就提前返回）。

        pyserial 的 read(n) 内部是 select() + os.read()，**等待期间释放 GIL**——
        这正是和 SDK 那个 `while True: in_waiting` 忙等的本质区别：同样的墙钟
        时间，一个在 Python 里空转，一个在 select 里睡着。

        但「边到边读」还有个隐性成本：7 个回包陆续到，这条循环就要跑 7 圈，
        **每圈都要重新抢一次 GIL**（docx/32）。所以默认先整块睡 `ONE_SHOT_WAIT_S`
        （睡眠期间彻底不持 GIL），醒来一次 `read()` 把已经躺在缓冲区里的字节全收走；
        只有这一轮偏慢、没收齐时，才退回原来的边到边读补足。

        睡过头的自愈：定时器粒度粗的平台（Windows 没调 `timeBeginPeriod` 时一次
        `sleep(4.8ms)` 会真睡 15.6ms）会睡过整份预算。一旦发现实际睡时超过请求的
        两倍，就地关掉这条快路、把预算重新起算，保证这一轮不丢帧——Jetson（Linux，
        微秒级）上不会触发，Qt 进程里（1ms 粒度）也不会。
        """
        port = self._serial
        budget = max(float(timeout), MONITOR_MIN_TIMEOUT_S)
        deadline = time.perf_counter() + budget
        buf = bytearray()
        original = port.timeout
        try:
            if self._oneshot and budget >= ONE_SHOT_MIN_BUDGET_S:
                left = deadline - time.perf_counter()
                # 永远给「收干」留 1.5ms：200Hz 只有 6ms 预算，全睡掉就收不到了
                wait = min(ONE_SHOT_WAIT_S, max(left - 1.5e-3, 0.0))
                if wait > 0:
                    t0 = time.perf_counter()
                    time.sleep(wait)        # 整块睡：GIL 完全不持有
                    slept = time.perf_counter() - t0
                    if slept > wait * 2 + 0.002:
                        self._oneshot = False       # 定时器太粗，这个平台以后走老路
                        deadline = time.perf_counter() + budget
                # 睡醒先无条件收一次：哪怕睡过头、预算已经花完，缓冲区里的字节也
                # 绝不能丢（丢了就是整帧无效，从臂会保位一下）
                left = deadline - time.perf_counter()
                port.timeout = max(left, 1e-4) if left > 0 else 0.0
                first = port.read(need)
                if first:
                    buf += first
            while len(buf) < need:
                left = deadline - time.perf_counter()
                if left <= 0:
                    break
                port.timeout = left
                chunk = port.read(need - len(buf))
                if not chunk:        # 到点了还没凑齐：把已有的交给解析器
                    break
                buf += chunk
        finally:
            port.timeout = original
        return bytes(buf)

    def _dispatch_monitor(self, manager, raw: bytes) -> None:
        """把原始字节喂回 SDK 的解析器（等价于 monitor_update 的后半段）。

        顺手记下「这一轮到底哪几个舵机回了帧」：夹爪掉线时靠它判断，
        不能靠 angle_monitor 是否为 None（那个值只在没有历史时为 None）。
        """
        self._answered_ids = set()
        if not raw:
            return
        from fashionstar_uart_sdk.uservo import Packet

        for byte in raw:
            manager.pkt_buffer.update(bytes((byte,)))
        while manager.pkt_buffer.has_valid_packet():
            result = Packet.unpack(manager.pkt_buffer.get_packet())
            if result is None:       # 校验不过：丢掉这一帧，别让整条链断掉
                continue
            code, param_bytes = result
            handler = manager.response_handle_funcs.get(code)
            if handler is not None:
                handler(param_bytes)
                if param_bytes:
                    # 监控帧的参数第一个字节就是舵机 ID
                    self._answered_ids.add(int(param_bytes[0]))
        manager.pkt_buffer.empty_buffer()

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
