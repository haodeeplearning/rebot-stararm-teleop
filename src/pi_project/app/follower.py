"""reBot B601-RS 从臂控制（RobStride 电机 + CAN，MIT 模式）。"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
from typing import Optional

try:                      # 探针：PROBE=1 时才有内容，关掉时等于一次 `if`
    import probe
except Exception:         # 探针永远不许影响主程序
    probe = None

DEG = 180.0 / math.pi
HOST_ID = 0xFD
CAN_BITRATE = 1000000

# 关节限位（度），来自 ReBot_Arm_RS.urdf
LIMITS = [
    (-160.4, 160.4),
    (0.0, 179.9),
    (0.0, 179.9),
    (-90.0, 90.0),
    (-90.0, 90.0),
    (-179.9, 179.9),
]

# 电机 ID / 型号 / MIT 增益（来自 rebotarm_rs.yaml）
MOTORS = [
    {"id": 0x01, "model": "rs-06", "kp": 50.0, "kd": 3.0},
    {"id": 0x02, "model": "rs-06", "kp": 150.0, "kd": 10.0},
    {"id": 0x03, "model": "rs-06", "kp": 150.0, "kd": 10.0},
    {"id": 0x04, "model": "rs-00", "kp": 50.0, "kd": 5.0},
    {"id": 0x05, "model": "rs-00", "kp": 50.0, "kd": 4.0},
    {"id": 0x06, "model": "rs-00", "kp": 50.0, "kd": 4.0},
]
NUM = len(MOTORS)

# ---------------------------------------------------------------- 夹爪（第 7 个电机）
# 夹爪和六轴走**完全同一条通道**：同一个 _targets 数组、同一个 200Hz 发送循环、
# 同一套 enable/限位/监控。区别只有两个：自己的 kp/kd（怕夹坏），以及
# 「mm 开口」→「电机角度」的一层换算（deg_at_zero / deg_per_mm）。
#
# RobStride 没有单次状态查询命令，回帧只跟着 MIT 帧回来，所以夹爪电机必须
# 一直按 200Hz 发 MIT（哪怕不动）才读得到角度。
GRIPPER_ID = 0x07
GRIPPER_CONFIG = Path(__file__).resolve().parent.parent / "config" / "gripper.json"
GRIPPER_DEFAULT = {
    "enabled": True,
    "model": "rs-00",
    "sign": 1.0,          # +1：开口变大 = 电机角度变大
    # 实测（2026-11-29，力矩 0.85Nm 判据，kp=15，3°/s）：
    #   负方向（钳口全合）在 127.12° 顶住；正方向（全开）在 475.37° 顶住；
    #   全程 348.26°，即 71.5mm ↔ 348°。留 6° 余量 ⇒ 4.79 °/mm。
    # 主臂夹爪实测 1.6°~112.2°，与 LEADER_GRIPPER_RANGE 一致。
    "deg_at_zero": 127.1,
    "deg_per_mm": 4.79,
    "min_deg": 125.0,
    "max_deg": 480.0,
    "kp": 15.0,
    "kd": 2.0,
    "open_mm": 71.5,
    # 顶到东西就冻结目标，别一直怼（以前一路怼到 13.7Nm 才触发 fault 16）
    "torque_limit": 1.5,
    "torque_hold_s": 0.4,
}

SEND_HZ = 200.0
POLL_HZ = 20.0
MOTOR_MAX_ABS_DEG = 680.0
FEEDBACK_MAX_AGE_S = 0.5

# 「指令断流」的判定：上层（Qt 主循环）超过这么久没给新目标，就认为它卡住/挂了。
# 处理方式 = 继续按最后一条目标出力（保持姿势），**绝不能下使能**——
# 48V 的从臂一下使能就是整条砸下来。只有用户主动 disable()/close() 才会松。
HOLD_AFTER_S = 0.5

# ---------------------------------------------------------------- 台阶填平（插值 + 速度前馈）
# 上层（控制线程 100Hz、主臂串口 ~50Hz）给过来的是一串**离散台阶**：两帧之间
# 目标恒定、速度恒 0。发送线程如果照抄这些台阶，电机每 5ms 就得用刚度「踹一脚
# 再刹停」——手感就是一格一格的（原因分析见 docx/19、docx/21）。
#
# 所以插值放在**发送线程内部**做，并且把插值速度一起写进 MIT 的速度项：
#   位置：一级低通（时间常数 SMOOTH_TAU_S），台阶被摊成连续斜坡
#   速度：再滤一道（VEL_TAU_S），避免速度阶跃变成加速度冲击
#   限速：只用来防「接合 / 主臂掉线重连」那种大跳变，正常跟随玩不到这个上限
# 40ms 的滞后 ≈ 30°/s 跟随时落后 1.2°，换来的是完全没有台阶冲击。
VEL_TAU_S = 0.012
RAMP_MAX_DPS = 300.0          # 六轴上限（mapper 自己已经限到 220°/s，这里只是保险）
GRIPPER_RAMP_MAX_DPS = 700.0  # 夹爪 71.5mm ↔ 348°，需要比六轴跑得快
# 速度前馈的绝对上限：位置插值已经把速度限在 RAMP_MAX_* 之内，这一道只是最后的保险，
# 保证写进 MIT 速度项的数字永远不会离谱（任务书要求的 ±500°/s）。
SEND_MAX_DPS = 500.0

# 联调时可以不改代码调插值时间常数（默认 40ms）：
#   REBOT_SMOOTH_TAU_MS=60 → 更软、滞后更大；30 → 更跟手、更容易露台阶
try:
    _TAU_MS = float(os.environ.get("REBOT_SMOOTH_TAU_MS", "") or 40.0)
except ValueError:
    _TAU_MS = 40.0
SMOOTH_TAU_S = max(0.005, min(0.200, _TAU_MS / 1000.0))

# ---------------------------------------------------------------- 诊断录制（默认关闭，零开销）
# 只读：按发送线程的真实节拍把「指令 / 实际 / 力矩 / 反馈序号」写进 CSV。用途只有一个：
# 判断「力矩来回震荡」到底是①我们的目标台阶、②闭环自激、还是③反馈被抽稀造成的混叠。
#   REBOT_TRACE=/tmp/torque.csv   打开（不设 = 关闭）
#   REBOT_TRACE_FAST_POLL=1       每个发送帧都排空一次反馈（≈200Hz 反馈；默认 20Hz）
#   REBOT_TRACE_ROWS=200000       最多录多少行（约 16 分钟）
TRACE_PATH = os.environ.get("REBOT_TRACE", "").strip()
TRACE_FAST_POLL = os.environ.get("REBOT_TRACE_FAST_POLL", "0").strip() not in ("", "0")
try:
    TRACE_MAX_ROWS = int(float(os.environ.get("REBOT_TRACE_ROWS", "200000") or 0))
except ValueError:
    TRACE_MAX_ROWS = 200000
if TRACE_MAX_ROWS <= 0:
    TRACE_MAX_ROWS = 200000


def trace_header() -> str:
    cols = ["t", "dt_ms", "enabled", "holding"]
    for i in range(NUM):
        cols += [f"d{i + 1}", f"vd{i + 1}", f"a{i + 1}", f"va{i + 1}", f"tq{i + 1}", f"seq{i + 1}"]
    return ",".join(cols) + "\n"

# 电机方向（模型/电机方向不一致时改这里）
SIGNS = [1.0] * NUM


class FollowerError(RuntimeError):
    pass


def clamp(i: int, value: float) -> float:
    low, high = LIMITS[i]
    return max(low, min(high, float(value)))


def wrap_around(deg: float, center: float) -> float:
    """把多圈角折回到以 center 为中心的 360° 区间 (center - 180, center + 180]。"""
    val = (float(deg) - center + 180.0) % 360.0 - 180.0 + center
    if abs(val - (center - 180.0)) < 1e-12:
        val = center + 180.0
    return val


def wrap180(deg: float) -> float:
    return wrap_around(deg, 0.0)


def turn_of(deg: float) -> int:
    return int(round((float(deg) - wrap180(deg)) / 360.0))


def joint_center(i: int) -> float:
    low, high = LIMITS[i]
    return 0.5 * (float(low) + float(high))


def split_turns(raw_deg: float, i: int) -> tuple[float, int]:
    """按第 i 轴的限位中点拆分「逻辑角」与「整圈偏移」，避免 ±180 缝隙误伤 J2/J3。"""
    logic = wrap_around(raw_deg, joint_center(i))
    turns = int(round((float(raw_deg) - logic) / 360.0))
    return logic, turns


def _read_motor_state(motor):
    """优先读带真实回帧年龄的 snapshot；兼容无该方法的测试 mock。"""
    getter = getattr(motor, "get_state_snapshot", None)
    if getter is not None:
        snap = getter()
        if snap is None:
            return None, None, None
        return snap.state, float(snap.feedback_age_s), int(snap.feedback_sequence)
    state = motor.get_state()
    if state is None:
        return None, None, None
    return state, None, None


def _read_fault_code(motor, state=None) -> int:
    """读取电机 fault_code；get_state_snapshot() 不填 fault_code 时回落到 get_state()。"""
    fc = int(getattr(state, "fault_code", 0) or 0) if state is not None else 0
    if fc != 0:
        return fc
    get_state = getattr(motor, "get_state", None)
    if get_state is None:
        return 0
    try:
        st = get_state()
        return int(getattr(st, "fault_code", 0) or 0) if st is not None else 0
    except Exception:
        return 0


def _clear_motor_faults(motor, ctrl, max_tries: int = 3) -> int:
    """清理电机故障码（RobStride fault 16 等可能需要连清 2 次）；返回最终 fault_code。"""
    fc = _read_fault_code(motor)
    if fc == 0:
        return 0
    for _ in range(max_tries):
        clear_fn = getattr(motor, "clear_error", None)
        if clear_fn is None:
            break
        try:
            clear_fn()
        except Exception:
            pass
        time.sleep(0.25)
        try:
            motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
            ctrl.poll_feedback_once()
        except Exception:
            pass
        fc = _read_fault_code(motor)
        if fc == 0:
            try:
                write_param = getattr(motor, "robstride_write_param_i8", None)
                if write_param is not None:
                    write_param(0x7005, 0)
            except Exception:
                pass
            return 0
    return fc


def load_gripper_config() -> dict:
    cfg = dict(GRIPPER_DEFAULT)
    try:
        data = json.loads(GRIPPER_CONFIG.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            cfg.update(data)
    except (OSError, ValueError):
        pass
    return cfg


def prepare_gripper_motor(motor) -> None:
    """夹爪电机必须显式走一遍「切 MIT → 清故障 → 单电机使能」。

    实测：只调 controller.enable_all() 时，ID7 照样回位置、力矩恒为 0、下指令不动
    （之前的扫行程就是因此判成「推不动」）。补上这三步后才真正出力。
    """
    try:
        from motorbridge.models import Mode as _Mode

        motor.ensure_mode(_Mode.MIT, 1000)
    except Exception:
        try:
            motor.robstride_write_param_i8(0x7005, 0)
        except Exception:
            pass
    for name in ("clear_error", "enable"):
        action = getattr(motor, name, None)
        if action is None:
            continue
        try:
            action()
        except Exception:
            pass


class ReBotFollower:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._ctrl = None
        self._motors = []
        # 7 个目标：joint1..6（度）+ 夹爪（电机角度，度）——同一个数组，同一套下发
        self._targets = [0.0] * (NUM + 1)
        # 插值状态：**只由发送线程读写**，不进锁（上层只碰 _targets）
        self._ramped = [0.0] * (NUM + 1)     # 经过插值后的指令角（度）
        self._ramp_v = [0.0] * (NUM + 1)     # 对应的指令角速度（°/s），写进 MIT 的 v_des
        self._ramp_ready = False             # False = 下一帧直接对齐目标（刚使能不磨蹭）
        # 诊断录制状态（只有发送线程碰）
        self._trace_fp = None
        self._trace_n = 0
        self._trace_done = not bool(TRACE_PATH)
        self._positions: Optional[list[float]] = None
        self._raw: list[Optional[float]] = [None] * NUM
        self._turns: list[int] = [0] * NUM
        self._faults: list[int] = [0] * NUM
        self._feedback_ages: list[float] = [float("inf")] * NUM
        self._feedback_seq: int = 0
        self._pos_stamp = 0.0
        self._torques: Optional[list[float]] = None
        self._temps: Optional[list[float]] = None
        # 夹爪（第 7 个电机）
        self.gripper_cfg = load_gripper_config()
        self._gripper_motor = None
        self._gripper_rad: Optional[float] = None
        self._gripper_rad_stamp = 0.0
        self._gripper_age_s: float = float("inf")
        self._gripper_torque: Optional[float] = None
        self._gripper_temp: Optional[float] = None
        self._gripper_fault: int = 0
        self.gripper_responding = False
        self._enabled = False
        self._connected = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._c_period_samples: deque[float] = deque(maxlen=200)
        self._c_over10_cnt: int = 0
        self.responding = 0
        self.last_error = ""
        # 保位状态：上层断流时进入「hold」，继续出力、不下使能
        self._cmd_stamp = 0.0
        self.holding = False
        self.holding_for = 0.0
        # 力矩存图的数据源（docx/28）：每排空一次反馈就调一次（20Hz，在发送线程里）。
        # 签名 (when, torques6, gripper_responding, gripper_torque)。
        # 回调里**不许碰 Qt、不许 IO**，只塞数据。
        self.on_torque_sample = None

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def enabled(self) -> bool:
        return self._enabled

    # ---------------------------------------------------------------- 连接
    def connect(self, channel: str = "can0") -> None:
        if self._connected:
            return
        try:
            from motorbridge import Controller
        except Exception as exc:
            raise FollowerError(f"未安装 motorbridge：{exc}") from exc

        # motorbridge 只认接口名（can0），波特率由 ip link 设置
        channel = channel.split("@")[0].strip() or "can0"

        try:
            ctrl = Controller(channel)
            motors = [ctrl.add_robstride_motor(m["id"], HOST_ID, m["model"]) for m in MOTORS]
        except Exception as exc:
            message = str(exc)
            lower = message.lower()
            if "if_nametoindex" in lower or "no such device" in lower:
                hint = (
                    "CAN 接口不存在或未启动。请执行：\n"
                    f"  sudo ip link set {channel} up type can bitrate 1000000\n"
                    f"  ip -details link show {channel}"
                )
            elif "permission" in lower or "operation not permitted" in lower:
                hint = "权限不足：请用 sudo 运行，或把当前用户加入 netdev 组后重新登录"
            elif "busy" in lower or "address already in use" in lower:
                hint = "CAN 接口被占用：检查是否有其它程序（如 candump）正在使用"
            else:
                hint = "请检查 USB-CAN 适配器是否插好、驱动是否加载（lsusb / dmesg | tail）"
            raise FollowerError(f"打开 {channel} 失败：{message}\n{hint}") from exc

        # 切 MIT 模式
        for motor in motors:
            try:
                motor.robstride_write_param_i8(0x7005, 0)
            except Exception as exc:
                self.last_error = str(exc)

        # 抢反馈：RobStride 没有单次查询命令，发零刚度 MIT 帧带回初始状态
        states = {}
        for _ in range(15):
            for index, motor in enumerate(motors):
                if index in states:
                    continue
                try:
                    motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
                except Exception:
                    pass
            try:
                ctrl.poll_feedback_once()
            except Exception:
                pass
            for index, motor in enumerate(motors):
                if index in states:
                    continue
                state, age_s, _ = _read_motor_state(motor)
                if state is not None and (age_s is None or age_s <= FEEDBACK_MAX_AGE_S):
                    states[index] = (state, 0.0 if age_s is None else age_s)
            if len(states) == NUM:
                break
            time.sleep(0.05)

        self.responding = len(states)
        if self.responding == 0:
            for action in (lambda: ctrl.disable_all(), lambda: ctrl.shutdown(), lambda: ctrl.close()):
                try:
                    action()
                except Exception:
                    pass
            raise FollowerError(
                "CAN 通道打开了，但 6 个电机都没有应答。\n"
                "请检查：\n"
                "  • reBot 48V 电源是否上电\n"
                "  • CAN_H / CAN_L / GND 是否接好\n"
                "  • 总线两端 120Ω 终端电阻\n"
                "  • 电机 ID 是否为 1~6、波特率 1Mbps"
            )
        if states:
            positions = [None] * NUM
            for index, (state, age_s) in states.items():
                raw = float(state.pos) * DEG
                logic, turns = split_turns(raw, index)
                self._raw[index] = raw
                self._turns[index] = turns
                self._feedback_ages[index] = age_s
                positions[index] = logic
            if all(v is not None for v in positions):
                self._positions = [float(v) for v in positions]  # type: ignore[arg-type]
                self._pos_stamp = time.time()
                self._feedback_seq += 1
                for i, value in enumerate(self._positions):
                    self._targets[i] = float(value)

        faults = [0] * NUM
        for index, motor in enumerate(motors):
            fc = _read_fault_code(motor, states[index][0] if index in states else None)
            if fc != 0:
                print(f"[follower] J{index + 1} 检测到历史故障 fault={fc}，尝试自动清错...", flush=True)
                fc = _clear_motor_faults(motor, ctrl, max_tries=3)
                if fc == 0:
                    print(f"[follower] J{index + 1} 自动清错成功，已重设 MIT 模式", flush=True)
                else:
                    print(f"[follower] ⚠ J{index + 1} 自动清错失败（fault={fc}）", flush=True)
            faults[index] = fc
        self._faults = faults

        self._ctrl = ctrl
        self._motors = motors
        self._gripper_rad = None
        self._open_gripper(ctrl)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="rebot-follower", daemon=True)
        self._thread.start()
        self._connected = True

    # ---------------------------------------------------------------- 夹爪
    def _open_gripper(self, ctrl) -> None:
        """挂上第 7 个电机。读不到位置就当作没有夹爪，不影响六轴。"""
        self._gripper_motor = None
        self.gripper_responding = False
        cfg = self.gripper_cfg
        if not cfg.get("enabled", True):
            return
        try:
            motor = ctrl.add_robstride_motor(GRIPPER_ID, HOST_ID, str(cfg.get("model", "rs-00")))
        except Exception as exc:
            self.last_error = f"夹爪电机注册失败：{exc}"
            return
        try:
            motor.robstride_write_param_i8(0x7005, 0)      # MIT 模式
        except Exception:
            pass
        prepare_gripper_motor(motor)
        # 零刚度帧把状态带回来（RobStride 没有单独的状态查询命令）
        state = None
        for _ in range(25):
            try:
                motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
                ctrl.poll_feedback_once()
            except Exception:
                pass
            state = motor.get_state()
            if state is not None:
                break
            time.sleep(0.02)
        if state is None:
            return
        self._gripper_motor = motor
        self.gripper_responding = True
        self._gripper_fault = _read_fault_code(motor, state)
        if self._gripper_fault != 0:
            self._gripper_fault = _clear_motor_faults(motor, ctrl, max_tries=3)
        self._gripper_rad = float(state.pos)
        self._gripper_rad_stamp = time.time()
        # 第 7 轴的目标 = 当前角度（和六轴一样，先原地保持）
        self._targets[6] = self._gripper_rad * DEG
        # 安全网：如果当前角度落在配置的限位之外（说明默认限位猜错了），
        # 把限位扩到「当前角度 ±15°」，绝不在第一次使能时把它推向猜出来的边界
        deg = self._targets[6]
        cfg = self.gripper_cfg
        lo, hi = float(cfg.get("min_deg", -360.0)), float(cfg.get("max_deg", 360.0))
        if deg < lo or deg > hi:
            lo, hi = min(lo, deg - 15.0), max(hi, deg + 15.0)
            cfg["min_deg"], cfg["max_deg"] = lo, hi
            print(f"[follower] 夹爪限位已扩到 {lo:+.1f}~{hi:+.1f}°（当前 {deg:+.1f}°）",
                  flush=True)
        print(f"[follower] 夹爪电机 0x07 在线：{math.degrees(state.pos):+.2f}° "
              f"({state.pos:+.4f} rad)", flush=True)

    @property
    def gripper_mapped(self) -> bool:
        """夹爪能否把 mm 换成电机角度（比例是 0 就不能）。"""
        return abs(float(self.gripper_cfg.get("deg_per_mm", 0.0))) > 1e-9

    def gripper_rad(self) -> Optional[float]:
        if self._gripper_rad is None or time.time() - self._gripper_rad_stamp > 0.5:
            return None
        return self._gripper_rad

    def gripper_deg(self) -> Optional[float]:
        rad = self.gripper_rad()
        return None if rad is None else rad * DEG

    def grip_mm(self) -> Optional[float]:
        """电机角度 → 开口 mm（拿不到反馈/比例为 0 时返回 None）。"""
        deg = self.gripper_deg()
        if deg is None or not self.gripper_mapped:
            return None
        cfg = self.gripper_cfg
        sign = float(cfg.get("sign", 1.0)) or 1.0
        zero = float(cfg.get("deg_at_zero", 0.0))
        mm = sign * (deg - zero) / float(cfg["deg_per_mm"])
        # 钳到物理开口范围：电机越界时别在界面上显示出负数/超量程
        return max(0.0, min(float(cfg.get("open_mm", 71.5)), mm))

    def mm_to_gripper_deg(self, mm: float) -> float:
        """开口 mm → 电机绝对角度（度），并按硬限位钳制。"""
        cfg = self.gripper_cfg
        sign = float(cfg.get("sign", 1.0)) or 1.0
        zero = float(cfg.get("deg_at_zero", 0.0))
        deg = zero + sign * float(cfg.get("deg_per_mm", 0.0)) * float(mm)
        lo = float(cfg.get("min_deg", -360.0))
        hi = float(cfg.get("max_deg", 360.0))
        return max(lo, min(hi, deg))

    def set_gripper_mm(self, mm: float) -> None:
        """开口 mm → 第 7 轴目标角度（写进和六轴同一个 _targets 数组）。"""
        if self._gripper_motor is None or not self.gripper_mapped:
            return
        self._targets[6] = self.mm_to_gripper_deg(mm)

    def set_gripper_deg(self, deg: float) -> None:
        """直接给电机角度（度），和六轴完全一样的用法。"""
        if self._gripper_motor is None:
            return
        cfg = self.gripper_cfg
        lo = float(cfg.get("min_deg", -360.0))
        hi = float(cfg.get("max_deg", 360.0))
        self._targets[6] = max(lo, min(hi, float(deg)))

    def close(self) -> None:
        self._enabled = False
        self.holding = False
        self.holding_for = 0.0
        self._cmd_stamp = 0.0
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self._trace_fp is not None:
            try:
                self._trace_fp.flush()
                self._trace_fp.close()
            except Exception:
                pass
            self._trace_fp = None
        self._targets = [0.0] * (NUM + 1)
        if self._ctrl is not None:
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
        self._gripper_motor = None
        self.gripper_responding = False
        self._faults = [0] * NUM
        self._gripper_fault = 0
        self._connected = False

    # ---------------------------------------------------------------- 使能
    def enable(self) -> None:
        if not self._connected:
            raise FollowerError("从臂未连接")
        if self._enabled:
            return
        current = self.positions_deg()
        raws = self.raw_deg()
        if current is None or raws is None:
            raise FollowerError("未获取到 6 轴新鲜位置反馈（可能超时或断连），拒绝上使能")

        # 使能前检查各轴故障码；有故障先尝试自动清错（最多 3 次），清不掉则硬拦截
        faults: list[int] = []
        unresolved: list[str] = []
        for i, motor in enumerate(self._motors):
            fc = _read_fault_code(motor)
            if fc != 0:
                print(f"[follower] 使能前 J{i + 1} 存在故障 fault={fc}，尝试自动清错...", flush=True)
                fc = _clear_motor_faults(motor, self._ctrl, max_tries=3)
            faults.append(fc)
            if fc != 0:
                unresolved.append(f"J{i + 1}(fault={fc})")
        g_fc = 0
        if self._gripper_motor is not None:
            g_fc = _read_fault_code(self._gripper_motor)
            if g_fc != 0:
                print(f"[follower] 使能前夹爪存在故障 fault={g_fc}，尝试自动清错...", flush=True)
                g_fc = _clear_motor_faults(self._gripper_motor, self._ctrl, max_tries=3)
            if g_fc != 0:
                unresolved.append(f"夹爪(fault={g_fc})")
        with self._lock:
            self._faults = faults
            self._gripper_fault = g_fc
        if unresolved:
            raise FollowerError(
                f"电机存在未清除故障：{', '.join(unresolved)}，拒绝上使能（请检查电源/机械阻滞）"
            )

        latched_turns: list[int] = []
        latched_targets: list[float] = []
        for i in range(NUM):
            raw_i = float(raws[i])
            logic_i, turns_i = split_turns(raw_i, i)
            motor_cmd = logic_i + 360.0 * turns_i
            if abs(raw_i) > MOTOR_MAX_ABS_DEG or abs(motor_cmd) > MOTOR_MAX_ABS_DEG:
                raise FollowerError(
                    f"J{i + 1} 多圈位置 {raw_i:+.1f}° 超出安全护栏 ±{MOTOR_MAX_ABS_DEG:.0f}°"
                    "（接近 RobStride ±716° 上限），请手动回盘后再上使能"
                )
            latched_turns.append(turns_i)
            latched_targets.append(float(logic_i))

        with self._lock:
            self._turns = latched_turns
            for i, value in enumerate(latched_targets):
                self._targets[i] = value
            # 夹爪先原地保持：使能瞬间不许它跳
            if self._gripper_motor is not None and self._gripper_rad is not None:
                self._targets[6] = self._gripper_rad * DEG
        nonzero = self.turns_nonzero()
        if nonzero:
            desc = "、".join(f"J{j}={t:+d}圈" for j, t in nonzero.items())
            print(f"[follower] ⚠ 多圈偏置：{desc}，请目视确认腕部/夹爪线缆未缠绕", flush=True)
        try:
            self._ctrl.enable_all()
        except Exception as exc:
            raise FollowerError(f"使能失败：{exc}") from exc
        if self._gripper_motor is not None:
            prepare_gripper_motor(self._gripper_motor)
        self._enabled = True
        self._cmd_stamp = time.time()

    def disable(self) -> None:
        self._enabled = False
        self.holding = False
        self.holding_for = 0.0
        self._cmd_stamp = 0.0
        if self._gripper_rad is not None:
            self._targets[6] = self._gripper_rad * DEG
        if self._ctrl is not None:
            try:
                self._ctrl.disable_all()
            except Exception as exc:
                self.last_error = str(exc)

    # ---------------------------------------------------------------- 指令
    def set_targets_deg(self, values: list[float]) -> None:
        """六轴目标（度）。夹爪作为第 7 个值可选一起传。"""
        with self._lock:
            self._cmd_stamp = time.time()
            self.holding = False
            self.holding_for = 0.0
            for i, value in enumerate(values[:NUM]):
                self._targets[i] = clamp(i, value)
            if len(values) > NUM:
                self.set_gripper_deg(values[NUM])

    def positions_deg(self) -> Optional[list[float]]:
        with self._lock:
            if not self._positions:
                return None
            # 超过 0.5s 没更新就当作无效，避免 3D 卡在旧姿态
            if time.time() - self._pos_stamp > FEEDBACK_MAX_AGE_S:
                return None
            return list(self._positions)

    def raw_deg(self) -> Optional[list[float]]:
        """电机原样多圈角（度）；超时或未齐时返回 None。"""
        with self._lock:
            if any(v is None for v in self._raw):
                return None
            if time.time() - self._pos_stamp > FEEDBACK_MAX_AGE_S:
                return None
            return [float(v) for v in self._raw]  # type: ignore[arg-type]

    def turns(self) -> list[int]:
        with self._lock:
            return list(self._turns)

    def turns_nonzero(self) -> dict[int, int]:
        with self._lock:
            return {i + 1: t for i, t in enumerate(self._turns) if t != 0}

    def feedback_ages(self) -> list[float]:
        with self._lock:
            return list(self._feedback_ages)

    def faults(self) -> list[int]:
        with self._lock:
            values = list(self._faults)
        if self._gripper_motor is not None:
            values.append(int(self._gripper_fault))
        return values

    def faults_nonzero(self) -> dict[int, int]:
        return {i + 1: int(fc) for i, fc in enumerate(self.faults()) if int(fc) != 0}

    @property
    def feedback_seq(self) -> int:
        return self._feedback_seq

    @property
    def c_period_p95_ms(self) -> float:
        with self._lock:
            samples = sorted(self._c_period_samples)
        if not samples:
            return 0.0
        idx = min(len(samples) - 1, int(0.95 * (len(samples) - 1)))
        return float(samples[idx])

    @property
    def c_over10_cnt(self) -> int:
        return self._c_over10_cnt

    def torques(self) -> Optional[list[float]]:
        """7 路力矩（Nm）：joint1..6 + 夹爪，和六轴一起画进监控。"""
        with self._lock:
            if not self._torques:
                return None
            values = list(self._torques)
        if self._gripper_motor is not None:
            values.append(float(self._gripper_torque or 0.0))
        return values

    def temps(self) -> Optional[list[float]]:
        with self._lock:
            if not self._temps:
                return None
            values = list(self._temps)
        if self._gripper_motor is not None:
            values.append(float(self._gripper_temp or 0.0))
        return values

    # ---------------------------------------------------------------- 内部
    def _read_once(self) -> None:
        try:
            self._ctrl.poll_feedback_once()
        except Exception as exc:
            self.last_error = str(exc)
            return

        positions: list[Optional[float]] = [None] * NUM
        raws: list[Optional[float]] = [None] * NUM
        turns_list: list[int] = [0] * NUM
        ages: list[float] = [float("inf")] * NUM
        torques: list[float] = [0.0] * NUM
        temps: list[float] = [0.0] * NUM
        faults: list[int] = [0] * NUM
        for index, motor in enumerate(self._motors):
            state, age_s, _ = _read_motor_state(motor)
            if state is None:
                continue
            faults[index] = _read_fault_code(motor, state)
            if age_s is not None:
                ages[index] = age_s
                if age_s > FEEDBACK_MAX_AGE_S:
                    continue
            else:
                ages[index] = 0.0
            raw = float(state.pos) * DEG
            logic, turns = split_turns(raw, index)
            raws[index] = raw
            positions[index] = logic
            turns_list[index] = turns
            torques[index] = float(state.torq)
            temps[index] = float(state.t_mos)
        with self._lock:
            prev_faults = list(self._faults)
            self._faults = faults
            self._feedback_ages = ages
            if all(v is not None for v in positions):
                self._positions = [float(v) for v in positions]  # type: ignore[arg-type]
                self._raw = raws
                if not self._enabled:
                    # 仅在未使能期间跟踪手动整圈偏置；使能后锁存 _turns，避免编码器噪声引起整圈跳变
                    self._turns = turns_list
                self._pos_stamp = time.time()
                self._feedback_seq += 1
            self._torques = torques
            self._temps = temps
        for index, (prev_fc, cur_fc) in enumerate(zip(prev_faults, faults)):
            if prev_fc == 0 and cur_fc != 0:
                print(f"[follower] ⚠ J{index + 1} 检测到电机故障 fault={cur_fc}", flush=True)

        # 夹爪回帧（它是被 _loop 里的 MIT 帧带回来的）
        if self._gripper_motor is not None:
            try:
                state, age_s, _ = _read_motor_state(self._gripper_motor)
            except Exception:
                state, age_s = None, None
            if state is not None:
                g_fc = _read_fault_code(self._gripper_motor, state)
                if self._gripper_fault == 0 and g_fc != 0:
                    print(f"[follower] ⚠ 夹爪电机检测到故障 fault={g_fc}", flush=True)
                self._gripper_fault = g_fc
                self._gripper_age_s = 0.0 if age_s is None else age_s
                if age_s is None or age_s <= FEEDBACK_MAX_AGE_S:
                    self._gripper_rad = float(state.pos)
                    self._gripper_rad_stamp = time.time()
                    self._gripper_torque = float(state.torq)
                    self._gripper_temp = float(state.t_mos)

        # 力矩存图采样点：就在「这一轮反馈真的排空之后」，频率 = 20Hz 的轮询节奏，
        # 和界面节拍无关。异常一律吞掉——存图不许影响控制。
        sink = self.on_torque_sample
        if sink is not None:
            try:
                sink(
                    time.perf_counter(),
                    list(torques),
                    bool(self.gripper_responding),
                    self._gripper_torque,
                )
            except Exception:
                pass

    def _ramp(self, targets: list[float], dt: float, enabled: bool) -> list[float]:
        """把离散目标插成连续轨迹，返回本周期该发的指令角（度）；速度写进 _ramp_v。

        两级：位置一级低通 → 速度；速度再低通一道 → 位置。闭环特征方程
        τ1·τ2·s² + τ1·s + 1 = 0，τ1=40ms、τ2=12ms 时 ζ≈0.9，几乎不过冲。

        注意 `_ramp_v[i]` 就是 **本帧位置增量 / dt**：积分写的是
        `new = _ramped + v*dt`，所以 `(new - prev)/dt` 恒等于 `v`。也就是说写进 MIT
        速度项的前馈，和我们真正命令的位移严格一致（不是另算一遍差分，避免两套数打架）。
        """
        if not (enabled and self._ramp_ready):
            # 未使能，或刚使能的那一帧：**直接对齐**，保证第一帧和以前一模一样。
            # （使能时 enable()/enable_follower_now() 已经把 _targets 钉在当前实际角上了）
            self._ramped = list(targets)
            self._ramp_v = [0.0] * (NUM + 1)
            self._ramp_ready = bool(enabled)
            return self._ramped

        alpha_v = 1.0 - math.exp(-dt / max(VEL_TAU_S, 1e-4))
        for i in range(NUM + 1):
            target = targets[i]
            err = target - self._ramped[i]
            vmax = GRIPPER_RAMP_MAX_DPS if i == NUM else RAMP_MAX_DPS
            vmax = min(vmax, SEND_MAX_DPS)
            want = err / SMOOTH_TAU_S
            want = max(-vmax, min(vmax, want))
            v = self._ramp_v[i] + (want - self._ramp_v[i]) * alpha_v
            v = max(-vmax, min(vmax, v))
            new = self._ramped[i] + v * dt
            if (target - new) * err < 0.0:
                # 越过目标（离散积分才会有的情况）：钉住并清零速度，绝不来回抖
                new = target
                v = 0.0
            self._ramped[i] = new
            self._ramp_v[i] = v
        return self._ramped

    def _send_gripper(
        self, enabled: bool, cmd_deg: Optional[float] = None, vel_dps: float = 0.0
    ) -> None:
        """夹爪必须一直发帧：不使能时用零刚度（能动、不出力），使能后按目标夹。"""
        motor = self._gripper_motor
        if motor is None:
            return
        cfg = self.gripper_cfg
        if enabled and self.gripper_mapped:
            deg = self._targets[6] if cmd_deg is None else cmd_deg
            target = deg / DEG
            kp = float(cfg.get("kp", 8.0))
            kd = float(cfg.get("kd", 1.0))
            vel = vel_dps / DEG
        else:
            # 未使能 / 未标定：零刚度零力矩，电机不锁死，只回状态
            target = self._gripper_rad if self._gripper_rad is not None else 0.0
            kp = 0.0
            kd = 0.0
            vel = 0.0
        try:
            motor.send_mit(target, vel, kp, kd, 0.0)
        except Exception as exc:
            self.last_error = str(exc)

    def _trace_tick(self, dt: float, enabled: bool, cmds: list[float]) -> None:
        """按发送线程节拍录一行诊断数据。只读，任何异常都只停录制、不影响控制。"""
        if self._trace_done:
            return
        try:
            if self._trace_fp is None:
                fp = open(TRACE_PATH, "a", encoding="utf-8", buffering=1 << 16)
                if fp.tell() == 0:
                    fp.write(trace_header())
                self._trace_fp = fp
                print(f"[trace] 开始录制 → {TRACE_PATH}（fast_poll={TRACE_FAST_POLL}）",
                      flush=True)
            if TRACE_FAST_POLL and self._ctrl is not None:
                try:
                    self._ctrl.poll_feedback_once()
                except Exception:
                    pass
            cells = [
                f"{time.perf_counter():.4f}",
                f"{dt * 1000.0:.3f}",
                "1" if enabled else "0",
                "1" if self.holding else "0",
            ]
            for i, motor in enumerate(self._motors):
                state = None
                seq = -1
                try:
                    getter = getattr(motor, "get_state_snapshot", None)
                    snap = getter() if getter is not None else None
                except Exception:
                    snap = None
                if snap is not None:
                    state = snap.state
                    seq = int(getattr(snap, "feedback_sequence", -1))
                else:
                    try:
                        state = motor.get_state()
                    except Exception:
                        state = None
                if state is None:
                    cells += [
                        f"{cmds[i]:.3f}", f"{self._ramp_v[i]:.3f}", "", "", "", str(seq)
                    ]
                else:
                    cells += [
                        f"{cmds[i]:.3f}",
                        f"{self._ramp_v[i]:.3f}",
                        f"{wrap_around(state.pos * DEG, joint_center(i)):.4f}",
                        f"{state.vel * DEG:.3f}",
                        f"{state.torq:.4f}",
                        str(seq),
                    ]
            assert self._trace_fp is not None
            self._trace_fp.write(",".join(cells) + "\n")
            self._trace_n += 1
            if self._trace_n % 100 == 0:
                # 半秒刷一次盘：程序被强杀时最多丢 0.5s 数据
                self._trace_fp.flush()
            if self._trace_n >= TRACE_MAX_ROWS:
                self._trace_fp.flush()
                self._trace_fp.close()
                self._trace_fp = None
                self._trace_done = True
                print(f"[trace] 已写满 {TRACE_MAX_ROWS} 行，录制结束", flush=True)
        except Exception as exc:
            self._trace_done = True
            print(f"[trace] 录制异常，已停止：{exc}", flush=True)
            try:
                if self._trace_fp is not None:
                    self._trace_fp.close()
            except Exception:
                pass
            self._trace_fp = None

    def _loop(self) -> None:
        period = 1.0 / SEND_HZ
        poll_ticks = max(1, int(SEND_HZ / POLL_HZ))
        next_tick = time.perf_counter()
        last_t = next_tick
        poll_countdown = 2
        probe_stamp = 0.0
        first_tick = True
        while not self._stop.is_set():
            next_tick += period
            now_t = time.perf_counter()
            raw_dt_ms = (now_t - last_t) * 1000.0
            dt = min(max(now_t - last_t, 1e-3), 0.05)
            last_t = now_t
            if not first_tick:
                with self._lock:
                    self._c_period_samples.append(raw_dt_ms)
                if raw_dt_ms > 10.0:
                    self._c_over10_cnt += 1
            first_tick = False
            with self._lock:
                enabled = self._enabled
                targets = list(self._targets)
                turns = list(self._turns)
                idle = (time.time() - self._cmd_stamp) if self._cmd_stamp else 0.0
            # 上层断流：不改变目标、不下使能，只是把「保持中」这个状态报上去。
            # 这里刻意不做任何自动动作——保位就是最安全的动作。
            self.holding = bool(enabled and idle > HOLD_AFTER_S)
            self.holding_for = idle if self.holding else 0.0
            cmds = self._ramp(targets, dt, enabled)
            work_t0 = 0.0
            if enabled and self._motors:
                if probe is not None:
                    stamp = self._cmd_stamp
                    probe.tick("C_send_frame")            # 秒表 C：相邻两帧下发的间隔
                    probe.observe_latency(stamp != probe_stamp)   # 秒表 D：主臂→CAN
                    probe_stamp = stamp
                    work_t0 = time.perf_counter()
                try:
                    for i, (motor, cfg) in enumerate(zip(self._motors, MOTORS)):
                        # 位置 + 速度前馈一起发，并加回使能时锁存的整圈偏移（逻辑角 → 电机坐标）
                        motor.send_mit(
                            math.radians((cmds[i] + 360.0 * turns[i]) * SIGNS[i]),
                            math.radians(self._ramp_v[i] * SIGNS[i]),
                            cfg["kp"],
                            cfg["kd"],
                            0.0,
                        )
                except Exception as exc:
                    self.last_error = str(exc)
            elif not enabled and self._motors and (poll_countdown == 2 or poll_ticks == 1):
                # 未使能时按 20 Hz 发零刚度 MIT 帧（kp=kd=tau=0）：不出力、不锁死，仅带回实时多圈角
                try:
                    for motor in self._motors:
                        motor.send_mit(0.0, 0.0, 0.0, 0.0, 0.0)
                except Exception as exc:
                    self.last_error = str(exc)

            self._send_gripper(enabled, cmds[6], self._ramp_v[6])
            if work_t0 and probe is not None:
                # H：这一帧真正花在「打包 + 发 8 个 MIT 帧」上的时间。
                # 它远小于 C 的周期 → 说明 C 掉频是被抢 GIL，不是自己太慢。
                probe.add("H_send_work", (time.perf_counter() - work_t0) * 1000.0)

            # 诊断录制（REBOT_TRACE 没设时整段是空操作；只在使能期间录）
            if enabled and not self._trace_done:
                self._trace_tick(dt, enabled, cmds)

            poll_countdown -= 1
            if poll_countdown <= 0 and self._motors:
                poll_countdown = poll_ticks
                poll_t0 = time.perf_counter() if probe is not None else 0.0
                self._read_once()
                if poll_t0 and probe is not None:
                    # I：20Hz 的反馈排空（CAN 读）本身花多久
                    probe.add("I_feedback_poll", (time.perf_counter() - poll_t0) * 1000.0)

            sleep_for = next_tick - time.perf_counter()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.perf_counter()
