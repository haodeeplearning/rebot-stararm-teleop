"""GUI 侧的 rt_core 代理与生命周期管理（兼容单进程类接口）。"""

from __future__ import annotations

import atexit
import ctypes
import multiprocessing
import threading
import time
from multiprocessing import shared_memory
from typing import Any, Optional

from app.follower import DEG, FollowerError, GRIPPER_DEFAULT, NUM, load_gripper_config
from app.mapper import JOINTS, Mapper
from app.rt_shm import RTSetpoint, RTTelemetry, STAR_JOINTS, SeqLockView
from app.rt_worker import run_rt_worker
from starapp.backend import StarArmError


class RTClient:
    """拉起并管理独立 rt_core 子进程，提供 SeqLock 遥测/指令与线程安全 RPC。"""

    def __init__(self, cfg: dict[str, Any] | None = None) -> None:
        ctx = multiprocessing.get_context("spawn")
        self._telem_shm = shared_memory.SharedMemory(create=True, size=ctypes.sizeof(RTTelemetry))
        self._sp_shm = shared_memory.SharedMemory(create=True, size=ctypes.sizeof(RTSetpoint))
        self._telem_view = SeqLockView(self._telem_shm, RTTelemetry)
        self._sp_view = SeqLockView(self._sp_shm, RTSetpoint)

        # 初始化零状态
        self._telem_view.write(RTTelemetry())
        sp0 = RTSetpoint()
        sp0.gui_heartbeat_ts = time.monotonic()
        sp0.axis_enabled_mask = 0x3F
        sp0.gripper_enabled = 1
        for i in range(6):
            sp0.signs[i] = 1.0
        self._sp_view.write(sp0)

        self._parent_conn, child_conn = ctx.Pipe()
        self._rpc_lock = threading.Lock()
        self._closed = False
        self._proc = ctx.Process(
            target=run_rt_worker,
            name="rebot-rt-core",
            args=(self._telem_shm.name, self._sp_shm.name, child_conn, dict(cfg or {})),
            daemon=True,
        )
        try:
            self._proc.start()
            child_conn.close()
            atexit.register(self.close)

            resp = self.call("ping", timeout=10.0)
            if not resp.get("ok"):
                raise RuntimeError(f"rt_core 子进程启动失败: {resp}")
        except Exception:
            try:
                child_conn.close()
            except Exception:
                pass
            self.close()
            raise

    @property
    def worker_pid(self) -> int:
        return int(self._proc.pid or 0)

    def read_telemetry(self) -> RTTelemetry:
        return self._telem_view.read()  # type: ignore[return-value]

    def write_setpoint(self, sp: RTSetpoint) -> None:
        self._sp_view.write(sp)

    def call(self, op: str, timeout: float = 15.0, **kwargs: Any) -> dict[str, Any]:
        if self._closed:
            return {"ok": False, "error": "rt_core 已关闭"}
        with self._rpc_lock:
            self._parent_conn.send({"op": op, **kwargs})
            if not self._parent_conn.poll(timeout):
                raise TimeoutError(f"rt_core RPC 超时: {op}")
            return dict(self._parent_conn.recv())

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            with self._rpc_lock:
                self._parent_conn.send({"op": "shutdown"})
                self._parent_conn.poll(1.0)
        except Exception:
            pass
        try:
            self._parent_conn.close()
        except Exception:
            pass
        if self._proc.is_alive():
            self._proc.join(timeout=2.5)
            if self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=1.0)
        for shm in (self._telem_shm, self._sp_shm):
            try:
                shm.close()
            except Exception:
                pass
            try:
                shm.unlink()
            except Exception:
                pass


class ProxyFollower:
    """GUI 侧从臂代理：接口与 ReBotFollower 对齐，底层运行在 rt_core。"""

    def __init__(self, client: RTClient) -> None:
        self._client = client
        self.gripper_cfg = load_gripper_config() or dict(GRIPPER_DEFAULT)
        self.on_torque_sample = None
        self.last_error = ""
        self._manual_targets = [0.0] * (NUM + 1)

    def _t(self) -> RTTelemetry:
        return self._client.read_telemetry()

    @property
    def connected(self) -> bool:
        return bool(self._t().follower_connected)

    @property
    def enabled(self) -> bool:
        return bool(self._t().follower_enabled)

    @property
    def holding(self) -> bool:
        return bool(self._t().follower_holding)

    @property
    def holding_for(self) -> float:
        return float(self._t().follower_holding_for)

    @property
    def responding(self) -> int:
        return int(self._t().follower_responding)

    @property
    def gripper_responding(self) -> bool:
        return bool(self._t().gripper_responding)

    @property
    def gripper_mapped(self) -> bool:
        return abs(float(self.gripper_cfg.get("deg_per_mm", 0.0))) > 1e-9

    @property
    def feedback_seq(self) -> int:
        return int(self._t().feedback_seq)

    @property
    def c_period_p95_ms(self) -> float:
        return float(self._t().c_period_p95_ms)

    @property
    def c_over10_cnt(self) -> int:
        return int(self._t().c_over10_cnt)

    def connect(self, channel: str = "can0") -> None:
        resp = self._client.call("connect_follower", channel=channel)
        if not resp.get("ok"):
            raise FollowerError(str(resp.get("error", "连接从臂失败")))
        meta = self._client.call("get_follower_meta")
        if meta.get("ok") and isinstance(meta.get("gripper_cfg"), dict):
            self.gripper_cfg = meta["gripper_cfg"]

    def close(self) -> None:
        try:
            self._client.call("disconnect_follower")
        except Exception:
            pass

    def enable(self) -> None:
        resp = self._client.call("enable_follower")
        if not resp.get("ok"):
            raise FollowerError(str(resp.get("error", "使能失败")))

    def disable(self) -> None:
        resp = self._client.call("disable_follower")
        if not resp.get("ok"):
            self.last_error = str(resp.get("error", ""))

    def set_targets_deg(self, values: list[float]) -> None:
        for i in range(min(len(values), NUM + 1)):
            self._manual_targets[i] = float(values[i])

    def latest_manual_targets(self) -> list[float]:
        return list(self._manual_targets)

    def positions_deg(self) -> Optional[list[float]]:
        t = self._t()
        if not t.follower_pos_valid:
            return None
        return [float(t.follower_pos_logic[i]) for i in range(NUM)]

    def raw_deg(self) -> Optional[list[float]]:
        t = self._t()
        if not t.follower_pos_valid:
            return None
        return [float(t.follower_pos_raw[i]) for i in range(NUM)]

    def turns(self) -> list[int]:
        t = self._t()
        return [int(t.follower_turns[i]) for i in range(NUM)]

    def turns_nonzero(self) -> dict[int, int]:
        t = self._t()
        return {i + 1: int(t.follower_turns[i]) for i in range(NUM) if int(t.follower_turns[i]) != 0}

    def feedback_ages(self) -> list[float]:
        t = self._t()
        return [float(t.follower_ages[i]) for i in range(NUM)]

    def faults(self) -> list[int]:
        t = self._t()
        if not t.follower_connected:
            return [0] * NUM
        n = 7 if t.gripper_responding else NUM
        return [int(t.follower_faults[i]) for i in range(n)]

    def faults_nonzero(self) -> dict[int, int]:
        return {i + 1: fc for i, fc in enumerate(self.faults()) if fc != 0}

    def torques(self) -> Optional[list[float]]:
        t = self._t()
        if not t.follower_connected:
            return None
        vals = [float(t.follower_torques[i]) for i in range(NUM)]
        if t.gripper_responding:
            vals.append(float(t.follower_torques[NUM]))
        return vals

    def temps(self) -> Optional[list[float]]:
        t = self._t()
        if not t.follower_connected:
            return None
        vals = [float(t.follower_temps[i]) for i in range(NUM)]
        if t.gripper_responding:
            vals.append(float(t.follower_temps[NUM]))
        return vals

    def gripper_rad(self) -> Optional[float]:
        t = self._t()
        if not t.gripper_rad_valid:
            return None
        return float(t.gripper_rad)

    def gripper_deg(self) -> Optional[float]:
        rad = self.gripper_rad()
        return None if rad is None else rad * DEG

    def grip_mm(self) -> Optional[float]:
        t = self._t()
        if not t.gripper_mm_valid:
            return None
        return float(t.gripper_mm)

    def mm_to_gripper_deg(self, mm: float) -> float:
        cfg = self.gripper_cfg
        sign = float(cfg.get("sign", 1.0)) or 1.0
        zero = float(cfg.get("deg_at_zero", 0.0))
        deg = zero + sign * float(cfg.get("deg_per_mm", 0.0)) * float(mm)
        lo = float(cfg.get("min_deg", -360.0))
        hi = float(cfg.get("max_deg", 360.0))
        return max(lo, min(hi, deg))

    def set_gripper_mm(self, mm: float) -> None:
        self._manual_targets[6] = self.mm_to_gripper_deg(mm)

    def set_gripper_deg(self, deg: float) -> None:
        cfg = self.gripper_cfg
        lo = float(cfg.get("min_deg", -360.0))
        hi = float(cfg.get("max_deg", 360.0))
        self._manual_targets[6] = max(lo, min(hi, float(deg)))

    def drain_torque_samples(self) -> None:
        sink = self.on_torque_sample
        if sink is None:
            return
        resp = self._client.call("drain_torque")
        for item in resp.get("samples", ()):
            try:
                when, torques6, grip_ok, grip_t = item
                sink(when, torques6, grip_ok, grip_t)
            except Exception:
                pass


class ProxyStarBackend:
    """GUI 侧主臂串口后端代理：接口与 StarArmBackend 对齐。"""

    def __init__(self, client: RTClient) -> None:
        self._client = client
        self._last_error = ""

    def _t(self) -> RTTelemetry:
        return self._client.read_telemetry()

    @property
    def connected(self) -> bool:
        return bool(self._t().leader_connected)

    @property
    def enabled(self) -> bool:
        return bool(self._t().leader_enabled)

    @property
    def gripper_online(self) -> bool:
        return bool(self._t().leader_gripper_online)

    @property
    def last_error(self) -> str:
        return self._last_error

    def connect(self, port: str) -> None:
        resp = self._client.call("connect_leader", port=port)
        if not resp.get("ok"):
            raise StarArmError(str(resp.get("error", "主臂连接失败")))

    def disconnect(self) -> None:
        try:
            self._client.call("disconnect_leader")
        except Exception:
            pass

    def set_damping(self, power: int = 120) -> None:
        resp = self._client.call("set_damping", power=int(power))
        if not resp.get("ok"):
            raise StarArmError(str(resp.get("error", "设置阻尼失败")))

    def enable(self) -> None:
        resp = self._client.call("enable_leader")
        if not resp.get("ok"):
            raise StarArmError(str(resp.get("error", "主臂上使能失败")))

    def disable(self) -> None:
        try:
            self._client.call("disable_leader")
        except Exception as exc:
            self._last_error = str(exc)

    def set_targets_deg(self, targets: dict[str, float]) -> None:
        try:
            self._client.call("set_leader_targets", targets=dict(targets))
        except Exception as exc:
            self._last_error = str(exc)

    def read_positions_deg(self, from_cache: bool = False, timeout: float | None = None) -> dict[str, float] | None:
        if from_cache:
            t = self._t()
            if not t.leader_connected:
                return None
            out = {j: float(t.leader_raw[i]) for i, j in enumerate(STAR_JOINTS)}
            if not t.leader_gripper_online:
                out.pop("joint7_left", None)
            return out
        resp = self._client.call("read_leader_positions", from_cache=False)
        return resp.get("positions") if resp.get("ok") else None

    def read_monitor(self) -> dict[str, dict[str, float]]:
        t = self._t()
        if not t.leader_connected:
            return {}
        out: dict[str, dict[str, float]] = {}
        for i, j in enumerate(STAR_JOINTS):
            if j == "joint7_left" and not t.leader_gripper_online:
                continue
            out[j] = {
                "angle": float(t.leader_raw[i]),
                "current": float(t.leader_currents[i]),
                "temp": float(t.leader_temps[i]),
                "power": float(t.leader_powers[i]),
                "voltage": float(t.leader_voltages[i]),
            }
        return out

    def read_temperatures(self) -> dict[int, float]:
        t = self._t()
        return {i: float(t.leader_temps[i]) for i in range(7)}

    def zero_all(self) -> None:
        resp = self._client.call("zero_leader")
        if not resp.get("ok"):
            raise StarArmError(str(resp.get("error", "标定零点失败")))


class ProxyLeaderReader:
    """GUI 侧回读线程代理：从 SHM 读取最新帧与实测 Hz，自身不启串口线程。"""

    def __init__(self, client: RTClient, hz: float = 100.0) -> None:
        self._client = client
        self.hz = float(hz)
        self.last_error = ""

    def start(self) -> None:
        self.set_hz(self.hz)

    def stop(self) -> None:
        pass

    def join(self, timeout: float | None = None) -> None:
        pass

    def set_hz(self, hz: float) -> None:
        self.hz = float(hz)
        try:
            self._client.call("set_leader_hz", hz=self.hz)
        except Exception as exc:
            self.last_error = str(exc)

    @property
    def rate_hz(self) -> float:
        return float(self._client.read_telemetry().leader_hz_measured)

    def snapshot(self) -> tuple[float, dict[str, float]] | None:
        t = self._client.read_telemetry()
        if not t.leader_connected or t.leader_stamp <= 0.0:
            return None
        angles = {j: float(t.leader_angles[i]) for i, j in enumerate(STAR_JOINTS)}
        if not t.leader_gripper_online:
            angles.pop("joint7_left", None)
        return float(t.leader_stamp), angles


class ProxyMapper:
    """把 Mapper 的接合/断开/符号切换同步到 rt_core 子进程。"""

    def __init__(self, client: RTClient, local: Mapper) -> None:
        self._client = client
        self._local = local

    @property
    def engaged(self) -> bool:
        return bool(self._client.read_telemetry().mapper_engaged)

    @engaged.setter
    def engaged(self, value: bool) -> None:
        self._local.engaged = bool(value)

    def __getattr__(self, name: str):
        return getattr(self._local, name)

    def engage(self, leader: dict[str, float], follower: dict[str, float]) -> None:
        self._local.engage(leader, follower)
        self._client.call("engage_mapper", leader=dict(leader), follower=dict(follower))

    def disengage(self) -> None:
        self._local.disengage()
        try:
            self._client.call("disengage_mapper")
        except Exception:
            pass

    def reset(self) -> None:
        self._local.reset()
        try:
            self._client.call("reset_mapper")
        except Exception:
            pass

    def set_sign(self, joint: str, value: float) -> None:
        self._local.set_sign(joint, value)
        try:
            self._client.call("set_sign", joint=joint, value=float(value))
        except Exception:
            pass
