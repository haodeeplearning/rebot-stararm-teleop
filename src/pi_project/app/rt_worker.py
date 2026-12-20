"""独立实时控制子进程（rt_core）：独占串口回读 A、事件驱动映射 B 与 200Hz CAN 下发 C。

设计目标：
1. 与 Qt/OpenGL GUI 彻底隔离在不同 Python 进程，从根本上消除 GUI 重绘抢占 GIL；
2. 线程 A（LeaderReader）写入新串口帧后通过 Event 立即唤醒线程 B，消除 A→B 平均 5ms 相位滞后；
3. 线程 C（ReBotFollower）保持稳定 200Hz MIT 下发 + 20Hz 反馈排空（含未使能零刚度回读）；
4. GUI 心跳超时 >1.0s 时自动进入 holding 保位（继续按最后目标出力，绝不自动下使能）。
"""

from __future__ import annotations

import ctypes
import math
import os
import sys
import threading
import time
from collections import deque
from multiprocessing import shared_memory
from pathlib import Path
from typing import Any

from app.follower import MOTOR_MAX_ABS_DEG, ReBotFollower, split_turns
from app.mapper import JOINTS, Mapper
from app.rt_shm import FOLLOWER_JOINTS, RTSetpoint, RTTelemetry, STAR_JOINTS, SeqLockView
from starapp.backend import StarArmBackend
from starapp.main_window import LEADER_HZ_CHOICES, LeaderReader, leader_hz


def _try_realtime_tuning(cfg: dict[str, Any]) -> bool:
    """在 Linux 上尝试提升进程 nice 与绑定隔离核；无权限时静默降级。"""
    try:
        sys.setswitchinterval(0.0002)
    except (ValueError, AttributeError):
        pass

    if not sys.platform.startswith("linux"):
        return False

    try:
        os.nice(-10)
    except OSError:
        pass

    cpus_env = str(cfg.get("rt_cpus") or os.environ.get("REBOT_RT_CPUS", "")).strip()
    if cpus_env:
        try:
            cpus = {int(part) for part in cpus_env.split(",") if part.strip()}
            if cpus and hasattr(os, "sched_setaffinity"):
                os.sched_setaffinity(0, cpus)
        except Exception:
            pass
    return True


def _try_pthread_fifo(priority: int) -> bool:
    """Linux 下给当前线程设置 SCHED_FIFO（需要 rtprio 或 CAP_SYS_NICE）。"""
    if not sys.platform.startswith("linux"):
        return False
    try:
        tid = threading.get_native_id()
        os.sched_setscheduler(tid, os.SCHED_FIFO, os.sched_param(int(priority)))
        return True
    except (AttributeError, PermissionError, OSError):
        return False


class RTWorker:
    def __init__(self, telem_shm_name: str, sp_shm_name: str, cmd_conn, cfg: dict[str, Any]) -> None:
        self._telem_shm = shared_memory.SharedMemory(name=telem_shm_name)
        self._sp_shm = shared_memory.SharedMemory(name=sp_shm_name)
        self._telem_view = SeqLockView(self._telem_shm, RTTelemetry)
        self._sp_view = SeqLockView(self._sp_shm, RTSetpoint)
        self._conn = cmd_conn
        self._cfg = dict(cfg)

        self.backend = StarArmBackend()
        self.reader: LeaderReader | None = None
        self.follower = ReBotFollower()
        self.mapper = Mapper(max_speed=300.0)
        signs_file = cfg.get("signs_file")
        if signs_file:
            self.mapper.load_signs(Path(signs_file))

        self._leader_hz = float(cfg.get("leader_hz") or leader_hz())
        self._ready_event = threading.Event()
        self._stop = threading.Event()
        self._lock = threading.RLock()
        self._torque_lock = threading.Lock()
        self._torque_queue: deque[tuple[float, list[float], bool, float | None]] = deque(maxlen=4000)
        self.follower.on_torque_sample = self._on_torque_sample

        self._follower_cmd = {j: 0.0 for j in JOINTS}
        self._gripper_cmd = 0.0
        self._leader_lost = False
        self._gui_watchdog_holding = False
        self._last_teleop_t = time.perf_counter()
        self._rt_sched_ok = False

        self._b_thread = threading.Thread(target=self._teleop_loop, name="rt-teleop-b", daemon=True)

    def _on_torque_sample(
        self, when: float, torques: list[float], grip_ok: bool, grip_torque: float | None
    ) -> None:
        with self._torque_lock:
            self._torque_queue.append((when, list(torques), bool(grip_ok), grip_torque))

    def _start_reader(self) -> None:
        self._stop_reader()
        reader = LeaderReader(self.backend, hz=self._leader_hz, on_snapshot_event=self._ready_event)
        reader.start()
        self.reader = reader

    def _stop_reader(self) -> None:
        reader = self.reader
        self.reader = None
        if reader is None:
            return
        reader.stop()
        try:
            reader.join(timeout=1.5)
        except RuntimeError:
            pass

    def _teleop_loop(self) -> None:
        """线程 B：事件驱动唤醒（消除 5ms 相位差）+ 10ms 兜底检查看门狗与掉线。"""
        if _try_pthread_fifo(35):
            self._rt_sched_ok = True
        while not self._stop.is_set():
            self._ready_event.wait(timeout=0.01)
            self._ready_event.clear()
            if self._stop.is_set():
                break
            now = time.perf_counter()
            dt = min(max(now - self._last_teleop_t, 1e-3), 0.05)
            self._last_teleop_t = now
            try:
                self._teleop_step(dt, now)
            except Exception:
                pass

    def _teleop_step(self, dt: float, now_perf: float) -> None:
        sp: RTSetpoint = self._sp_view.read()  # type: ignore[assignment]
        now_mono = time.monotonic()

        # GUI 心跳看门狗：超过 1.0s 未刷新时冻结当前目标保位，绝不自动下使能
        if self.follower.connected and self.follower.enabled and sp.gui_heartbeat_ts > 0.0:
            if now_mono - sp.gui_heartbeat_ts > 1.0:
                self._gui_watchdog_holding = True
                return
        self._gui_watchdog_holding = False

        # 同步来自 GUI 的符号与偏置（低开销赋值）
        with self.mapper._lock:
            for i, j in enumerate(JOINTS):
                self.mapper.sign[j] = float(sp.signs[i]) if sp.signs[i] != 0.0 else 1.0
                self.mapper.offset[j] = float(sp.offsets[i])

        if sp.control_mode == 2:
            # 手动 / 标定模式：直接透传 GUI 算好的 7 轴目标
            if self.follower.connected and self.follower.enabled:
                vals = [float(sp.manual_targets[i]) for i in range(7)]
                with self._lock:
                    for i, j in enumerate(JOINTS):
                        self._follower_cmd[j] = vals[i]
                    self._gripper_cmd = vals[6]
                self.follower.set_targets_deg(vals)
            return

        if sp.control_mode != 1:
            return

        # 跟随模式（线程 B 主逻辑）
        reader = self.reader
        snap = reader.snapshot() if reader is not None else None
        leader_fresh = False
        leader_angles: dict[str, float] = {}
        if snap is not None:
            stamp, angles = snap
            leader_fresh = (now_perf - stamp) < 0.35
            leader_angles = {j: float(angles[j]) for j in STAR_JOINTS if j in angles}
            if not self.backend.gripper_online:
                leader_angles.pop("joint7_left", None)

        if sp.gtest:
            leader_angles["joint7_left"] = 45.0 + 45.0 * math.sin(2.0 * math.pi * (now_perf % 1.0))
            leader_fresh = True

        if not leader_fresh:
            if not self._leader_lost:
                self._leader_lost = True
            self.mapper.disengage()
        else:
            self._leader_lost = False

        with self._lock:
            if self.mapper.engaged:
                targets = self.mapper.step(leader_angles, dt)
                for i, j in enumerate(JOINTS):
                    if sp.axis_enabled_mask & (1 << i):
                        self._follower_cmd[j] = targets[j]
                if sp.gripper_enabled and ("joint7_left" in leader_angles or sp.gtest):
                    self._gripper_cmd = float(targets.get("gripper", 0.0)) * 1000.0
            if self.follower.connected and self.follower.enabled:
                grip_deg = self.follower.mm_to_gripper_deg(self._gripper_cmd)
                self.follower.set_targets_deg([self._follower_cmd[j] for j in JOINTS] + [grip_deg])

    def _publish_telemetry(self) -> None:
        t = RTTelemetry()
        t.ts_mono = time.monotonic()
        t.worker_pid = os.getpid()
        t.rt_sched_ok = 1 if self._rt_sched_ok else 0

        # 主臂
        t.leader_connected = 1 if self.backend.connected else 0
        t.leader_enabled = 1 if self.backend.enabled else 0
        t.leader_gripper_online = 1 if self.backend.gripper_online else 0
        reader = self.reader
        t.leader_hz_target = float(reader.hz if reader is not None else self._leader_hz)
        t.leader_hz_measured = float(reader.rate_hz if reader is not None else 0.0)
        snap = reader.snapshot() if reader is not None else None
        if snap is not None:
            t.leader_stamp = float(snap[0])
            t.leader_ok = 1 if (time.perf_counter() - snap[0]) < 0.6 else 0
            for i, j in enumerate(STAR_JOINTS):
                t.leader_angles[i] = float(snap[1].get(j, 0.0))
        else:
            t.leader_ok = 0

        mon = self.backend.read_monitor()
        for i, j in enumerate(STAR_JOINTS):
            info = mon.get(j)
            if info:
                t.leader_raw[i] = float(info.get("angle", t.leader_angles[i]))
                t.leader_currents[i] = float(info.get("current", 0.0))
                t.leader_temps[i] = float(info.get("temp", 0.0))
                t.leader_voltages[i] = float(info.get("voltage", 0.0))
                t.leader_powers[i] = float(info.get("power", 0.0))

        # 映射
        t.mapper_engaged = 1 if self.mapper.engaged else 0
        t.leader_lost = 1 if self._leader_lost else 0
        cmask = 0
        gmask = 0
        for i, j in enumerate(JOINTS):
            if j in self.mapper.clamped:
                cmask |= 1 << i
            if j in self.mapper.glitches:
                gmask |= 1 << i
        t.clamped_mask = cmask
        t.glitch_mask = gmask
        with self._lock:
            for i, j in enumerate(JOINTS):
                t.follower_cmd[i] = float(self._follower_cmd[j])
            t.follower_cmd[6] = float(self._gripper_cmd)

        # 从臂
        f = self.follower
        t.follower_connected = 1 if f.connected else 0
        t.follower_enabled = 1 if f.enabled else 0
        t.follower_holding = 1 if (f.holding or self._gui_watchdog_holding) else 0
        t.follower_holding_for = float(f.holding_for)
        t.follower_responding = int(f.responding)
        t.gripper_responding = 1 if f.gripper_responding else 0
        t.gripper_mapped = 1 if f.gripper_mapped else 0

        pos = f.positions_deg() if f.connected else None
        raw = f.raw_deg() if f.connected else None
        turns = f.turns()
        ages = f.feedback_ages()
        if pos is not None and raw is not None:
            t.follower_pos_valid = 1
            for i in range(6):
                t.follower_pos_logic[i] = float(pos[i])
                t.follower_pos_raw[i] = float(raw[i])
                t.follower_turns[i] = int(turns[i])
                t.follower_ages[i] = float(ages[i])
        else:
            t.follower_pos_valid = 0
            for i in range(6):
                t.follower_turns[i] = int(turns[i])
                t.follower_ages[i] = float(ages[i])

        torques = f.torques() if f.connected else None
        if torques:
            for i in range(min(7, len(torques))):
                t.follower_torques[i] = float(torques[i])
        temps = f.temps() if f.connected else None
        if temps:
            for i in range(min(7, len(temps))):
                t.follower_temps[i] = float(temps[i])
        faults = f.faults() if f.connected else None
        for i in range(7):
            val = int(faults[i]) if (faults and i < len(faults)) else 0
            t.follower_faults[i] = min(255, max(0, val))

        grad = f.gripper_rad() if f.connected else None
        if grad is not None:
            t.gripper_rad_valid = 1
            t.gripper_rad = float(grad)
        gmm = f.grip_mm() if f.connected else None
        if gmm is not None:
            t.gripper_mm_valid = 1
            t.gripper_mm = float(gmm)
        t.gripper_age_s = float(getattr(f, "_gripper_age_s", float("inf")))
        t.feedback_seq = int(f.feedback_seq)
        t.c_period_p95_ms = float(f.c_period_p95_ms)
        t.c_over10_cnt = int(f.c_over10_cnt)

        self._telem_view.write(t)

    def _handle_rpc(self, req: dict[str, Any]) -> dict[str, Any]:
        op = req.get("op", "")
        try:
            if op == "ping":
                return {"ok": True, "pid": os.getpid()}
            if op == "connect_leader":
                self.backend.connect(str(req["port"]))
                self._leader_hz = float(req.get("hz", self._leader_hz))
                self._start_reader()
                return {"ok": True}
            if op == "disconnect_leader":
                self._stop_reader()
                self.backend.disconnect()
                return {"ok": True}
            if op == "set_leader_hz":
                hz = float(req["hz"])
                hz = min(max(LEADER_HZ_CHOICES[0], hz), LEADER_HZ_CHOICES[-1])
                self._leader_hz = hz
                if self.reader is not None:
                    self.reader.set_hz(hz)
                return {"ok": True, "hz": hz}
            if op == "set_damping":
                self.backend.set_damping(int(req.get("power", 120)))
                return {"ok": True}
            if op == "enable_leader":
                self.backend.enable()
                return {"ok": True}
            if op == "disable_leader":
                self.backend.disable()
                return {"ok": True}
            if op == "set_leader_targets":
                self.backend.set_targets_deg(dict(req["targets"]))
                return {"ok": True}
            if op == "read_leader_positions":
                pos = self.backend.read_positions_deg(from_cache=bool(req.get("from_cache", False)))
                return {"ok": True, "positions": pos}
            if op == "zero_leader":
                self.backend.zero_all()
                return {"ok": True}
            if op == "connect_follower":
                self.follower.connect(str(req.get("channel", "can0")))
                pos = self.follower.positions_deg()
                if pos:
                    with self._lock:
                        for i, j in enumerate(JOINTS):
                            self._follower_cmd[j] = float(pos[i])
                gmm = self.follower.grip_mm()
                if gmm is not None:
                    with self._lock:
                        self._gripper_cmd = float(gmm)
                return {"ok": True, "responding": self.follower.responding}
            if op == "disconnect_follower":
                self.follower.close()
                return {"ok": True}
            if op == "enable_follower":
                self.follower.enable()
                pos = self.follower.positions_deg()
                if pos:
                    with self._lock:
                        for i, j in enumerate(JOINTS):
                            self._follower_cmd[j] = float(pos[i])
                gmm = self.follower.grip_mm()
                if gmm is not None:
                    with self._lock:
                        self._gripper_cmd = float(gmm)
                return {"ok": True, "turns_nonzero": self.follower.turns_nonzero()}
            if op == "disable_follower":
                self.follower.disable()
                return {"ok": True}
            if op == "set_follower_targets":
                vals = list(req["values"])
                self.follower.set_targets_deg(vals)
                return {"ok": True}
            if op == "set_gripper_mm":
                self.follower.set_gripper_mm(float(req["mm"]))
                return {"ok": True}
            if op == "set_gripper_deg":
                self.follower.set_gripper_deg(float(req["deg"]))
                return {"ok": True}
            if op == "engage_mapper":
                leader = dict(req["leader"])
                follower_cmd = dict(req["follower"])
                with self._lock:
                    for j in JOINTS:
                        self._follower_cmd[j] = float(follower_cmd.get(j, self._follower_cmd[j]))
                    self.mapper.engage(leader, follower_cmd)
                return {"ok": True}
            if op == "disengage_mapper":
                self.mapper.disengage()
                return {"ok": True}
            if op == "reset_mapper":
                self.mapper.reset()
                return {"ok": True}
            if op == "set_sign":
                self.mapper.set_sign(str(req["joint"]), float(req["value"]))
                return {"ok": True}
            if op == "get_follower_meta":
                return {
                    "ok": True,
                    "gripper_cfg": dict(self.follower.gripper_cfg),
                    "last_error": str(self.follower.last_error),
                    "leader_error": str(self.backend.last_error),
                }
            if op == "drain_torque":
                with self._torque_lock:
                    items = list(self._torque_queue)
                    self._torque_queue.clear()
                return {"ok": True, "samples": items}
            if op == "shutdown":
                self._stop.set()
                return {"ok": True}
            return {"ok": False, "error": f"未知 RPC 命令: {op}"}
        except Exception as exc:
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}", "exc_type": type(exc).__name__}

    def run(self) -> None:
        _try_realtime_tuning(self._cfg)
        self._b_thread.start()
        try:
            while not self._stop.is_set():
                if self._conn.poll(0.015):
                    try:
                        req = self._conn.recv()
                    except EOFError:
                        break
                    resp = self._handle_rpc(req)
                    try:
                        self._conn.send(resp)
                    except (EOFError, BrokenPipeError):
                        break
                self._publish_telemetry()
        finally:
            self._stop.set()
            self._ready_event.set()
            self._b_thread.join(timeout=1.5)
            self._stop_reader()
            try:
                self.backend.disconnect()
            except Exception:
                pass
            try:
                self.follower.close()
            except Exception:
                pass
            for shm in (self._telem_shm, self._sp_shm):
                try:
                    shm.close()
                except Exception:
                    pass


def run_rt_worker(telem_shm_name: str, sp_shm_name: str, cmd_conn, cfg: dict[str, Any]) -> None:
    """multiprocessing(spawn) 入口。"""
    worker = RTWorker(telem_shm_name, sp_shm_name, cmd_conn, cfg)
    worker.run()
