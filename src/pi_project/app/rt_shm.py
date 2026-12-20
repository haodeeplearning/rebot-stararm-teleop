"""独立实时进程与 GUI 之间的共享内存结构与无锁 SeqLock 原语。"""

from __future__ import annotations

import ctypes
from ctypes import c_double, c_int32, c_uint8, c_uint32, c_uint64
from multiprocessing import shared_memory

STAR_JOINTS = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7_left",
)
FOLLOWER_JOINTS = STAR_JOINTS[:6]


class RTTelemetry(ctypes.Structure):
    """rt_core → GUI 共享内存遥测区（SeqLock 保护，偶数 seq 为一致帧）。"""

    _pack_ = 8
    _fields_ = [
        ("seq", c_uint64),
        ("ts_mono", c_double),
        ("worker_pid", c_int32),
        ("rt_sched_ok", c_uint8),
        # 主臂状态
        ("leader_connected", c_uint8),
        ("leader_enabled", c_uint8),
        ("leader_ok", c_uint8),
        ("leader_gripper_online", c_uint8),
        ("leader_hz_target", c_double),
        ("leader_hz_measured", c_double),
        ("leader_stamp", c_double),
        ("leader_angles", c_double * 7),
        ("leader_raw", c_double * 7),
        ("leader_currents", c_double * 7),
        ("leader_temps", c_double * 7),
        ("leader_voltages", c_double * 7),
        ("leader_powers", c_double * 7),
        # 映射状态
        ("mapper_engaged", c_uint8),
        ("leader_lost", c_uint8),
        ("clamped_mask", c_uint8),
        ("glitch_mask", c_uint8),
        ("follower_cmd", c_double * 7),
        # 从臂状态
        ("follower_connected", c_uint8),
        ("follower_enabled", c_uint8),
        ("follower_holding", c_uint8),
        ("follower_responding", c_uint8),
        ("gripper_responding", c_uint8),
        ("gripper_mapped", c_uint8),
        ("follower_pos_valid", c_uint8),
        ("gripper_rad_valid", c_uint8),
        ("gripper_mm_valid", c_uint8),
        ("follower_holding_for", c_double),
        ("follower_pos_logic", c_double * 6),
        ("follower_pos_raw", c_double * 6),
        ("follower_turns", c_int32 * 6),
        ("follower_ages", c_double * 6),
        ("follower_torques", c_double * 7),
        ("follower_temps", c_double * 7),
        ("follower_faults", c_uint8 * 7),
        ("gripper_rad", c_double),
        ("gripper_mm", c_double),
        ("gripper_age_s", c_double),
        ("feedback_seq", c_uint64),
        ("c_period_p95_ms", c_double),
        ("c_over10_cnt", c_uint32),
    ]


class RTSetpoint(ctypes.Structure):
    """GUI → rt_core 共享内存指令区（SeqLock 保护）。"""

    _pack_ = 8
    _fields_ = [
        ("seq", c_uint64),
        ("gui_heartbeat_ts", c_double),
        # 0 = 空闲/保持，1 = 主臂跟随（rt_core 内线程 B 跑 Mapper），2 = 手动/校准（使用 manual_targets）
        ("control_mode", c_uint8),
        ("axis_enabled_mask", c_uint8),
        ("gripper_enabled", c_uint8),
        ("calibrated", c_uint8),
        ("gtest", c_uint8),
        ("manual_targets", c_double * 7),
        ("signs", c_double * 6),
        ("offsets", c_double * 6),
        ("leader_hz", c_double),
    ]


class SeqLockView:
    """基于偶数版本号的跨进程无锁一致读写器（单写多读）。"""

    def __init__(self, shm: shared_memory.SharedMemory, struct_cls: type[ctypes.Structure]) -> None:
        self._shm = shm
        self._cls = struct_cls
        self._size = ctypes.sizeof(struct_cls)
        if shm.size < self._size:
            raise ValueError(f"共享内存大小不足: {shm.size} < {self._size}")

    @property
    def size(self) -> int:
        return self._size

    def write(self, obj: ctypes.Structure) -> None:
        buf = self._shm.buf
        seq_view = memoryview(buf)[:8].cast("Q")
        cur = int(seq_view[0])
        if cur & 1:
            cur += 1
        seq_view[0] = cur + 1  # 奇数：正在写入
        payload = ctypes.string_at(ctypes.byref(obj), self._size)
        buf[8 : self._size] = payload[8 : self._size]
        seq_view[0] = cur + 2  # 偶数：写入完成

    def read(self, max_retries: int = 64) -> ctypes.Structure:
        buf = self._shm.buf
        seq_view = memoryview(buf)[:8].cast("Q")
        for _ in range(max_retries):
            s1 = int(seq_view[0])
            if s1 & 1:
                continue
            raw = bytes(buf[: self._size])
            s2 = int(seq_view[0])
            if s1 == s2 and not (s2 & 1):
                obj = self._cls.from_buffer_copy(raw)
                obj.seq = s2
                return obj
        # 极端竞争退化：直接返回一次拷贝，保证不阻塞实时循环
        return self._cls.from_buffer_copy(bytes(buf[: self._size]))
