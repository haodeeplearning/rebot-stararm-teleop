"""阶段 31 回归：夹爪舵机不在线时，六轴照常工作（夹爪轴暂停，不是整条链路瘫痪）。

背景：2026-12-07 事故后检修，夹爪舵机（ID 6）被拆下来，于是监控请求只回 126 字节
（6×21）。老代码 `_read_now()` 里 `if angle_monitor is None: return None` 要求 7 轴齐全，
结果**一个夹爪把六轴主臂跟随整个拖死**，程序连"连接"都点不过去。

新规矩：
* 夹爪（第 7 通道）不在线 → 只摘掉它，六轴照常返回；
* 六轴里任何一个不在线 → 整帧仍然无效（老规矩，不动）；
* 映射层：主臂数据里没有 joint7_left 时，夹爪目标原地保持，不许被拉到 0。

纯软件：假串口 + 假 manager，帧格式和真机一致。
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from fashionstar_uart_sdk.uservo import Packet, PacketBuffer  # noqa: E402

from app.mapper import JOINTS, Mapper  # noqa: E402
from starapp.backend import CHANNELS, StarArmBackend  # noqa: E402

FAILS: list[str] = []

MONITOR_CODE = 22


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def monitor_frame(servo_id: int, angle_deg: float) -> bytes:
    params = struct.pack(
        "<BHHHHBih", servo_id, 1200, 100, 50, 25, 0, int(round(angle_deg * 10)), 0
    )
    checksum = Packet.calc_checksum(MONITOR_CODE, params, pkt_type=Packet.PKT_TYPE_RESPONSE)
    return bytes((0x05, 0x1C, MONITOR_CODE, len(params))) + params + bytes((checksum,))


def burst(ids) -> bytes:
    return b"".join(monitor_frame(i, 10.0 + i) for i in ids)


class FakePort:
    def __init__(self, payload: bytes) -> None:
        self.timeout = 0
        self.chunk = 19
        self.payload = b""
        self.queued = payload

    def deliver(self) -> None:
        self.payload = self.queued

    def reset_input_buffer(self) -> None:
        self.payload = b""

    def read(self, n: int) -> bytes:
        if not self.payload:
            return b""
        take = min(n, self.chunk, len(self.payload))
        out, self.payload = self.payload[:take], self.payload[take:]
        return out


class FakeInfo:
    def __init__(self) -> None:
        self.angle_monitor = None
        self.current = 0.0
        self.temp = 25.0
        self.power = 0.0
        self.voltage = 12000.0
        self.status = 0.0
        self.turn = 0.0


class FakeManager:
    CODE_QUERY_SERVO_MONITOR = MONITOR_CODE
    CODE_SYNC_COMMAND = 25

    def __init__(self) -> None:
        self.pkt_buffer = PacketBuffer()
        self.servos = {i: FakeInfo() for i in range(254)}
        self.response_handle_funcs = {MONITOR_CODE: self._on_monitor}
        self.on_send = None

    def send_request(self, code: int, param: bytes) -> None:
        if self.on_send is not None:
            self.on_send()

    def _on_monitor(self, param: bytes) -> None:
        servo_id = param[0]
        angle = struct.unpack("<i", param[10:14])[0] / 10.0
        self.servos[servo_id].angle_monitor = angle


def make(payload: bytes):
    arm = StarArmBackend()
    port = FakePort(payload)
    manager = FakeManager()
    manager.on_send = port.deliver
    arm._serial = port
    arm._manager = manager
    return arm, manager


SERVO_IDS = [c.servo_id for c in CHANNELS]

print("1. 7 个舵机全在（老行为不变）")
arm, _ = make(burst(SERVO_IDS))
pos = arm.read_positions_now(0.012)
check("返回 7 个轴", pos is not None and len(pos) == 7, str(sorted(pos or {})))
check("夹爪在线", arm.gripper_online is True)
check("夹爪角度对得上", abs((pos or {}).get("joint7_left", 0) - 16.0) < 1e-6, f"{(pos or {}).get('joint7_left')}")

print("2. 夹爪不在线（只回 126 字节）")
arm, _ = make(burst(SERVO_IDS[:6]))
pos = arm.read_positions_now(0.012)
check("仍然返回六轴", pos is not None and len(pos) == 6, str(sorted(pos or {})))
check("没有 joint7_left", "joint7_left" not in (pos or {}))
check("夹爪标记为不在线", arm.gripper_online is False)
check("六轴角度正常", pos is not None and abs(pos["joint1"] - 10.0) < 1e-6, f"{(pos or {}).get('joint1')}")

print("3. 六轴里少一个 —— 仍然整帧无效")
arm, _ = make(burst([0, 1, 3, 4, 5, 6]))       # 缺 joint2（ID 1）
pos = arm.read_positions_now(0.012)
check("返回 None", pos is None, str(pos))

print("4. 映射层：没有 joint7_left 时夹爪目标保持")
m = Mapper(max_speed=220.0)
leader = {j: 0.0 for j in JOINTS}
follower = {j: 0.0 for j in JOINTS}
m.engage(leader, follower)
m._gripper = 0.035                              # 假装夹爪正停在 35mm
hold = [
    m.step({**{j: 0.0 for j in JOINTS}, "joint2": v}, 0.01)["gripper"] for v in (1.0, 2.0, 3.0, 4.0)
]
check("夹爪目标原地保持（不被拉到 0）", all(abs(g - 0.035) < 1e-9 for g in hold), f"{[round(g, 4) for g in hold]}")

print("5. 夹爪恢复后能重新跟上")
m.step({**{j: 0.0 for j in JOINTS}, "joint7_left": 0.0}, 0.01)
for _ in range(60):
    out = m.step({**{j: 0.0 for j in JOINTS}, "joint7_left": 0.0}, 0.01)["gripper"]
check("夹爪目标会往 0 走（恢复映射）", out < 0.01, f"{out:.4f}")

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("missing_gripper OK")
