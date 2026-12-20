"""阶段 28 回归：主臂监控回读改成「阻塞读」，不再让 SDK 纯 Python 忙等。

背景（实测，docx/22）：`monitor_update()` 是

    while True:
        bytes_waiting = self.uart.in_waiting        # 纯 Python 自旋

一次回读 6~14ms 里几乎一直在 Python 里打转，占满一个核，而且一直攥着 GIL。
同一份日志按「这一秒 E_max 是否 < 10ms」分堆：

    快堆（11 秒）：C 179.6Hz，C_max 中位 17.3ms，>50ms 的 0 秒
    慢堆（131 秒）：C 121.8Hz，C_max 中位 38.3ms，>50ms 的 9 秒

这个测试盯五件事：
1. 帧长假设成立：一帧 21 字节、7 个舵机 147 字节，和 SDK 的解析器对得上；
2. `_read_burst` 用的是「带超时的 read」（阻塞，释放 GIL），不是逐字节轮询；
3. 请求帧和 SDK `send_sync_servo_monitor` 发出去的字节完全一致；
4. 原始字节喂回 SDK 解析器后，7 帧都被分派；坏校验的帧被丢掉且不炸；
5. `REBOT_MONITOR=sdk` 能退回老路径（A/B 用）。

纯软件：假串口 + 假 manager，不碰真设备，也不改 SDK。
"""

from __future__ import annotations

import struct
import sys
from pathlib import Path

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():                                  # 老脚本那样从固定路径跑
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from fashionstar_uart_sdk.uservo import Packet, PacketBuffer  # noqa: E402

from starapp import backend  # noqa: E402
from starapp.backend import CHANNELS, FRAME_BYTES, SERVO_IDS, StarArmBackend  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


# --------------------------------------------------------------- 造一帧回包
MONITOR_CODE = 22          # CODE_QUERY_SERVO_MONITOR


def monitor_frame(servo_id: int, angle_deg: float = 0.0) -> bytes:
    """按 SDK 的格式造一帧监控回包：05 1c | code | size=16 | 16 字节参数 | 校验和。"""
    params = struct.pack(
        "<BHHHHBih",
        servo_id,
        1200,          # voltage
        100,           # current
        50,            # power
        25,            # temp
        0,             # status
        int(angle_deg * 10),   # angle，单位 0.1°
        0,             # turn
    )
    assert len(params) == 16, len(params)
    checksum = Packet.calc_checksum(MONITOR_CODE, params, pkt_type=Packet.PKT_TYPE_RESPONSE)
    return bytes((0x05, 0x1C, MONITOR_CODE, len(params))) + params + bytes((checksum,))


def burst(ids=None, angle_deg: float = 0.0) -> bytes:
    return b"".join(monitor_frame(i, angle_deg + i) for i in (SERVO_IDS if ids is None else ids))


# ------------------------------------------------------------------- 假设备
class FakePort:
    """假串口：按 chunk 大小吐字节；read(n) 只看 n，不看 timeout（单元测试不需要真等）。

    回包在「请求发出去之后」才就绪，所以用 deliver() 投递——这样
    reset_input_buffer() 清掉的是真正的上一轮残留，不会把这一轮的数据一起清掉。
    """

    def __init__(self, payload: bytes, chunk: int = 19) -> None:
        self.timeout = 0
        self.payload = b""
        self.queued = payload
        self.chunk = chunk
        self.reads: list[tuple[int, float]] = []
        self.flushed = 0

    def deliver(self) -> None:
        self.payload = self.queued

    def reset_input_buffer(self) -> None:
        self.flushed += 1
        self.payload = b""

    def read(self, n: int) -> bytes:
        self.reads.append((n, self.timeout))
        if not self.payload:
            return b""
        take = min(n, self.chunk, len(self.payload))
        out, self.payload = self.payload[:take], self.payload[take:]
        return out


class FakeManager:
    CODE_QUERY_SERVO_MONITOR = MONITOR_CODE
    CODE_SYNC_COMMAND = 25

    def __init__(self) -> None:
        self.pkt_buffer = PacketBuffer()
        self.sent: list[tuple[int, bytes]] = []
        self.payloads: list[bytes] = []
        self.sdk_calls = 0
        self.sdk_timeout = None
        self.on_send = None
        self.response_handle_funcs = {MONITOR_CODE: self._on_monitor}

    def send_request(self, code: int, param: bytes) -> None:
        self.sent.append((code, bytes(param)))
        if self.on_send is not None:
            self.on_send()

    def monitor_update(self, ids, timeout=0.1):
        self.sdk_calls += 1
        self.sdk_timeout = timeout
        return {i: True for i in ids}

    def send_sync_servo_monitor(self, ids, realtime: bool = False):    # 老路径
        # 真 SDK 里它内部会调 monitor_update()（就是那个忙等），这里照着走一遍
        self.monitor_update(ids)
        return {}

    def _on_monitor(self, param_bytes: bytes) -> None:
        self.payloads.append(bytes(param_bytes))


def make_backend(payload: bytes, chunk: int = 19) -> tuple[StarArmBackend, FakePort, FakeManager]:
    arm = StarArmBackend()
    port = FakePort(payload, chunk=chunk)
    manager = FakeManager()
    manager.on_send = port.deliver
    arm._serial = port
    arm._manager = manager
    return arm, port, manager


# ---------------------------------------------------------------- 1. 帧长
print("1. 帧长与协议假设")
frame = monitor_frame(0)
check("一帧 21 字节", len(frame) == FRAME_BYTES == 21, f"FRAME_BYTES={FRAME_BYTES}")
check("Packet.verify 认这帧", Packet.verify(frame, pkt_type=Packet.PKT_TYPE_RESPONSE))
check("7 个舵机 147 字节", len(burst()) == len(CHANNELS) * 21 == 147, f"{len(burst())} 字节")
check("帧头是 05 1c", frame[:2] == b"\x05\x1c")

# ------------------------------------------------- 2. _read_burst 是阻塞读
print("2. _read_burst：带超时的 read，不是逐字节轮询")
arm, port, _ = make_backend(burst())
port.deliver()
got = arm._read_burst(147, 0.02)
check("收齐 147 字节", len(got) == 147, f"{len(got)}")
check("字节内容一致", got == burst())
check("每次 read 都带 >0 的超时（会阻塞在 select 里）", all(t > 0 for _, t in port.reads))
check("read 调用次数很少", len(port.reads) <= 10, f"{len(port.reads)} 次")
check("收齐就停（没多读一次空包）", len(port.reads) == 8, f"{len(port.reads)} 次")
check("读完把 timeout 还原", port.timeout == 0, f"timeout={port.timeout}")

print("3. 只回来一部分（有舵机没应答）")
arm, port, manager = make_backend(burst(ids=SERVO_IDS[:5]))
port.deliver()
partial = arm._read_burst(147, 0.02)
check("拿到 5 帧的量", len(partial) == 5 * 21, f"{len(partial)}")
arm._dispatch_monitor(manager, partial)
check("只分派 5 帧", len(manager.payloads) == 5, f"{len(manager.payloads)}")

# ---------------------------------------------------- 4. 请求帧 + 分派
print("4. _fetch_monitor（blocking 默认模式）")
arm, port, manager = make_backend(burst())
arm._fetch_monitor(manager, 0.012)
expected = struct.pack("<BBB", MONITOR_CODE, 1, len(SERVO_IDS)) + bytes(SERVO_IDS)
check("先清掉上一轮残留", port.flushed == 1, f"flushed={port.flushed}")
check("只发一帧同步命令", len(manager.sent) == 1, f"{len(manager.sent)}")
check("功能码 = 25（同步命令）", manager.sent and manager.sent[0][0] == 25, str(manager.sent[:1]))
check(
    "参数字节和 SDK send_sync_servo_monitor 一致",
    manager.sent and manager.sent[0][1] == expected,
    (manager.sent[0][1].hex() if manager.sent else "-"),
)
check("没走 SDK 忙等", manager.sdk_calls == 0)
check("7 帧都被分派", len(manager.payloads) == 7, f"{len(manager.payloads)}")
check("每帧 16 字节参数", all(len(p) == 16 for p in manager.payloads))

print("5. 坏帧：校验不过就丢，不能让链路炸")
bad = bytearray(burst())
bad[-1] ^= 0xFF                      # 最后一帧的校验和改坏
arm, port, manager = make_backend(bytes(bad))
arm._fetch_monitor(manager, 0.012)
check("只认好帧（6 帧）", len(manager.payloads) == 6, f"{len(manager.payloads)}")
check("缓冲区被清空", not manager.pkt_buffer.has_valid_packet())

print("6. 一个字节都没有：不抛异常、不返回垃圾")
arm, port, manager = make_backend(b"")
arm._fetch_monitor(manager, 0.012)
check("没分派任何帧", not manager.payloads)
check("_read_now 返回 None", arm._read_now(0.012) is None)

# ------------------------------------------------------ 7. 退路：sdk 模式
print("7. REBOT_MONITOR=sdk 退回老路径")
old_mode = backend.MONITOR_MODE
try:
    backend.MONITOR_MODE = "sdk"
    arm, port, manager = make_backend(b"")
    arm._fetch_monitor(manager, 0.012)
    check("调了 send_sync_servo_monitor", manager.sdk_calls == 1)
    check("超时上限照旧传下去", manager.sdk_timeout == 0.012, str(manager.sdk_timeout))
    check("没有自己发请求", not manager.sent)
    check("没有自己去读", not port.reads)
finally:
    backend.MONITOR_MODE = old_mode

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("blocking monitor OK")
