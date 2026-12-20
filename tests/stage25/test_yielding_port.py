"""阶段 25 回归：YieldingPort —— 把舵机 SDK 的忙等变成「让出 GIL 的等待」。

背景（实测）：200Hz 的 CAN 发送线程每帧是一次 ctypes 调用，返回时要重新抢 GIL。
同一份「7 帧/拍、每 5ms 一拍」的节奏，单线程基准 0.087ms，放进程序里却要 3.4ms；
串口偶发 100ms 空档时 CAN 连续 100ms 发不出去 —— 从臂就「掉帧」。
根因是 SDK 的 monitor_update 纯 Python 自旋攥着 GIL。

这个测试盯四件事：
1. 缓冲里「不够一帧」时会等（select），等到新字节立刻返回，返回的是**最新值**；
2. 缓冲里够一帧时**不许等**（不许多花时间）；
3. 其它属性/方法原样转发（SDK 还用到 read/write/close/port…）；
4. 不能 select 的句柄（Windows）退回原样，绝不抛异常。

纯软件：用 pipe 冒充串口，不碰真设备。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from starapp.backend import YieldingPort  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


class FakePort:
    """假装是一根串口：in_waiting 由测试直接摆布。"""

    def __init__(self, fd: int) -> None:
        self._fd = fd
        self.count = 0
        self.reads: list[int] = []
        self.closed = False

    def fileno(self) -> int:
        return self._fd

    @property
    def in_waiting(self) -> int:
        return self.count

    def read(self, n: int) -> bytes:
        self.reads.append(n)
        return b"\x00" * n

    def write(self, data: bytes) -> int:
        return len(data)

    def close(self) -> None:
        self.closed = True

    @property
    def port(self) -> str:
        return "/dev/fake0"


print("=" * 72)
print("1. 够一帧：不许等")
print("=" * 72)

r, w = os.pipe()
fake = FakePort(r)
port = YieldingPort(fake, wait_s=0.05)          # 故意给个很长的等待
fake.count = 147                                 # 7 帧全到齐
t0 = time.perf_counter()
got = port.in_waiting
elapsed_ms = (time.perf_counter() - t0) * 1000.0
check("原样返回字节数", got == 147, str(got))
check("没有白等（< 5ms）", elapsed_ms < 5.0, f"{elapsed_ms:.2f} ms")

print()
print("=" * 72)
print("2. 不够一帧：等，但一有新字节就醒")
print("=" * 72)


class ScriptedYielding(YieldingPort):
    """把「等待」换成本地可复现的版本：等多久、期间发生什么由测试决定。

    真实的 `_yield_gil` 在 Linux 上就是 `select(fd, 0, 0, wait)`，
    语义一致：有数据立刻醒、没数据等到上限。
    """

    def __init__(self, port, wait_s: float, on_wait=None) -> None:
        super().__init__(port, wait_s=wait_s)
        self.on_wait = on_wait
        self.waited = 0

    def _yield_gil(self) -> None:
        self.waited += 1
        if self.on_wait is not None:
            self.on_wait()


fake.count = 10                                  # 只有零头
scripted = ScriptedYielding(fake, 0.05, on_wait=lambda: (time.sleep(0.02), setattr(fake, "count", 21)))
worker = threading.Thread(target=lambda: None, daemon=True)
t0 = time.perf_counter()
worker.start()
got = scripted.in_waiting
elapsed_ms = (time.perf_counter() - t0) * 1000.0
check("等到新数据后才返回最新值", got == 21, str(got))
check("确实是「等到」而不是立刻返回", elapsed_ms >= 15.0, f"{elapsed_ms:.1f} ms")
check("只等了一次（不重复等）", scripted.waited == 1, f"{scripted.waited} 次")

print()
print("=" * 72)
print("3. 没有新数据：等到上限就返回，绝不卡死")
print("=" * 72)

fake.count = 3
t0 = time.perf_counter()
got = ScriptedYielding(fake, 0.03, on_wait=lambda: time.sleep(0.03)).in_waiting
elapsed_ms = (time.perf_counter() - t0) * 1000.0
check("返回原值", got == 3, str(got))
check("等够但不是无限等（15~80ms）", 15.0 <= elapsed_ms <= 80.0, f"{elapsed_ms:.1f} ms")

print()
print("=" * 72)
print("4. 其它属性/方法原样转发")
print("=" * 72)

check("read() 转发到真端口", port.read(19) == b"\x00" * 19 and fake.reads == [19])
check("write() 转发", port.write(b"abc") == 3)
check("port 属性转发", port.port == "/dev/fake0")
check("repr 好认", "YieldingPort" in repr(port), repr(port))
port.close()
check("close() 转发", fake.closed)

print()
print("=" * 72)
print("5. 不能用 select 的句柄（Windows 串口）：退回原样，不抛异常")
print("=" * 72)


class NoFilenoPort:
    count = 5

    @property
    def in_waiting(self) -> int:
        return self.count

    def fileno(self) -> int:
        raise OSError("not supported")


safe = YieldingPort(NoFilenoPort(), wait_s=0.05)
t0 = time.perf_counter()
got = safe.in_waiting
elapsed_ms = (time.perf_counter() - t0) * 1000.0
check("拿不到 fd 也能返回", got == 5, str(got))
check("完全不等（和改动前一样）", elapsed_ms < 2.0, f"{elapsed_ms:.3f} ms")


class BadFdPort(NoFilenoPort):
    def fileno(self) -> int:
        return r                        # 有 fd，但不是 select 能用的东西（管道写端可以，读端才行）


bad = YieldingPort(BadFdPort(), wait_s=0.05)
got = bad.in_waiting
check("select 失败（fd 不对）时也退回原样", got == 5, str(got))

os.close(r)
os.close(w)

print()
print("=" * 72)
print("6. 常量 sanity")
print("=" * 72)

check("等待上限很小（≤5ms，不会拖慢一次回读）", 0.0 < YieldingPort.WAIT_S <= 0.005,
      f"{YieldingPort.WAIT_S * 1000:.1f} ms")
check("帧长 21 字节（和 SDK 的 servo_num*21 一致）", YieldingPort.FRAME_BYTES == 21)

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("yielding_port OK")
