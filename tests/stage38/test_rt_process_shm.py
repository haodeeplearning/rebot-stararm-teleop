"""阶段 38 离线验收：独立实时子进程 rt_core、SeqLock 零撕裂、GUI 心跳看门狗保位、CurrentPlot 性能。"""

from __future__ import annotations

import ctypes
import os
import sys
import threading
import time
from multiprocessing import shared_memory
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROBOT = Path(__file__).resolve().parents[2]
PI = ROBOT / "src" / "pi_project"
sys.path.insert(0, str(PI))

from PySide6.QtGui import QPixmap  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from app.plot import CurrentPlot  # noqa: E402
from app.rt_client import RTClient  # noqa: E402
from app.rt_shm import RTSetpoint, RTTelemetry, SeqLockView  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


if __name__ == "__main__":
    # 1. SeqLock 并发读写零撕裂压测
    print("1. SeqLockView 并发一致性压测")
    shm = shared_memory.SharedMemory(create=True, size=ctypes.sizeof(RTTelemetry))
    try:
        view = SeqLockView(shm, RTTelemetry)
        view.write(RTTelemetry())
        stop = threading.Event()
        torn = 0

        def writer() -> None:
            for k in range(1, 2501):
                obj = RTTelemetry()
                obj.ts_mono = float(k)
                for i in range(6):
                    obj.follower_pos_logic[i] = float(k)
                    obj.follower_turns[i] = k
                view.write(obj)

        t = threading.Thread(target=writer)
        t.start()
        while t.is_alive():
            snap: RTTelemetry = view.read()  # type: ignore[assignment]
            v = snap.ts_mono
            if v > 0 and any(snap.follower_pos_logic[i] != v or snap.follower_turns[i] != int(v) for i in range(6)):
                torn += 1
        t.join()
        check("2500 次高频并发写入下 SeqLock 零撕裂", torn == 0, f"torn={torn}")
    finally:
        shm.close()
        shm.unlink()

    # 2. 真实 rt_core 子进程启动、心跳看门狗、干净退出与共享内存清理
    print("\n2. 真实 spawn rt_core 子进程生命周期与通讯测试")
    client = RTClient({"leader_hz": 100.0})
    telem_name = client._telem_shm.name
    sp_name = client._sp_shm.name
    try:
        resp = client.call("ping")
        check("rt_core 子进程独立 PID 启动并响应 ping", resp.get("ok") and resp.get("pid") != os.getpid(),
              f"gui_pid={os.getpid()} rt_pid={resp.get('pid')}")

        sp = RTSetpoint()
        sp.gui_heartbeat_ts = time.monotonic()
        sp.control_mode = 1
        sp.axis_enabled_mask = 0x3F
        sp.gripper_enabled = 1
        for i in range(6):
            sp.signs[i] = 1.0
        client.write_setpoint(sp)
        time.sleep(0.08)
        telem = client.read_telemetry()
        check("能通过共享内存实时读回 rt_core 遥测时间戳", telem.ts_mono > 0.0 and telem.worker_pid == resp.get("pid"))
    finally:
        client.close()

    # 确认共享内存已 unlink
    leaked = False
    try:
        s = shared_memory.SharedMemory(name=telem_name)
        s.close()
        leaked = True
    except FileNotFoundError:
        pass
    check("RTClient.close() 后共享内存已正确释放/unlink", not leaked)

    # 3. CurrentPlot P0 渲染耗时压测 (7 x 1200 点)
    print("\n3. CurrentPlot P0 包络降采样渲染耗时基准 (7×1200 点)")
    app = QApplication.instance() or QApplication([])
    p = CurrentPlot(unit="Nm", min_max=5.0, signed=True)
    p.resize(700, 170)
    sample = {f"joint{i}": float(i) * 0.3 for i in range(1, 7)}
    sample["gripper"] = 0.2
    for _ in range(1200):
        p.add_sample(sample)
    pm = QPixmap(p.size())
    p.render(pm)
    N = 50
    t0 = time.perf_counter()
    for _ in range(N):
        p.render(pm)
    dt_ms = (time.perf_counter() - t0) * 1000.0 / N
    check(f"CurrentPlot 单帧 render < 2.0 ms (优化前 8.92 ms)", dt_ms < 2.0, f"实际 {dt_ms:.2f} ms/帧")

    # 4. GUI 心跳超时 > 1.0s 看门狗保位测试（不调用 disable）
    print("\n4. GUI 心跳超时看门狗保位（不下使能）")
    from app.rt_worker import RTWorker
    s1 = shared_memory.SharedMemory(create=True, size=ctypes.sizeof(RTTelemetry))
    s2 = shared_memory.SharedMemory(create=True, size=ctypes.sizeof(RTSetpoint))
    try:
        from multiprocessing import Pipe
        pconn, cconn = Pipe()
        w = RTWorker(s1.name, s2.name, cconn, {"leader_hz": 100.0})
        class _FakeF:
            connected = True
            enabled = True
            disabled_called = False
            targets_calls = 0
            def disable(self): self.disabled_called = True
            def set_targets_deg(self, v): self.targets_calls += 1
        ff = _FakeF()
        w.follower = ff  # type: ignore[assignment]
        sp = RTSetpoint()
        sp.control_mode = 2
        sp.gui_heartbeat_ts = time.monotonic() - 1.5
        w._sp_view.write(sp)
        w._teleop_step(0.01, time.perf_counter())
        check("心跳超时 1.5s 时触发 watchdog holding 且绝不调用 disable()",
              w._gui_watchdog_holding and not ff.disabled_called and ff.targets_calls == 0)
        pconn.close()
        cconn.close()
    finally:
        s1.close(); s1.unlink()
        s2.close(); s2.unlink()

    # 5. UnifiedWindow 默认 REBOT_RT_PROC=1 端到端启停
    print("\n5. UnifiedWindow 默认 REBOT_RT_PROC=1 端到端启停")
    import unified
    from app.model import Model
    from starapp.urdf_model import RobotModel
    old_env = os.environ.get("REBOT_RT_PROC")
    os.environ["REBOT_RT_PROC"] = "1"
    try:
        uw = unified.UnifiedWindow(
            Model.from_urdf(unified.REBOT_URDF),
            RobotModel.from_urdf(unified.STAR_URDF),
            Model.from_urdf(unified.STAR_URDF),
        )
        check("UnifiedWindow 成功拉起 rt_client 且接管 follower/backend",
              uw.rt_client is not None and uw.teleop._rt_managed)
        uw._sync_rt_process(False)
        time.sleep(0.05)
        t_uw = uw.rt_client.read_telemetry()
        check("UnifiedWindow 收到独立进程遥测", t_uw.worker_pid == uw.rt_client.worker_pid and t_uw.ts_mono > 0)
        uw.close()
    finally:
        if old_env is None:
            os.environ.pop("REBOT_RT_PROC", None)
        else:
            os.environ["REBOT_RT_PROC"] = old_env

    if FAILS:
        print("\nFAIL:", FAILS)
        sys.exit(1)
    print("\nALL STAGE38 RT SUBPROCESS & PLOT BENCHMARK TESTS PASSED!")
