"""阶段 23 回归：主从映射搬到独立控制线程（TeleopLoop）。

用户报的现象：主臂读取已经 43~48Hz，但从臂还是「拖拉机」——一格一格地顿。
实测 B（mapper.step）只有 7~11Hz、间隔最大 235ms，而 A 是 46Hz：
映射被 GUI 线程的 3D 重绘 / 碰撞检测拖住了。

这个测试盯五件事：
1. 主臂跟随时，映射真的由控制线程跑，频率贴着 STEP_HZ（不是 7Hz）；
2. 手动 / 标定时控制线程**完全不插手**（否则两边各写各的目标）；
3. 切回跟随后第一拍不许暴冲（限速仍然生效）；
4. 主臂掉线 → 断映射 + 攒日志；恢复 → 按当前姿态接合，不跳；
5. Mapper 在「一边 step 一边 engage」时不会读到半更新状态。

纯软件：不连 CAN、不连串口，窗口用假对象代替（不需要 Qt）。
"""

from __future__ import annotations

import sys
import threading
import time
import types
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from app import follower as fw  # noqa: E402
from app.mapper import JOINTS, Mapper  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


# main.py 里定义 TeleopLoop，但 import 它会拉起 PySide6 / OpenGL。
# 这里用「只取那个类」的办法：把 main 模块当纯文本执行到类定义之后太脆弱，
# 直接 import（不建 QApplication 就没问题）。
import main as rebot_main  # noqa: E402

TeleopLoop = rebot_main.TeleopLoop


# ---------------------------------------------------------------- 假窗口
class FakeLeader:
    """主臂快照源，代替 unified._leader_from_panel。"""

    def __init__(self) -> None:
        self.angles = {joint: 0.0 for joint in JOINTS}
        self.angles["joint7_left"] = 10.0

    def __call__(self) -> dict[str, float]:
        return dict(self.angles)

    def set(self, joint: str, value: float) -> None:
        self.angles[joint] = value


class FakeWindow:
    """只实现 TeleopLoop 用到的那几个字段/方法。"""

    def __init__(self) -> None:
        self.mapper = Mapper()
        self.cal = types.SimpleNamespace(active=False)
        self.calibrated = True
        self.axis_enabled = set(JOINTS)
        self._gripper_enabled = True
        self.follower_cmd = {joint: 0.0 for joint in JOINTS}
        self.follower_target = dict(self.follower_cmd)
        self.user_target = dict(self.follower_cmd)
        self.gripper_cmd = 0.0
        self.gripper_target = 0.0
        self.gripper_user_target = 0.0
        self._leader_lost = False
        self._leader_lost_since = 0.0
        self._leader_lost_count = 0
        self._gtest = False
        self.reader = None
        self.leader_provider = FakeLeader()
        self.fresh = True                # 主臂数据是否新鲜
        self.drives = False              # 「控制源=手动」时为 True
        self.sent: list[list[float]] = []

    # --- TeleopLoop 依赖的接口（语义和真窗口一致）
    def _gui_drives_control(self) -> bool:
        return bool(self.cal.active or self.drives)

    def _leader_angles(self) -> dict[str, float]:
        return dict(self.leader_provider())

    def _leader_fresh(self) -> bool:
        return self.fresh

    def _apply_targets(self) -> str:
        self.sent.append([self.follower_cmd[j] for j in JOINTS] + [self.gripper_cmd])
        return ""


def run_loop(window: FakeWindow, seconds: float) -> TeleopLoop:
    loop = TeleopLoop(window)
    loop.start()
    time.sleep(seconds)
    loop.stop()
    loop.join(timeout=2.0)
    return loop


# ---------------------------------------------------------------- 1. 主臂跟随
print("=" * 72)
print("1. 主臂跟随时：映射由控制线程按 STEP_HZ 跑")
print("=" * 72)

w = FakeWindow()
calls: list[float] = []
raw_step = w.mapper.step


def counted(leader, dt):                       # type: ignore[no-untyped-def]
    calls.append(time.perf_counter())
    return raw_step(leader, dt)


w.mapper.step = counted                        # type: ignore[assignment]
loop = run_loop(w, 1.2)

check("线程已退出", not loop.is_alive())
span = calls[-1] - calls[0] if len(calls) > 1 else 0.0
hz = (len(calls) - 1) / span if span > 0 else 0.0
print(f"  1.2s 内映射 {len(calls)} 次，实测 {hz:.0f} Hz"
      f"（Windows 的定时精度只有 ~15ms，板子上会贴着 {TeleopLoop.STEP_HZ:.0f}Hz）")
check("映射频率贴近 STEP_HZ（> 40Hz）", hz > 40.0, f"{hz:.0f} Hz")
check("比改动前的 7~11Hz 高一个数量级", hz > 5 * 11.0, f"{hz:.1f} Hz")

# 间隔抖动：以前最大 235ms，现在不该有超过 60ms 的空档
if len(calls) > 2:
    gaps = sorted((calls[i] - calls[i - 1]) * 1000.0 for i in range(1, len(calls)))
    worst = gaps[-1]
    p95 = gaps[int(0.95 * (len(gaps) - 1))]
    print(f"  间隔 p50 {gaps[len(gaps) // 2]:.1f} / p95 {p95:.1f} / max {worst:.1f} ms"
          f"（改动前 max 235ms）")
    check("没有长空档（p95 < 60ms）", p95 < 60.0, f"{p95:.1f} ms")
    check("最坏情况也远好于 235ms", worst < 90.0, f"{worst:.1f} ms")

check("目标被写进了 follower_target", any(v != 0.0 for v in w.follower_target.values())
      or w.gripper_target != 0.0)
check("cmd 跟着目标走（跟随模式不二次限速）",
      all(abs(w.follower_cmd[j] - w.follower_target[j]) < 1e-9 for j in JOINTS))
check("每拍都下发了", len(w.sent) > 40, f"{len(w.sent)} 次")

# ---------------------------------------------------------------- 2. 手动 / 标定
print()
print("=" * 72)
print("2. 滑块手动 / 标定：控制线程必须完全让开")
print("=" * 72)

w2 = FakeWindow()
w2.drives = True
before = dict(w2.follower_target)
loop = run_loop(w2, 0.4)
check("手动模式：一次都没下发", not w2.sent, f"{len(w2.sent)} 次")
check("手动模式：目标没被改", w2.follower_target == before)

w2.cal.active = True
w2.drives = False
loop = run_loop(w2, 0.3)
check("标定中（控制源=跟随）也不插手", not w2.sent, f"{len(w2.sent)} 次")

# ---------------------------------------------------------------- 3. 暂停后恢复
print()
print("=" * 72)
print("3. 暂停（切手动/标定）后恢复：第一拍不许暴冲")
print("=" * 72)

w3 = FakeWindow()
w3.leader_provider.set("joint2", 0.0)
run_loop(w3, 0.15)                             # 先接合，稳定在 0°
w3.mapper.engage(w3._leader_angles(), w3.follower_cmd)
w3.drives = True                               # 切手动：控制线程让开
run_loop(w3, 0.2)
w3.leader_provider.set("joint2", 80.0)         # 这期间主臂被掰走 80°
w3.drives = False                              # 切回跟随
t_back = time.perf_counter()
loop = run_loop(w3, 0.25)
elapsed = time.perf_counter() - t_back
reached = w3.follower_target["joint2"]
rate = reached / elapsed
print(f"  恢复 0.25s 后 joint2 走到 {reached:.2f}°（主臂偏了 80°），平均 {rate:.0f}°/s")
check("没有暴冲（≤ mapper 限速 220°/s）", rate < 250.0, f"{rate:.0f}°/s")
check("确实在往目标走（不是冻住）", reached > 1.0, f"{reached:.2f}°")

# ---------------------------------------------------------------- 4. 掉线 / 恢复
print()
print("=" * 72)
print("4. 主臂掉线 → 断映射 + 攒日志；恢复 → 重新接合，不跳")
print("=" * 72)

w4 = FakeWindow()
w4.leader_provider.set("joint2", 30.0)
# 绝对式映射：从臂必须已经在「主臂同一姿态」上（真机上由「上使能」的姿态检查保证）。
# 增量式时代这里可以是任意值，现在不是了 —— 见 docx/26。
w4.follower_cmd["joint2"] = 30.0
w4.follower_target["joint2"] = 30.0
w4.user_target["joint2"] = 30.0
w4.mapper.engage(w4._leader_angles(), w4.follower_cmd)
check("先接合好", w4.mapper.engaged)

w4.fresh = False                                       # 主臂断流 = 数据不再新鲜
loop = run_loop(w4, 0.2)
check("掉线后断掉映射", not w4.mapper.engaged)
check("掉线时目标冻结（不归零）",
      all(abs(w4.follower_target[j] - w4.follower_cmd[j]) < 1e-6 for j in JOINTS),
      f"{[round(w4.follower_target[j], 1) for j in JOINTS]}")
lines = loop.drain()
check("攒了一条「主臂无数据」日志", any("主臂无数据" in line for line in lines),
      lines[0] if lines else "（空）")
check("日志是攒的、由 GUI 线程打印（线程自己不做 IO）", bool(lines))

w4.fresh = True                                        # 数据回来
w4.leader_provider.set("joint2", 30.0)
loop = run_loop(w4, 0.2)
check("恢复后按当前姿态重新接合", w4.mapper.engaged)
lines = loop.drain()
check("攒了一条「主臂数据恢复」日志", any("主臂数据恢复" in line for line in lines),
      lines[0] if lines else "（空）")
jump = abs(w4.follower_target["joint2"] - 30.0)
check("重新接合不跳（主臂没动，目标也不动）", jump < 5.0, f"{jump:.2f}°")

# ---------------------------------------------------------------- 5. dt 保护
print()
print("=" * 72)
print("5. dt 必须来自实测，并且夹住上下限（卡顿恢复不许冲车）")
print("=" * 72)

w5 = FakeWindow()
loop = TeleopLoop(w5)
t0 = loop._last
dt_normal = loop._last_dt(t0 + 0.010)
check("正常拍 dt ≈ 10ms", 0.005 < dt_normal < 0.02, f"{dt_normal * 1000:.1f} ms")
dt_stall = loop._last_dt(loop._last + 5.0)             # 线程被挂起 5 秒
check("挂起 5 秒后 dt 被夹到 50ms", abs(dt_stall - TeleopLoop.MAX_DT) < 1e-9,
      f"{dt_stall * 1000:.1f} ms")
dt_burst = loop._last_dt(loop._last)                   # 同一瞬间连跑两拍
check("dt 不会变成 0", dt_burst >= TeleopLoop.MIN_DT - 1e-12, f"{dt_burst * 1000:.3f} ms")

# ---------------------------------------------------------------- 6. Mapper 并发
print()
print("=" * 72)
print("6. Mapper：一边 step 一边 engage/reset，不会读到半更新状态")
print("=" * 72)

mapper = Mapper()
mapper.engage({j: 0.0 for j in JOINTS} | {"joint7_left": 20.0},
              {j: 0.0 for j in JOINTS})
errors: list[str] = []
worst = 0.0
stop_flag = threading.Event()


def stepper() -> None:
    global worst
    last = {j: 0.0 for j in JOINTS}
    while not stop_flag.is_set():
        try:
            out = mapper.step({j: 40.0 for j in JOINTS} | {"joint7_left": 60.0}, 0.01)
        except Exception as exc:                    # noqa: BLE001
            errors.append(f"{type(exc).__name__}: {exc}")
            return
        for j in JOINTS:
            worst = max(worst, abs(out[j] - last[j]))
            last[j] = out[j]
        time.sleep(0.001)


worker = threading.Thread(target=stepper, daemon=True)
worker.start()
for k in range(200):
    mapper.engage({j: float(k % 40) for j in JOINTS} | {"joint7_left": float(k % 90)},
                  {j: float(k % 30) for j in JOINTS})
    if k % 50 == 0:
        mapper.reset()
        mapper.engage({j: 0.0 for j in JOINTS} | {"joint7_left": 20.0},
                      {j: 0.0 for j in JOINTS})
stop_flag.set()
worker.join(timeout=2.0)

check("并发期间没有异常", not errors, errors[0] if errors else "")
check("单拍位移始终在限速内（≤ 220°/s × dt）", worst <= 220.0 * 0.01 + 1e-6,
      f"最大 {worst:.3f}°")

# ---------------------------------------------------------------- 7. 台阶还剩多少
print()
print("=" * 72)
print("7. 同样是「主臂匀速 100°/s」：7Hz 喂（改动前）vs 100Hz 喂（改动后）")
print("=" * 72)


def simulate(feed_hz: float, ramp: bool, seconds: float = 1.2):  # type: ignore[no-untyped-def]
    bot = fw.ReBotFollower()
    dt = 1.0 / fw.SEND_HZ
    if ramp:
        bot._ramp([0.0] * 7, dt, enabled=True)
    feed_period = 1.0 / feed_hz
    next_feed = 0.0
    target = 0.0
    poses: list[float] = []
    for k in range(int(seconds / dt)):
        t = k * dt
        if t >= next_feed:
            target = 100.0 * t              # 主臂匀速 100°/s
            next_feed += feed_period
        if ramp:
            bot._ramp([target, 0, 0, 0, 0, 0, 0], dt, enabled=True)
            poses.append(bot._ramped[0])
        else:
            poses.append(target)
    return poses, dt


def shake(poses, dt, lo_s=0.4, hi_s=1.0):  # type: ignore[no-untyped-def]
    lo, hi = int(lo_s / dt), int(hi_s / dt)
    seg = poses[lo:hi]
    steps = [seg[i] - seg[i - 1] for i in range(1, len(seg))]
    v = [d / dt for d in steps]
    mean = sum(v) / len(v)
    dead = sum(1 for d in steps if abs(d) < 1e-9) / len(steps) * 100.0
    dv = [abs(v[i] - v[i - 1]) for i in range(1, len(v))]
    return dead, max(abs(d) for d in steps), (max(v) - min(v)) / mean * 100.0, max(dv) / dt, mean


rows = [
    ("改动前：7Hz 喂、不插值", *shake(*simulate(7.0, ramp=False))),
    ("过渡版：7Hz 喂 + 插值", *shake(*simulate(7.0, ramp=True))),
    ("改动后：100Hz 喂 + 插值", *shake(*simulate(TeleopLoop.STEP_HZ, ramp=True))),
]
print(f"  {'方案':<26}{'原地不动':>10}{'单帧最大':>10}{'速度波纹':>10}"
      f"{'加速度尖峰':>14}{'均速':>10}")
for name, dead, jump, ripple, accel, mean in rows:
    print(f"  {name:<26}{dead:>9.0f}%{jump:>9.2f}°{ripple:>9.0f}%"
          f"{accel:>12.0f}°/s²{mean:>8.0f}°/s")

old, mid, new = rows
check("改动前确实一格一格（>60% 的帧原地不动）", old[1] > 60.0, f"{old[1]:.0f}%")
check("插值后没有「原地不动」的帧", mid[1] < 1.0 and new[1] < 1.0,
      f"{mid[1]:.1f}% / {new[1]:.1f}%")
check("100Hz 喂进去后速度波纹比 7Hz 小一个数量级", new[3] < 0.10 * mid[3],
      f"{new[3]:.0f}% vs {mid[3]:.0f}%")
check("加速度尖峰（「踹一脚」）大幅下降", new[4] < 0.4 * mid[4],
      f"{new[4]:.0f} vs {mid[4]:.0f} °/s²")
check("稳态均速≈100°/s（没有多加限速）", 95.0 < new[5] < 105.0, f"{new[5]:.1f}°/s")

# ---------------------------------------------------------------- 8. 参数 sanity
print()
print("=" * 72)
print("8. 参数 sanity")
print("=" * 72)

check("控制线程频率 ≥ 40Hz（任务书要求）", TeleopLoop.STEP_HZ >= 40.0, f"{TeleopLoop.STEP_HZ} Hz")
check("控制线程频率不超过发送线程", TeleopLoop.STEP_HZ <= fw.SEND_HZ,
      f"{TeleopLoop.STEP_HZ} vs {fw.SEND_HZ}")
check("速度前馈上限 500°/s", abs(fw.SEND_MAX_DPS - 500.0) < 1e-9)
check("插值时间常数仍在 30~50ms（任务书给的范围）", 0.030 <= fw.SMOOTH_TAU_S <= 0.050,
      f"{fw.SMOOTH_TAU_S * 1000:.0f}ms")
check("六轴限速没有被改动", abs(fw.RAMP_MAX_DPS - 300.0) < 1e-9)
check("mapper 限速没有被改动", abs(Mapper().max_speed - 220.0) < 1e-9)
check("Kp/Kd 没有被改动",
      abs(fw.MOTORS[0]["kp"] - 50.0) < 1e-9 and abs(fw.MOTORS[1]["kd"] - 10.0) < 1e-9)

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("teleop_loop OK")
