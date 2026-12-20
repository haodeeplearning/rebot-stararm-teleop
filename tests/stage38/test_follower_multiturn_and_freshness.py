"""阶段 38 离线验收：多圈中点折回、锁存圈数、未使能零刚度、真实新鲜度、空反馈拦截。"""

from __future__ import annotations

import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"
os.environ["REBOT_RT_PROC"] = "0"

ROBOT = Path(__file__).resolve().parents[2]
PI = ROBOT / "src" / "pi_project"
sys.path.insert(0, str(PI))

from PySide6.QtWidgets import QApplication  # noqa: E402

import main as rebot_main  # noqa: E402
import unified  # noqa: E402
from app.follower import (  # noqa: E402
    DEG,
    LIMITS,
    MOTOR_MAX_ABS_DEG,
    FollowerError,
    ReBotFollower,
    split_turns,
    wrap_around,
)
from app.model import Model  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


@dataclass
class FakeState:
    pos: float
    vel: float = 0.0
    torq: float = 0.0
    t_mos: float = 26.0
    t_rotor: float = 26.0
    fault_code: int = 0


@dataclass
class FakeSnap:
    state: FakeState
    feedback_age_s: float
    feedback_sequence: int = 1


class FakeMotor:
    def __init__(self, pos_deg: float) -> None:
        self.pos_deg = pos_deg
        self.age_s = 0.01
        self.seq = 1
        self.fault_code = 0
        self.clear_calls = 0
        self.clear_needed = 0
        self.param_writes: list[tuple[int, int]] = []
        self.mit_calls: list[tuple[float, float, float, float, float]] = []
        self.req_calls = 0

    def request_feedback(self) -> None:
        self.req_calls += 1

    def send_mit(self, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        self.mit_calls.append((pos, vel, kp, kd, tau))

    def clear_error(self) -> None:
        self.clear_calls += 1
        if self.clear_needed > 0 and self.clear_calls >= self.clear_needed:
            self.fault_code = 0

    def robstride_write_param_i8(self, param_id: int, value: int) -> None:
        self.param_writes.append((param_id, value))

    def get_state_snapshot(self):
        # 故意不填 fault_code (保持 0)，还原 motorbridge 实测行为
        return FakeSnap(FakeState(pos=math.radians(self.pos_deg)), self.age_s, self.seq)

    def get_state(self):
        return FakeState(pos=math.radians(self.pos_deg), fault_code=self.fault_code)


class FakeCtrl:
    def __init__(self) -> None:
        self.enabled_all = 0
        self.poll_calls = 0

    def poll_feedback_once(self) -> None:
        self.poll_calls += 1

    def enable_all(self) -> None:
        self.enabled_all += 1

    def disable_all(self) -> None:
        pass


# 1. split_turns 边界校验
print("1. split_turns 中点折回（消除 J2/J3 180° 边界跳变）")
l_j2, t_j2 = split_turns(180.1, 1)
check("J2 +180.1° → logic=+180.1°, turns=0", abs(l_j2 - 180.1) < 1e-9 and t_j2 == 0, f"({l_j2}, {t_j2})")
l_j2n, t_j2n = split_turns(-0.2, 1)
check("J2 -0.2° → logic=-0.2°, turns=0", abs(l_j2n + 0.2) < 1e-9 and t_j2n == 0, f"({l_j2n}, {t_j2n})")
l_j6, t_j6 = split_turns(537.78, 5)
check("J6 +537.78° → logic=+177.78°, turns=+1", abs(l_j6 - 177.78) < 1e-9 and t_j6 == 1, f"({l_j6}, {t_j6})")

# 2. 锁存圈数防噪声跳变 + 未使能 20Hz 零刚度回读 + 不调 request_feedback
print("\n2. 未使能零刚度回读 & 使能后锁存圈数")
f = ReBotFollower()
f._ctrl = FakeCtrl()
f._motors = [FakeMotor(p) for p in (0.0, 179.98, 90.0, 0.0, 0.0, 537.78)]
f._connected = True
f._read_once()
check("_read_once 不再调用空操作 request_feedback()", all(m.req_calls == 0 for m in f._motors))
check("J6 未使能读出 turns=+1, logic=+177.78°",
      f.turns()[5] == 1 and abs(f.positions_deg()[5] - 177.78) < 1e-6)

f.enable()
check("enable() 锁存 turns=[0,0,0,0,0,1]", f.turns() == [0, 0, 0, 0, 0, 1], str(f.turns()))
check("enable() J6 原地保持逻辑角=177.78°", abs(f._targets[5] - 177.78) < 1e-6)
# 使能期间编码器噪声把 J2 从 179.98 抖过 180 到 -180.02（或 +270.05），turns 不允许翻转
f._motors[1].pos_deg = 270.1
f._read_once()
check("使能期间 _turns 锁存不被改写", f.turns()[1] == 0, str(f.turns()))
f._enabled = False

# 未使能 _loop 确实发 20Hz 零刚度 MIT 帧
f._motors = [FakeMotor(p) for p in (10.0, 20.0, 30.0, 0.0, 0.0, 359.88)]
f._start_t = time.perf_counter()
import threading
f._stop = threading.Event()
f._thread = threading.Thread(target=f._loop, daemon=True)
f._thread.start()
time.sleep(0.12)
f._stop.set()
f._thread.join(timeout=1.0)
check("未使能时 _loop 给 6 轴发过零刚度 MIT 帧 (kp=kd=tau=0)",
      all(len(m.mit_calls) >= 1 and all(c[2] == 0.0 and c[3] == 0.0 and c[4] == 0.0 for c in m.mit_calls) for m in f._motors),
      f"counts={[len(m.mit_calls) for m in f._motors]}")
check("未使能时 _loop 后 J6 实时追踪到 turns=+1, logic=-0.12°",
      f.turns()[5] == 1 and abs(f.positions_deg()[5] + 0.12) < 1e-6)

# 3. ±680° 安全护栏拦截
print("\n3. ±680° MIT 量程护栏与过期反馈拦截")
f2 = ReBotFollower()
f2._ctrl = FakeCtrl()
f2._motors = [FakeMotor(p) for p in (0.0, 90.0, 90.0, 0.0, 0.0, 700.0)]
f2._connected = True
f2._read_once()
blocked_680 = False
try:
    f2.enable()
except FollowerError:
    blocked_680 = True
check(f"J6=+700° (> ±{MOTOR_MAX_ABS_DEG:.0f}°) 拒绝上使能", blocked_680)

# 4. 过期反馈 (> 0.5s) 拒绝续命与拒绝使能
f3 = ReBotFollower()
f3._ctrl = FakeCtrl()
f3._motors = [FakeMotor(p) for p in (0.0, 90.0, 90.0, 0.0, 0.0, 0.0)]
f3._connected = True
f3._read_once()
check("新鲜反馈时 positions_deg() 有值", f3.positions_deg() is not None)
f3._motors[5].age_s = 0.8
f3._pos_stamp = time.time() - 0.8
f3._read_once()
check("J6 回帧 age=0.8s 时 _read_once 不再给 _pos_stamp 续命", f3.positions_deg() is None)
blocked_stale = False
try:
    f3.enable()
except FollowerError:
    blocked_stale = True
check("无新鲜反馈时 enable() 抛出 FollowerError 拒绝上使能", blocked_stale)

# 5. initial_follower_pose 调用 fit_into & unified._pose_diffs 空反馈拦截
print("\n4. initial_follower_pose fit_into 与 unified._pose_diffs 空反馈拦截")
app = QApplication.instance() or QApplication([])
rebot_model = Model.from_urdf(unified.REBOT_URDF)
star_robot = RobotModel.from_urdf(unified.STAR_URDF)
star_gl = Model.from_urdf(unified.STAR_URDF)
win = unified.UnifiedWindow(rebot_model, star_robot, star_gl)
pose = win.teleop.initial_follower_pose({"joint1": 0.0, "joint2": 90.0, "joint3": 110.0, "joint4": 0.0, "joint5": 0.0, "joint6": 0.0, "joint7_left": 0.0})
check("J3 主臂上报 +110° (物理 -250°) → initial_follower_pose=+177.9° (不再错成 0°)",
      abs(pose["joint3"] - 177.91) < 0.2, str(pose["joint3"]))
diffs_none = win._pose_diffs({"joint1": 0.0}, {"joint1": 0.0}, None, None)
check("unified._pose_diffs(actual=None) 返回非空拦截项", len(diffs_none) >= 1, str(diffs_none))
win.close()

# 6. 故障码检测 (snapshot 遗漏时回落 get_state)、enable 自动清错 (需清 2 次)、硬拦截
print("\n5. J6 fault_code 回落检测、enable() 自动清错与不可清除故障拦截")
f4 = ReBotFollower()
f4._ctrl = FakeCtrl()
f4._motors = [FakeMotor(0.0), FakeMotor(90.0), FakeMotor(90.0), FakeMotor(0.0), FakeMotor(0.0), FakeMotor(15.0)]
f4._connected = True
f4._motors[5].fault_code = 16
f4._motors[5].clear_needed = 2
f4._read_once()
check("snapshot 缺 fault_code 时通过 get_state() 检出 J6 fault=16", f4.faults_nonzero() == {6: 16}, str(f4.faults_nonzero()))

f4.enable()
check("enable() 自动连续清错 2 次并清除 J6 故障", f4._motors[5].clear_calls == 2 and f4.faults_nonzero() == {}, str((f4._motors[5].clear_calls, f4.faults_nonzero())))
check("清错后重设 0x7005=0 MIT 模式且成功使能", (0x7005, 0) in f4._motors[5].param_writes and f4._ctrl.enabled_all == 1)

f5 = ReBotFollower()
f5._ctrl = FakeCtrl()
f5._motors = [FakeMotor(0.0), FakeMotor(90.0), FakeMotor(90.0), FakeMotor(0.0), FakeMotor(0.0), FakeMotor(15.0)]
f5._connected = True
f5._motors[5].fault_code = 16
f5._motors[5].clear_needed = 99  # 不可恢复的故障
f5._read_once()
blocked_fault = False
try:
    f5.enable()
except FollowerError:
    blocked_fault = True
check("顽固故障清不掉时 enable() 抛出 FollowerError 拒绝上使能", blocked_fault and f5._ctrl.enabled_all == 0)

if FAILS:
    print("\nFAIL:", FAILS)
    sys.exit(1)
print("\nALL STAGE38 MULTITURN & FRESHNESS TESTS PASSED!")
