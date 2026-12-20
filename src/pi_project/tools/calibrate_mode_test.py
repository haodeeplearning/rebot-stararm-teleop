"""离线回归测试（不需要硬件）：校准=采零点、全部归零、电流看门狗、模式互锁、掉线保位。

跑法：
    Windows: env\\python310\\python.exe src\\pi_project\\tools\\calibrate_mode_test.py
    Jetson : cd ~/Desktop/reBot_Project/rebot_teleop && ./.venv/bin/python tools/calibrate_mode_test.py
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path

# Windows 控制台默认 GBK，打不出 ✅/⚠ 这类符号；这里强制走 UTF-8
try:
    if (sys.stdout.encoding or "").lower() not in ("utf-8", "utf8"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

ROOT = Path(
    os.environ.get("PI_ROOT")
    or Path(__file__).resolve().parents[1]
)
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("REBOT_NO_GL", "1")

from app.leader import StarArmLeader  # noqa: E402

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
ALL7 = JOINTS + ["joint7_left"]

FAILS: list[str] = []


def check(name: str, ok: bool, detail="") -> None:  # noqa: ANN001
    tail = f"  {detail}" if detail != "" else ""
    print(f"  [{'ok' if ok else 'FAIL'}] {name}{tail}")
    if not ok:
        FAILS.append(name)


# ---------------------------------------------------------------- 1. 目标角归一化
class _FakeManager:
    def __init__(self) -> None:
        self.sent: dict[int, float] = {}

    def set_servo_angle(self, servo_id, angle, **kwargs):  # noqa: ANN001
        self.sent[servo_id] = angle


def test_send_targets_wraps() -> None:
    print("1) send_targets 必须把目标角归一到 (-180,180]（单圈舵机不会多转一圈）")
    leader = object.__new__(StarArmLeader)
    leader._lock = threading.RLock()
    leader.manager = _FakeManager()
    leader.send_targets(
        {
            "joint1": 181.0,
            "joint2": -181.0,
            "joint3": 359.0,
            "joint4": 0.0,
            "joint7_left": 112.7,
        },
        speed_dps=30.0,
    )
    sent = leader.manager.sent
    check("181 -> -179", abs(sent[0] - (-179.0)) < 1e-6, f"got {sent[0]}")
    check("-181 -> 179", abs(sent[1] - 179.0) < 1e-6, f"got {sent[1]}")
    check("359 -> -1", abs(sent[2] - (-1.0)) < 0.01, f"got {sent[2]}")
    check("0 保持", abs(sent[3]) < 1e-6, f"got {sent[3]}")
    check("112.7 保持", abs(sent[6] - 112.7) < 1e-6, f"got {sent[6]}")


# ---------------------------------------------------------------- 假主臂 / 假界面
class _FakeLeader:
    def __init__(self, angles: dict[str, float] | None = None) -> None:
        self.angles = dict(angles or {
            "joint1": 40.0, "joint2": 170.0, "joint3": -170.0, "joint4": 20.0,
            "joint5": -10.0, "joint6": 60.0, "joint7_left": 80.0,
        })
        self.targets: dict[str, float] = {}
        self.sent = 0
        self.enabled = False
        self.damped = False
        self.speed = 0.0

    def enable_torque(self) -> None:
        self.enabled = True
        self.damped = False

    def set_damping(self) -> None:
        self.damped = True
        self.enabled = False

    def hold_current(self, speed_dps: float = 60.0) -> bool:  # noqa: ARG002
        return True

    def send_targets(self, angles, speed_dps: float = 30.0) -> None:  # noqa: ANN001
        self.targets = dict(angles)
        self.speed = speed_dps
        self.sent += 1

    def step(self, dt: float) -> None:
        """按设定速度往目标走，并做 ±180 归一（模拟单圈舵机）。"""
        if not self.targets or not self.enabled:
            return
        for joint, target in self.targets.items():
            cur = self.angles[joint]
            delta = (target - cur + 180.0) % 360.0 - 180.0
            step = max(self.speed, 1.0) * dt
            self.angles[joint] = (cur + max(-step, min(step, delta)) + 180.0) % 360.0 - 180.0


class _FakeReader:
    def __init__(self, leader: _FakeLeader) -> None:
        self.leader = leader
        self.ok = True
        self.stamp = time.perf_counter()
        self.raw = dict(leader.angles)
        self.angles = dict(leader.angles)
        self.monitor = {}
        self.monitor_stamp = 0.0

    def set_hz(self, hz: float) -> None:  # noqa: ARG002
        pass

    def sync(self) -> None:
        self.stamp = time.perf_counter()
        self.raw = dict(self.leader.angles)
        self.angles = dict(self.leader.angles)


class _FakeMapper:
    def __init__(self) -> None:
        self.engaged = False
        self.engaged_at = None

    def reset(self) -> None:
        self.engaged = False

    def disengage(self) -> None:
        self.engaged = False

    def engage(self, leader, follower) -> None:  # noqa: ANN001
        self.engaged = True
        self.engaged_at = (dict(leader), dict(follower))


class _FakeSpin:
    def blockSignals(self, value: bool) -> None:  # noqa: N802
        pass

    def setValue(self, value) -> None:  # noqa: N802
        pass


class _FakeUI:
    """只实现 Calibrator 用到的那几个接口，外加一个「从臂按 °/s 走」的模型。"""

    def __init__(self, reader: _FakeReader, start_deg: float = 20.0) -> None:
        self.reader = reader
        self.mapper = _FakeMapper()
        self.sim_follower = False
        self.sim_enabled = False
        self.calibrated = False
        self.cal_result = ""
        self.powered_calls = 0
        self.follow_engaged = 0
        self.gripper_speed = 50.0
        self.gripper_speed_spin = _FakeSpin()
        self.speeds = {j: 60.0 for j in JOINTS}
        self.speed_spins = {j: _FakeSpin() for j in JOINTS}
        self.follower_cmd = {j: start_deg for j in JOINTS}
        self.follower_target = dict(self.follower_cmd)
        self.user_target = dict(self.follower_cmd)
        self.gripper_cmd = 10.0
        self.gripper_target = 10.0
        self.gripper_user_target = 10.0
        self.zero = {j: 0.0 for j in ALL7}
        self.fzero = {j: 0.0 for j in JOINTS}
        self.fzero["gripper"] = 0.0
        self.walls: set[str] = set()

    # ---- 主窗口提供给 Calibrator 的接口
    def power_follower_on(self, why: str = "") -> str:  # noqa: ARG002
        self.powered_calls += 1
        return ""

    def follower_zero(self, joint: str) -> float:
        return float(self.fzero.get(joint, 0.0))

    def on_follow_engaged(self) -> None:
        self.follow_engaged += 1

    def _leader_angles(self) -> dict[str, float]:
        return dict(self.reader.angles)

    def _leader_raw_angles(self) -> dict[str, float]:
        return dict(self.reader.raw)

    def _leader_current(self, joint: str) -> float:  # noqa: ARG002
        return 0.0

    def leader_zero(self, joint: str) -> float:
        return float(self.zero.get(joint, 0.0))

    def _wall_target(self, joint: str, goal: float) -> float:  # noqa: ARG002
        # 挡住的轴：目标被截断在当前位置，Calibrator 会判「被挡」
        return self.follower_cmd[joint] if joint in self.walls else goal

    # ---- 模拟主窗口每帧的「按 °/s 逼近目标」
    def slew(self, dt: float) -> None:
        for joint in JOINTS:
            step = self.speeds[joint] * dt
            delta = self.follower_target[joint] - self.follower_cmd[joint]
            self.follower_cmd[joint] += max(-step, min(step, delta))
        gstep = self.gripper_speed * dt
        gdelta = self.gripper_target - self.gripper_cmd
        self.gripper_cmd += max(-gstep, min(gstep, gdelta))


def _run_cal(cal, ui, seconds: float, dt: float = 0.02) -> None:  # noqa: ANN001
    """驱动状态机，直到空闲或超时。每帧让从臂（和主臂）各走一步。"""
    t = 0.0
    while t < seconds and cal.active:
        ui.reader.sync()
        ui.slew(dt)
        cal.tick(dt)
        ui.reader.leader.step(dt)
        t += dt


# ---------------------------------------------------------------- 2. 定义初始位置
def test_calibration_captures_pose() -> None:
    print("2) 定义初始位置：采下主臂姿态 → 从臂逐轴摆成同样的姿态 → 接合")
    from app.calibrate import Calibrator

    leader = _FakeLeader()
    reader = _FakeReader(leader)
    ui = _FakeUI(reader, start_deg=20.0)
    pose = {"joint1": 12.0, "joint2": 90.0, "joint3": 30.0,
            "joint4": -8.0, "joint5": -6.0, "joint6": 20.0, "gripper": 40.0}
    ui.fzero = dict(pose)
    cal = Calibrator(ui)

    reason = cal.start(dict(pose, gripper=40.0), 40.0)
    check("start 成功", reason == "", f"reason={reason!r}")
    check("先跑从臂那段", cal.state == "home_follower", f"state={cal.state}")
    check("流程期间速度写死 30°/s", all(ui.speeds[j] == 30.0 for j in JOINTS),
          f"{sorted(set(ui.speeds.values()))}")
    check("没有去动主臂（定义初始位置只采点）", leader.sent == 0, f"sent={leader.sent}")

    _run_cal(cal, ui, 120.0)

    reached = all(abs(ui.follower_cmd[j] - pose[j]) < 0.5 for j in JOINTS)
    check("从臂六轴摆成初始姿态", reached,
          {j: round(ui.follower_cmd[j], 1) for j in JOINTS})
    check("夹爪也到初始开口", abs(ui.gripper_cmd - 40.0) < 0.5, f"{ui.gripper_cmd:.2f}")
    check("流程结束", cal.state == "idle", f"state={cal.state}")
    check("从臂使能由流程自己打开", ui.powered_calls == 1, f"{ui.powered_calls}")
    check("映射已接合", ui.mapper.engaged)
    lead0, fol0 = ui.mapper.engaged_at
    check("零点 = 主臂此刻姿态", all(abs(lead0[j] - leader.angles[j]) < 1e-6 for j in JOINTS),
          {j: round(lead0[j], 1) for j in JOINTS})
    check("从臂零点 = 初始姿态", all(abs(fol0[j] - pose[j]) < 0.5 for j in JOINTS),
          {j: round(fol0[j], 1) for j in JOINTS})
    check("结果写「初始位置已定义」", "初始位置已定义" in ui.cal_result, ui.cal_result)
    check("接合后触发跟随追踪", ui.follow_engaged == 1, f"{ui.follow_engaged}")
    check("速度恢复界面设定", all(ui.speeds[j] == 60.0 for j in JOINTS),
          f"{sorted(set(ui.speeds.values()))}")


def test_calibration_failure() -> None:
    print("3) 定义初始位置失败：某根轴 3 轮都摆不到 → ❌、不接合、从臂保持（不下使能）")
    from app.calibrate import FAIL_TOL, PASSES, Calibrator

    leader = _FakeLeader()
    reader = _FakeReader(leader)
    ui = _FakeUI(reader, start_deg=20.0)
    ui.walls = {"joint2"}          # J2 方向被挡住（3D 预判或真撞）
    target = {"joint1": 0.0, "joint2": 40.0, "joint3": 10.0,
              "joint4": 0.0, "joint5": 0.0, "joint6": 0.0}
    ui.fzero = dict(target, gripper=0.0)
    cal = Calibrator(ui)

    check("start 成功", cal.start(dict(target), 0.0) == "")
    _run_cal(cal, ui, 200.0)

    check("判失败", cal.state == "idle" and "❌" in ui.cal_result, ui.cal_result)
    check("点名 J2", "J2" in ui.cal_result, ui.cal_result)
    check("说了重试轮数", f"{PASSES} 轮" in ui.cal_result, ui.cal_result)
    check("没有接合映射", not ui.mapper.engaged)
    check("从臂没有下使能（不会掉）", "没下使能" in ui.cal_result and "不会掉" in ui.cal_result,
          ui.cal_result)
    check("J2 原地保持", abs(ui.follower_cmd["joint2"] - 20.0) < 0.5,
          f"{ui.follower_cmd['joint2']:.2f}")
    check("别的轴照样摆到目标",
          all(abs(ui.follower_cmd[j] - target[j]) < 0.5 for j in JOINTS if j != "joint2"),
          {j: round(v, 2) for j, v in ui.follower_cmd.items()})
    check("失败阈值没被放宽", FAIL_TOL == 2.0, f"{FAIL_TOL}")


# ---------------------------------------------------------------- 4. 回归初始位置
def test_zero_all() -> None:
    print("4) 回归初始位置：从臂回初始姿态 + 主臂自己回初始位置 + 松手后再接合")
    from app.calibrate import Calibrator

    leader = _FakeLeader({
        "joint1": 40.0, "joint2": 120.0, "joint3": -60.0, "joint4": 20.0,
        "joint5": -10.0, "joint6": 60.0, "joint7_left": 80.0,
    })
    reader = _FakeReader(leader)
    ui = _FakeUI(reader, start_deg=-15.0)
    ui.zero = {"joint1": 5.0, "joint2": 100.0, "joint3": -50.0, "joint4": 10.0,
               "joint5": -5.0, "joint6": 50.0, "joint7_left": 70.0}
    ui.fzero = {"joint1": 5.0, "joint2": 100.0, "joint3": 50.0, "joint4": -10.0,
                "joint5": -5.0, "joint6": 50.0, "gripper": 30.0}
    cal = Calibrator(ui)

    check("start_home 成功", cal.start_home() == "")
    check("kind=home", cal.kind == "home")
    _run_cal(cal, ui, 300.0)

    check("流程结束", cal.state == "idle", f"state={cal.state}")
    check("从臂回到初始姿态",
          all(abs(ui.follower_cmd[j] - ui.fzero[j]) < 0.5 for j in JOINTS),
          {j: round(v, 2) for j, v in ui.follower_cmd.items()})
    reached = {j: abs(leader.angles[j] - ui.zero[j]) for j in ALL7}
    check("主臂回到初始位置", all(v < 2.0 for v in reached.values()),
          {j: round(v, 1) for j, v in reached.items()})
    check("主臂全程 30°/s", abs(leader.speed - 30.0) < 1e-9, f"{leader.speed}")
    check("主臂最后松手回阻尼", leader.damped)
    check("映射已接合", ui.mapper.engaged)
    check("结果写「回归初始位置完成」", "回归初始位置完成" in ui.cal_result, ui.cal_result)


# ---------------------------------------------------------------- 5. 电流看门狗
def test_current_watchdog() -> None:
    print("5) 主臂自己动时电流持续超限 → 中止（不硬顶），并切回手掰阻尼")
    from app.calibrate import LEADER_CUR_ABORT, Calibrator

    leader = _FakeLeader()

    class _Dead(_FakeLeader):
        def step(self, dt: float) -> None:  # noqa: ARG002
            pass  # 一动不动

    dead = _Dead()
    reader = _FakeReader(dead)
    ui = _FakeUI(reader, start_deg=0.0)
    ui.zero = {j: 0.0 for j in ALL7}
    ui.fzero = {j: 0.0 for j in JOINTS}
    ui._leader_current = lambda joint: LEADER_CUR_ABORT + 500.0  # type: ignore[method-assign]
    cal = Calibrator(ui)
    check("start_home 成功", cal.start_home() == "")
    _run_cal(cal, ui, 60.0)
    check("中止了", cal.state in ("abort", "idle") and "中止" in ui.cal_result, ui.cal_result)
    check("结果里点名电流", "电流" in ui.cal_result, ui.cal_result)
    check("中止后主臂回手掰阻尼", dead.damped)


# ---------------------------------------------------------------- 6. 掉线保位
def test_leader_lost_holds() -> None:
    print("6) 主臂掉线/断续 → 从臂冻结保位、不下使能；恢复后不跳")
    from PySide6.QtWidgets import QApplication

    import main as rebot_main

    app = QApplication.instance() or QApplication([])  # noqa: F841

    class _Reader:
        def __init__(self) -> None:
            self.angles = {"joint1": 10.0, "joint2": 20.0, "joint3": -20.0,
                           "joint4": 5.0, "joint5": 4.0, "joint6": 3.0,
                           "joint7_left": 30.0}
            self.raw = dict(self.angles)
            self.monitor = {j: {"current": 120.0} for j in self.angles}
            self.monitor_stamp = time.perf_counter()
            self.stamp = time.perf_counter()
            self.ok = True

        def set_hz(self, hz: float) -> None:
            pass

    window = rebot_main.MainWindow(rebot_main.Model.from_urdf(rebot_main.URDF))
    window.timer.stop()
    window._port_poll.stop()
    window.view = type("View", (), {"update_pose": lambda self, t: None,
                                    "set_alarm": lambda self, a: None})()
    window._set_source(0)                    # 主臂跟随
    window.reader = _Reader()
    window.calibrated = True
    window.sim_follower = True
    window.sim_enabled = True

    disabled: list[str] = []
    window.follower.disable = lambda: disabled.append("disable")   # type: ignore[method-assign]

    for _ in range(3):
        window._on_tick()
    check("跟随已接合", window.mapper.engaged)
    check("模式=跟随", window._mode_now() == "follow", window._mode_now())

    window.reader.angles["joint1"] += 10.0
    window.reader.angles["joint2"] += 5.0
    window.reader.raw = dict(window.reader.angles)
    for _ in range(3):
        window._on_tick()
    frozen = dict(window.follower_target)
    check("跟随时从臂确实跟着动了", abs(frozen["joint1"]) > 1.0,
          {k: round(v, 2) for k, v in frozen.items()})

    window.reader.stamp = time.perf_counter() - 5.0
    window.reader.ok = False
    for _ in range(3):
        window._on_tick()
    check("判定为主臂掉线", window._leader_lost)
    check("映射已断开", not window.mapper.engaged)
    check("从臂目标冻结在最后一条指令", window.follower_target == frozen,
          f"{ {k: round(v, 2) for k, v in window.follower_target.items()} }")
    check("没有自动下使能", not disabled, f"{disabled}")
    status = window.status_label.text()
    check("状态栏说「保持姿势、不会掉」", "保持姿势" in status and "不会掉" in status,
          status.replace("\n", " | ")[:160])

    window.reader.angles = {j: v + 25.0 for j, v in window.reader.angles.items()}
    window.reader.raw = dict(window.reader.angles)
    window.reader.stamp = time.perf_counter()
    window.reader.ok = True
    for _ in range(3):
        window._on_tick()
    check("恢复后重新接合", window.mapper.engaged)
    check("对齐点 = 恢复时的主臂角（不会跳）",
          abs(window.mapper._leader0["joint1"] - window.reader.angles["joint1"]) < 1e-6,
          f"{window.mapper._leader0['joint1']:.2f} vs {window.reader.angles['joint1']:.2f}")
    moved = max(abs(window.follower_target[j] - frozen[j]) for j in frozen)
    check("恢复瞬间从臂目标几乎不动", moved < 1.5, f"max move {moved:.2f}°")

    window.follower.disable()
    check("用户主动下使能才会松", disabled == ["disable"])
    window.reader = None
    window.close()


# ---------------------------------------------------------------- 7. 模式互锁
def test_mode_lock() -> None:
    print("7) 切换模式必须先下使能：跟随中 / 使能中一律拒绝，下使能后放行")
    from PySide6.QtWidgets import QApplication, QMessageBox

    import main as rebot_main

    app = QApplication.instance() or QApplication([])  # noqa: F841

    warns: list[str] = []
    orig_warn = QMessageBox.warning
    orig_ask = QMessageBox.question
    QMessageBox.warning = staticmethod(          # type: ignore[assignment]
        lambda *a, **k: warns.append(str(a[2]) if len(a) > 2 else "") or QMessageBox.StandardButton.Ok
    )
    QMessageBox.question = staticmethod(         # type: ignore[assignment]
        lambda *a, **k: QMessageBox.StandardButton.No
    )

    class _Reader:
        def __init__(self) -> None:
            self.angles = {j: 0.0 for j in ALL7}
            self.raw = dict(self.angles)
            self.monitor = {}
            self.monitor_stamp = 0.0
            self.stamp = time.perf_counter()
            self.ok = True

        def set_hz(self, hz: float) -> None:
            pass

    try:
        window = rebot_main.MainWindow(rebot_main.Model.from_urdf(rebot_main.URDF))
        window.timer.stop()
        window._port_poll.stop()
        window.view = type("View", (), {"update_pose": lambda self, t: None,
                                        "set_alarm": lambda self, a: None})()
        window.reader = _Reader()
        window.follower_mode.setCurrentIndex(0)      # 仿真从臂
        window.sim_follower = True
        window.sim_enabled = True
        window.calibrated = True
        window.mapper.engage(window._leader_angles(), window.follower_cmd)
        window._on_tick()

        check("此刻是跟随模式", window._mode_now() == "follow", window._mode_now())

        warns.clear()
        window._on_calibrate_clicked()
        check("跟随中点「定义初始位置」被拒", not window.cal.active and bool(warns),
              warns[-1] if warns else "(没有提示)")
        check("提示里说了先下使能", "下使能" in (warns[-1] if warns else ""), warns[-1] if warns else "")

        warns.clear()
        window._on_home_clicked()
        check("跟随中点「回归初始位置」被拒", not window.cal.active and bool(warns),
              warns[-1] if warns else "(没有提示)")

        warns.clear()
        window.source_combo.setCurrentIndex(1)
        check("跟随中切「滑块手动」被拒并回退",
              window.source_combo.currentData() == "leader",
              f"now={window.source_combo.currentData()}")

        warns.clear()
        window.follower_mode.setCurrentIndex(1)
        check("使能中切「真机模式」被拒并回退",
              window.follower_mode.currentData() == "sim",
              f"now={window.follower_mode.currentData()}")

        # 下使能 → 互锁放开
        window.sim_enabled = False
        window.calibrated = False
        window.mapper.disengage()
        check("下使能后互锁放开", window._switch_guard("定义初始位置") == "",
              window._switch_guard("定义初始位置"))
        warns.clear()
        window.source_combo.setCurrentIndex(1)
        check("下使能后可以切控制源", window.source_combo.currentData() == "manual",
              f"now={window.source_combo.currentData()}")
        window._set_source(0)

        # 端到端：定义初始位置 → 从臂摆成主臂的姿态 → 自动接合
        import tempfile

        window.leader_zero_file = Path(tempfile.gettempdir()) / "rebot_leader_zero_test.json"
        window.leader_zero_file.unlink(missing_ok=True)
        window._leader_zero = window._load_leader_zero()
        window._follower_zero = window._load_follower_zero(window._leader_zero)
        window.reader.angles = {"joint1": 12.0, "joint2": 12.0, "joint3": -8.0,
                                "joint4": 4.0, "joint5": 3.0, "joint6": 10.0,
                                "joint7_left": 40.0}
        window.reader.raw = dict(window.reader.angles)
        window.reader.stamp = time.perf_counter()
        for j in JOINTS:
            window.follower_cmd[j] = 0.0
            window.follower_target[j] = 0.0
            window.user_target[j] = 0.0
        window.gripper_cmd = window.gripper_target = window.gripper_user_target = 0.0
        expect = window.initial_follower_pose(window.reader.raw)

        reason = window.start_calibration(window._leader_raw_angles())
        check("start_calibration 成功", reason == "", f"reason={reason!r}")
        check("初始位置已落盘", window.leader_zero_file.exists(), str(window.leader_zero_file))
        check("主臂初始位置 = 采样的七轴",
              abs(window.leader_zero("joint2") - 12.0) < 1e-6, f"{window.leader_zero('joint2')}")
        check("从臂初始位置 = 同一姿态",
              all(abs(window.follower_zero(j) - expect[j]) < 1e-6 for j in JOINTS),
              {j: round(window.follower_zero(j), 1) for j in JOINTS})
        t = 0.0
        while t < 200.0 and window.cal.active:
            window.reader.stamp = time.perf_counter()
            window._on_tick()
            t += 0.016
        check("流程跑完", not window.cal.active, f"state={window.cal.state}")
        check("从臂摆成初始姿态",
              all(abs(window.follower_cmd[j] - expect[j]) < 0.5 for j in JOINTS),
              {j: round(v, 1) for j, v in window.follower_cmd.items()})
        check("自动进入跟随模式", window._mode_now() == "follow", window._mode_now())
        check("之后主臂仍是手掰阻尼（不会掉）", not window.cal.leader_holding)
        check("状态栏写「初始位置已定义」", "初始位置已定义" in window.status_label.text(),
              window.status_label.text().replace("\n", " | ")[:160])
        window.leader_zero_file.unlink(missing_ok=True)
        window.reader = None
        window.close()
    finally:
        QMessageBox.warning = orig_warn            # type: ignore[assignment]
        QMessageBox.question = orig_ask            # type: ignore[assignment]


def main() -> int:
    test_send_targets_wraps()
    test_calibration_captures_pose()
    test_calibration_failure()
    test_zero_all()
    test_current_watchdog()
    test_leader_lost_holds()
    test_mode_lock()
    print()
    if FAILS:
        print(f"❌ {len(FAILS)} 项失败：{FAILS}")
        return 1
    print("✅ 全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
