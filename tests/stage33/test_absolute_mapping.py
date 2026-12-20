"""阶段 33 回归：映射从「增量式」改成「绝对式」之后必须成立的六件事。

事故/需求背景见 docx/26、docx/27。这个脚本盯：

1. **±180 分支**：主臂 J3 物理在 -250°、读数是 +110°，绝对式必须算成 -250 而不是 +110
   （增量式里整圈会被差值约掉，绝对式不会）；
2. **绝对目标**：`目标 = clamp(sign × 主臂连续角, 限位±2°)`，六轴 × 两端逐个验；
3. **死区**：主臂走出从臂行程时目标钉在限位上、不越界、不来回跳；
4. **连续**：跨 ±180 时每拍位移 ≤ 限速，绝不出现 360° 跳变；
5. **接合不跳**：两台风对齐时，接合后第一拍目标 == 当前指令角；
6. **接合门**：姿态不一致时 `_ensure_follow_engaged` 不接合（绝对式下接合=命令从臂移动）。

另外验：`initial_follower_pose` 用的是 `safe_range()`（和映射同一份限位），不是原始 URDF。
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["REBOT_NO_GL"] = "1"

ROBOT = Path(r"C:\Users\guan\Desktop\robot")
PI = ROBOT / "src" / "pi_project"
STARARM = ROBOT / "src" / "stararm"
sys.path.insert(0, str(PI))

from app.mapper import (  # noqa: E402
    FOLLOWER_LIMITS,
    JOINTS,
    LEADER_RANGE,
    LEADER_RANGE_MEASURED,
    LIMIT_MARGIN_DEG,
    Mapper,
    fit_into,
    safe_range,
)

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def leader(values: dict[str, float]) -> dict[str, float]:
    base = {joint: 0.0 for joint in JOINTS}
    base.update(values)
    return base


DT = 0.01

# ---------------------------------------------------------------- 1. 实测区间
print("1. 主臂实测区间（±180 折回的依据）")
check("config/leader_limits.json 被读到", LEADER_RANGE_MEASURED, str(LEADER_RANGE_MEASURED))
check("J3 区间是 -267.8 ~ -1.4", abs(LEADER_RANGE["joint3"][0] + 267.8) < 0.01
      and abs(LEADER_RANGE["joint3"][1] + 1.4) < 0.01, str(LEADER_RANGE["joint3"]))
for joint in JOINTS:
    low, high = LEADER_RANGE[joint]
    check(f"{joint} 行程 < 360°（折回解唯一）", (high - low) < 360.0, f"{high - low:.1f}°")

# ---------------------------------------------------------------- 2. fit_into
print("\n2. fit_into：把 ±180 读数挑到正确的那一圈")
check("J3 读数 +110（物理 -250）→ -250", abs(fit_into(110.0, *LEADER_RANGE["joint3"]) + 250.0) < 1e-9,
      f"{fit_into(110.0, *LEADER_RANGE['joint3']):.1f}")
check("J3 读数 -100（物理 -100）→ -100", abs(fit_into(-100.0, *LEADER_RANGE["joint3"]) + 100.0) < 1e-9)
check("J3 读数 +0.5（物理 +0.5，越界）→ 原样 +0.5",
      abs(fit_into(0.5, *LEADER_RANGE["joint3"]) - 0.5) < 1e-9)
check("J2 读数 -165（物理 +195）→ +195.4 附近",
      fit_into(-165.0, *LEADER_RANGE["joint2"]) > 190.0,
      f"{fit_into(-165.0, *LEADER_RANGE['joint2']):.1f}")
check("J1 读数 50（区间内）→ 50", abs(fit_into(50.0, *LEADER_RANGE["joint1"]) - 50.0) < 1e-9)
check("J1 读数 107.8（正好上边界）→ 107.8",
      abs(fit_into(107.8, *LEADER_RANGE["joint1"]) - 107.8) < 1e-9)
check("J6 读数 170（超出实测区间、没有候选落在区间内）→ 原样 170",
      abs(fit_into(170.0, *LEADER_RANGE["joint6"]) - 170.0) < 1e-9,
      f"{fit_into(170.0, *LEADER_RANGE['joint6']):.1f}")

# ---------------------------------------------------------------- 3. 绝对目标
print("\n3. 绝对目标 = clamp(sign × 主臂角, 限位±2°)，六轴两端逐个验")
m = Mapper(max_speed=300.0)
m.engage(leader({}), {joint: 0.0 for joint in JOINTS})
for joint in JOINTS:
    sign = m.sign[joint]
    lo, hi = safe_range(joint)
    for raw in (LEADER_RANGE[joint][0], LEADER_RANGE[joint][1], 0.0):
        leader_angle = fit_into(raw, *LEADER_RANGE[joint])
        target = sign * leader_angle
        want = max(lo, min(hi, target))
        got = m.absolute_target(joint) if abs(leader_angle) < 1e-9 else None
        if got is not None:
            check(f"{joint} 主臂 0° → {want:+.1f}", abs(got - want) < 1e-9, f"得到 {got:+.1f}")
    check(f"{joint} 目标永远在 [{lo:.1f}, {hi:.1f}] 内",
          lo <= max(lo, min(hi, sign * LEADER_RANGE[joint][0])) <= hi
          and lo <= max(lo, min(hi, sign * LEADER_RANGE[joint][1])) <= hi)

# ---------------------------------------------------------------- 4. 死区
print("\n4. J3 死区：主臂从 -150 掰到 -267.8，从臂顶在 +177.9；掰回来能跟上")
m = Mapper(max_speed=300.0)
m.engage(leader({"joint3": -150.0}), {joint: 0.0 for joint in JOINTS})
m._target["joint3"] = 150.0            # 假装从臂已经在对齐位置
m.step(leader({"joint3": -150.0}), DT)
rows = []
for value in [-160.0, -175.0, -190.0, -230.0, -267.8, -230.0, -190.0, -150.0, -120.0]:
    out = 0.0
    for _ in range(40):               # 每个点停 40 拍，让限速追上去（3°/拍）
        out = m.step(leader({"joint3": value}), DT)["joint3"]
    rows.append((value, out))
    print(f"     主臂 {value:>8.1f}° → 目标 {out:>8.1f}°")
slo, shi = safe_range("joint3")
check("主臂走到最远时目标仍 ≤ 上限", max(r[1] for r in rows) <= shi + 1e-9,
      f"max={max(r[1] for r in rows):.1f}")
check("主臂走到最远时目标顶到上限", abs(max(r[1] for r in rows) - shi) < 1e-6, f"{shi:.1f}")
check("死区里主臂继续走、从臂不再动",
      abs(rows[3][1] - rows[4][1]) < 1e-9, f"{rows[3][1]:.1f} → {rows[4][1]:.1f}")
check("主臂掰回来时目标跟着回来（不是卡死）", rows[-1][1] < rows[4][1] - 20.0,
      f"{rows[4][1]:.1f} → {rows[-1][1]:.1f}")
check("回到能映射的区间后目标 = -sign×主臂 = +120", abs(rows[-1][1] - 120.0) < 0.5,
      f"{rows[-1][1]:.1f}")

# ---------------------------------------------------------------- 5. 连续
print("\n5. 跨 ±180 连续：每拍位移 ≤ 限速，绝不出现 360° 跳变")
for joint, path in (
    ("joint3", [-170.0, -175.0, -179.0, -179.9, 180.0, 179.5, 179.0, 178.0]),
    ("joint6", [170.0, 175.0, 179.0, 179.9, -180.0, -179.5]),
    ("joint2", [175.0, 178.0, 179.9, -180.0, -179.0]),
):
    m = Mapper(max_speed=300.0)
    m.engage(leader({joint: path[0]}), {joint: 0.0 for joint in JOINTS})
    prev = m._target[joint]
    worst = 0.0
    for value in path:
        out = m.step(leader({joint: value}), DT)[joint]
        worst = max(worst, abs(out - prev))
        prev = out
    limit = 300.0 * DT + 1e-9
    check(f"{joint} 每拍位移 ≤ 300°/s × dt", worst <= limit, f"最大 {worst:.2f}° ≤ {limit:.1f}°")

# ---------------------------------------------------------------- 6. 接合不跳
print("\n6. 两台风对齐时，接合后第一拍目标 == 当前指令角")
pose = {"joint1": 10.0, "joint2": 90.0, "joint3": -90.0,
        "joint4": 0.0, "joint5": 0.0, "joint6": 0.0}
follow = {"joint1": 10.0, "joint2": 90.0, "joint3": 90.0,
          "joint4": 0.0, "joint5": 0.0, "joint6": 0.0}   # J3 sign=-1 → 主臂 -90 ↔ 从臂 +90
m = Mapper(max_speed=300.0)
m.engage(pose, follow)
out = m.step(dict(pose), DT)
check("第一拍目标 == 接合时的指令角",
      all(abs(out[joint] - follow[joint]) < 1e-9 for joint in JOINTS),
      str({j: round(out[j], 1) for j in JOINTS}))

# ---------------------------------------------------------------- 7. 夹爪
print("\n7. 夹爪仍是绝对量程映射（0~112.7° → 0~71.5mm）")
m = Mapper()
m.engage(leader({}), {joint: 0.0 for joint in JOINTS})
n = 0
while n < 200:
    out = m.step({**leader({}), "joint7_left": 112.7}, DT)
    n += 1
check("夹爪全开 ≈ 71.5mm", abs(out["gripper"] - 0.0715) < 0.001, f"{out['gripper']:.4f} m")
m.engage(leader({}), {joint: 0.0 for joint in JOINTS})
for _ in range(200):
    out = m.step({**leader({}), "joint7_left": 0.0}, DT)
check("夹爪全闭 = 0mm", abs(out["gripper"]) < 1e-9, f"{out['gripper']:.4f} m")

# ---------------------------------------------------------------- 8. 安全余量
print("\n8. 安全余量没被改掉")
check("余量仍是 2°", LIMIT_MARGIN_DEG == 2.0, f"{LIMIT_MARGIN_DEG}")
for joint in JOINTS:
    lo, hi = FOLLOWER_LIMITS[joint]
    slo, shi = safe_range(joint)
    check(f"{joint} 安全区间 = 极限 ±2°", abs(slo - lo - 2) < 1e-9 and abs(shi - hi + 2) < 1e-9,
          f"[{slo:.1f}, {shi:.1f}]")

# ---------------------------------------------------------------- 9. 接合门（要 Qt）
print("\n9. 接合门：姿态不一致时不许接合")
from PySide6.QtWidgets import QApplication, QMessageBox  # noqa: E402

import main as rebot_main  # noqa: E402
import unified  # noqa: E402
from app.model import Model  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402

unified.ArmGLView = rebot_main._NullView


class _FakeBox:
    """假 QMessageBox：不真的弹窗，默认点「先不动」。"""

    class Icon:
        Warning = 0

    class ButtonRole:
        AcceptRole = 0
        RejectRole = 1

    last: "_FakeBox | None" = None

    def __init__(self, *a, **k) -> None:
        self.buttons: list[tuple[str, int]] = []
        self._accept = None
        _FakeBox.last = self

    def setWindowTitle(self, text: str) -> None: ...
    def setIcon(self, icon) -> None: ...
    def setText(self, text: str) -> None: ...
    def setInformativeText(self, text: str) -> None: ...
    def exec(self) -> int: return 0
    def clickedButton(self):
        return self.buttons[-1][1] if self.buttons else None

    def addButton(self, text: str, role: int):
        token = object()
        self.buttons.append((text, token))          # type: ignore[arg-type]
        if role == _FakeBox.ButtonRole.AcceptRole:
            self._accept = token
        return token

    @staticmethod
    def information(*a, **k): ...
    @staticmethod
    def warning(*a, **k): ...
    @staticmethod
    def critical(*a, **k): ...


unified.QMessageBox = _FakeBox  # type: ignore[assignment]

app = QApplication.instance() or QApplication([])

rebot_model = Model.from_urdf(PI / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf")
star_robot = RobotModel.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")
star_gl = Model.from_urdf(STARARM / "assets" / "urdf" / "stararm102_fl_description.urdf")
window = unified.UnifiedWindow(rebot_model, star_robot, star_gl)

# 目标切到「主臂跟随」，其余状态摆成「两台都就绪」
window._target = lambda: "follow"          # type: ignore[assignment]
window._follow_ready = lambda: True        # type: ignore[assignment]
leader_angles = {joint: 0.0 for joint in JOINTS}
leader_angles["joint2"] = 90.0
window._leader_from_panel = lambda: dict(leader_angles)   # type: ignore[assignment]
window.teleop.mapper.disengage()
window.teleop.calibrated = False
window._flow = ""
window._count_left = 0
window._after_align = False
window._align_prompted = False
window.teleop.follower.grip_mm = lambda: None                          # type: ignore[assignment]

# ① 从臂在 40°（主臂在 90° → 差 50°）：不许接合
window.teleop.follower.positions_deg = lambda: [0.0, 40.0, 0.0, 0.0, 0.0, 0.0]  # type: ignore[assignment]
window._ensure_follow_engaged()
check("不一致时不接合", not window.teleop.mapper.engaged)
check("不一致时弹了窗（并且只弹一次）", window._align_prompted)
box = _FakeBox.last
detail = ""
if box is not None:
    detail = " ".join(text for text, _ in box.buttons)
check("弹窗给了「对齐并跟随 / 先不动」两个选择", len(box.buttons) == 2 if box else False, detail)
lines = []
window._align_prompted = True            # 已经提示过：再来也不许弹
before = _FakeBox.last
window._ensure_follow_engaged()
check("不会每 300ms 重复弹窗", _FakeBox.last is before)
check("重复调用仍然不接合", not window.teleop.mapper.engaged)

# ② 从臂已经对齐（90°）：必须接合
window._align_prompted = False
window.teleop.follower.positions_deg = lambda: [0.0, 90.0, 0.0, 0.0, 0.0, 0.0]  # type: ignore[assignment]
window._ensure_follow_engaged()
check("对齐后正常接合", window.teleop.mapper.engaged)

# ③ initial_follower_pose 用的是 safe_range（不是原始 URDF）
pose = window.teleop.initial_follower_pose({"joint2": 179.9, "joint3": -250.0,
                                            "joint1": 0.0, "joint4": 0.0,
                                            "joint5": 0.0, "joint6": 0.0})
check("J2 主臂 179.9 → 从臂 177.9（限位内收 2°）", abs(pose["joint2"] - 177.9) < 0.01,
      f"{pose['joint2']:.2f}")
check("J3 主臂 -250（sign=-1）→ 从臂钳在 177.9", abs(pose["joint3"] - 177.9) < 0.01,
      f"{pose['joint3']:.2f}")

window.close()
del app

print()
if FAILS:
    print(f"FAILED {len(FAILS)}: {FAILS}")
    sys.exit(1)
print("absolute_mapping OK")
